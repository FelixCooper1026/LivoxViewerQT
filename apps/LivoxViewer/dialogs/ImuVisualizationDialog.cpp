#include "dialogs/ImuVisualizationDialog.h"

#include "dialogs/DialogWindowUtils.h"
#include "LivoxViewerWindow.h"
#include "ThemeIconUtils.h"
#include "widgets/ImuOrientationView.h"
#include "widgets/SwitchCheckBox.h"

#include <QApplication>
#include <QAbstractItemView>
#include <QEvent>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QIcon>
#include <QLabel>
#include <QListWidget>
#include <QListWidgetItem>
#include <QMouseEvent>
#include <QPalette>
#include <QPushButton>
#include <QComboBox>
#include <QScreen>
#include <QShortcut>
#include <QSignalBlocker>
#include <QSlider>
#include <QStyle>
#include <QStyleOptionSlider>
#include <QStringList>
#include <QTimer>
#include <QToolButton>
#include <QVariant>
#include <QVBoxLayout>
#include <QWidget>

#include <algorithm>
#include <array>

#ifdef Q_OS_WIN
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

namespace {

constexpr int kRefreshIntervalMs = 16;
constexpr int kDeviceRefreshIntervalMs = 500;
constexpr int kControlsRefreshIntervalMs = 100;

bool isDarkPalette(const QPalette& palette)
{
    return palette.color(QPalette::Window).lightness() < 128;
}

QString colorName(const QColor& color)
{
    return color.name(QColor::HexRgb);
}

QWidget* createInlineLegend(QWidget* parent,
                            const QStringList& names,
                            const std::array<QColor, 3>& colors)
{
    QWidget* legend = new QWidget(parent);
    QHBoxLayout* layout = new QHBoxLayout(legend);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(8);
    for (int i = 0; i < 3; ++i) {
        QLabel* item = new QLabel(QStringLiteral("<span style=\"color:%1;\">■</span> %2")
                                      .arg(colorName(colors.at(static_cast<size_t>(i))), names.at(i).toHtmlEscaped()),
                                  legend);
        item->setTextFormat(Qt::RichText);
        layout->addWidget(item);
    }
    return legend;
}

} // namespace

ImuVisualizationDialog::ImuVisualizationDialog(LivoxViewerWindow* owner, bool embedded)
    : QDialog(embedded ? owner : nullptr)
    , m_owner(owner)
    , m_embedded(embedded)
{
    setObjectName(embedded ? QStringLiteral("ImuVisualizationWidget") : QStringLiteral("ImuVisualizationDialog"));
    if (embedded) {
        setWindowFlags(Qt::Widget);
        setMinimumSize(200, 200);
    } else {
        setAttribute(Qt::WA_QuitOnClose, false);
        setAttribute(Qt::WA_DeleteOnClose);
        DialogWindowUtils::enableTopLevelWindowControls(this);
        setWindowTitle(QStringLiteral("IMU数据可视化"));
        setMinimumSize(1180, 700);
        resize(1180, 760);
        move(owner->screen()->availableGeometry().center() - rect().center());
    }

    QVBoxLayout* root = new QVBoxLayout(this);
    root->setContentsMargins(10, 10, 10, 10);
    root->setSpacing(8);
    root->addWidget(createToolbar());
    root->addWidget(createPlaybackControls());

    QWidget* content = new QWidget(this);
    QHBoxLayout* contentLayout = new QHBoxLayout(content);
    contentLayout->setContentsMargins(0, 0, 0, 0);
    contentLayout->setSpacing(8);

    QWidget* deviceColumn = new QWidget(content);
    deviceColumn->setFixedWidth(m_embedded ? 220 : 260);
    QVBoxLayout* deviceLayout = new QVBoxLayout(deviceColumn);
    deviceLayout->setContentsMargins(0, 0, 0, 0);
    deviceLayout->setSpacing(8);

    m_deviceList = new QListWidget(deviceColumn);
    m_deviceList->setObjectName(QStringLiteral("ImuDeviceList"));
    m_deviceList->setSpacing(8);
    m_deviceList->setFrameShape(QFrame::NoFrame);
    m_deviceList->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    m_deviceList->setSelectionMode(QAbstractItemView::SingleSelection);
    connect(m_deviceList, &QListWidget::currentRowChanged, this, [this](int row) {
        QListWidgetItem* item = m_deviceList->item(row);
        if (!item) {
            return;
        }
        m_currentHandle = item->data(Qt::UserRole).toUInt();
        m_haveCurrentHandle = true;
        updateDeviceCardSelection();
        updateOrientationModel();
        refreshData(true);
    });
    deviceLayout->addWidget(m_deviceList, 1);
    deviceLayout->addWidget(createRealtimeValuesPanel(), 1);
    contentLayout->addWidget(deviceColumn);

    QWidget* visualizationArea = new QWidget(content);
    QGridLayout* grid = new QGridLayout(visualizationArea);
    grid->setContentsMargins(0, 0, 0, 0);
    grid->setSpacing(8);
    using Sample = ImuVisualizationSample;
    grid->addWidget(createChartPanel(m_accChart, QStringLiteral("加速度数据"), QStringLiteral("Acc (g)"),
                                     {&Sample::ax, &Sample::ay, &Sample::az}, -4, 4), 0, 0);
    grid->addWidget(createChartPanel(m_gyroChart, QStringLiteral("角速度数据"), QStringLiteral("Gyro (rad/s)"),
                                     {&Sample::gx, &Sample::gy, &Sample::gz}, -50, 50), 0, 1);
    grid->addWidget(createChartPanel(m_attitudeChart, QStringLiteral("姿态角（软件解算）"), QStringLiteral("Angle (deg)"),
                                     {&Sample::rollDeg, &Sample::pitchDeg, &Sample::yawDeg}, -180, 180), 1, 0);
    grid->addWidget(createOrientationPanel(), 1, 1);
    grid->setColumnStretch(0, 1);
    grid->setColumnStretch(1, 1);
    grid->setRowStretch(0, 1);
    grid->setRowStretch(1, 1);
    contentLayout->addWidget(visualizationArea, 1);
    root->addWidget(content, 1);

    m_refreshTimer = new QTimer(this);
    m_refreshTimer->setTimerType(Qt::PreciseTimer);
    m_refreshTimer->setInterval(kRefreshIntervalMs);
    connect(m_refreshTimer, &QTimer::timeout, this, [this]() {
        if (m_deviceRefresh.hasExpired(kDeviceRefreshIntervalMs)) {
            m_deviceRefresh.restart();
            refreshDeviceList();
        }
        if (!m_paused) refreshData();
        for (auto* plot : {m_accChart, m_gyroChart, m_attitudeChart}) plot->refreshHover();
        if (m_valuesRefresh.hasExpired(kControlsRefreshIntervalMs)) {
            m_valuesRefresh.restart();
            if (m_valuesDirty) {
                updateRealtimeValues(m_samples.isEmpty() ? nullptr : &m_samples.constLast());
                m_valuesDirty = false;
            }
            refreshPlaybackControls();
        }
    });
    refreshTheme();
    updateRealtimeValues(nullptr);
}

void ImuVisualizationDialog::syncRefreshTimer()
{
    if (!isVisible() || isMinimized()) {
        m_refreshTimer->stop();
        return;
    }
    m_deviceRefresh.start();
    m_valuesRefresh.start();
    refreshDeviceList();
    if (!m_paused) refreshData(true);
    refreshPlaybackControls();
    m_refreshTimer->start();
}

void ImuVisualizationDialog::showEvent(QShowEvent* event)
{
    QDialog::showEvent(event);
    syncRefreshTimer();
}

void ImuVisualizationDialog::hideEvent(QHideEvent* event)
{
    m_refreshTimer->stop();
    QDialog::hideEvent(event);
}

void ImuVisualizationDialog::changeEvent(QEvent* event)
{
    QDialog::changeEvent(event);
    if (event->type() == QEvent::PaletteChange || event->type() == QEvent::ApplicationPaletteChange) {
        refreshTheme();
    } else if (event->type() == QEvent::WindowStateChange) {
        syncRefreshTimer();
    }
}

bool ImuVisualizationDialog::eventFilter(QObject* watched, QEvent* event)
{
    if (watched == m_progressSlider && m_progressSlider && m_progressSlider->isEnabled()) {
        auto sliderValueAt = [this](const QPoint& pos) {
            QStyleOptionSlider option;
            option.initFrom(m_progressSlider);
            option.orientation = m_progressSlider->orientation();
            option.minimum = m_progressSlider->minimum();
            option.maximum = m_progressSlider->maximum();
            option.sliderPosition = m_progressSlider->sliderPosition();
            option.sliderValue = m_progressSlider->value();
            option.singleStep = m_progressSlider->singleStep();
            option.pageStep = m_progressSlider->pageStep();
            option.upsideDown = m_progressSlider->invertedAppearance();

            return QStyle::sliderValueFromPosition(option.minimum,
                                                   option.maximum,
                                                   pos.x(),
                                                   std::max(1, m_progressSlider->width()),
                                                   option.upsideDown);
        };

        if (event->type() == QEvent::MouseButtonPress) {
            QMouseEvent* mouseEvent = static_cast<QMouseEvent*>(event);
            if (mouseEvent->button() == Qt::LeftButton) {
                m_progressSliderDragging = true;
                m_progressSlider->setSliderDown(true);
                m_progressSlider->grabMouse();
                m_progressSlider->setValue(sliderValueAt(mouseEvent->pos()));
                return true;
            }
        } else if (event->type() == QEvent::MouseMove && m_progressSliderDragging) {
            QMouseEvent* mouseEvent = static_cast<QMouseEvent*>(event);
            m_progressSlider->setValue(sliderValueAt(mouseEvent->pos()));
            return true;
        } else if (event->type() == QEvent::MouseButtonRelease && m_progressSliderDragging) {
            QMouseEvent* mouseEvent = static_cast<QMouseEvent*>(event);
            if (mouseEvent->button() == Qt::LeftButton) {
                m_progressSlider->setValue(sliderValueAt(mouseEvent->pos()));
                m_progressSlider->releaseMouse();
                m_progressSlider->setSliderDown(false);
                m_progressSliderDragging = false;
                return true;
            }
        }
    } else if (watched == m_progressSlider &&
               event->type() == QEvent::MouseButtonRelease &&
               m_progressSliderDragging) {
        if (m_progressSlider) {
            m_progressSlider->releaseMouse();
            m_progressSlider->setSliderDown(false);
        }
        m_progressSliderDragging = false;
        return true;
    }

    return QDialog::eventFilter(watched, event);
}

QWidget* ImuVisualizationDialog::createToolbar()
{
    QFrame* toolbar = new QFrame(this);
    toolbar->setObjectName(QStringLiteral("ImuToolbar"));
    QHBoxLayout* layout = new QHBoxLayout(toolbar);
    layout->setContentsMargins(8, 6, 8, 6);
    layout->setSpacing(8);

    QLabel* autoScaleLabel = new QLabel(QStringLiteral("自动缩放"), toolbar);
    autoScaleLabel->setObjectName(QStringLiteral("ImuToolbarLabel"));
    m_autoScaleSwitch = new SwitchCheckBox(toolbar);
    m_autoScaleSwitch->setChecked(true);
    connect(m_autoScaleSwitch, &QCheckBox::toggled, this, [this](bool enabled) {
        for (auto* plot : {m_accChart, m_gyroChart, m_attitudeChart}) plot->setAutoScale(enabled);
    });
    layout->addWidget(autoScaleLabel);
    layout->addWidget(m_autoScaleSwitch);

    QPushButton* resetButton = new QPushButton(QStringLiteral("重置缩放"), toolbar);
    connect(resetButton, &QPushButton::clicked, this, [this]() { resetZoom(); });
    layout->addWidget(resetButton);

    m_pauseButton = new QPushButton(QStringLiteral("冻结"), toolbar);
    connect(m_pauseButton, &QPushButton::clicked, this, [this]() { setPaused(!m_paused); });
    layout->addWidget(m_pauseButton);
    layout->addStretch();

    m_pinButton = new QToolButton(toolbar);
    m_pinButton->setObjectName(QStringLiteral("ImuPinButton"));
    m_pinButton->setCheckable(true);
    m_pinButton->setAutoRaise(false);
    m_pinButton->setFixedSize(34, 30);
    m_pinButton->setIconSize(QSize(18, 18));
    ThemeIconUtils::setThemedSvgIcon(m_pinButton, QStringLiteral(":/icons/window_pin.svg"));
    m_pinButton->setToolTip(QStringLiteral("保持 IMU 窗口在最前"));
    m_pinButton->setVisible(!m_embedded);
    connect(m_pinButton, &QToolButton::toggled, this, [this](bool checked) {
        setPinned(checked);
    });
    layout->addWidget(m_pinButton);

    return toolbar;
}

QWidget* ImuVisualizationDialog::createPlaybackControls()
{
    m_playbackBar = new QFrame(this);
    m_playbackBar->setObjectName(QStringLiteral("ImuPlaybackBar"));
    m_playbackBar->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);

    QVBoxLayout* root = new QVBoxLayout(m_playbackBar);
    root->setContentsMargins(8, 6, 8, 6);
    root->setSpacing(4);

    QHBoxLayout* controls = new QHBoxLayout();
    controls->setContentsMargins(0, 0, 0, 0);
    controls->setSpacing(6);

    auto addSeparator = [this, controls]() {
        QFrame* separator = new QFrame(m_playbackBar);
        separator->setObjectName(QStringLiteral("ImuToolbarSeparator"));
        separator->setFrameShape(QFrame::VLine);
        separator->setFixedHeight(32);
        controls->addWidget(separator);
    };

    m_firstFrameButton = new QPushButton(m_playbackBar);
    m_prevFrameButton = new QPushButton(m_playbackBar);
    m_playPauseButton = new QPushButton(m_playbackBar);
    m_nextFrameButton = new QPushButton(m_playbackBar);
    m_lastFrameButton = new QPushButton(m_playbackBar);

    const int iconSize = fontMetrics().height() + 4;
    for (QPushButton* button : {m_firstFrameButton, m_prevFrameButton, m_playPauseButton, m_nextFrameButton, m_lastFrameButton}) {
        button->setIconSize(QSize(iconSize, iconSize));
        button->setFixedHeight(28);
        button->setFocusPolicy(Qt::NoFocus);
    }
    ThemeIconUtils::setThemedSvgIcon(m_firstFrameButton, QStringLiteral(":/icons/playback_first.svg"));
    ThemeIconUtils::setThemedSvgIcon(m_prevFrameButton, QStringLiteral(":/icons/playback_previous.svg"));
    ThemeIconUtils::setThemedSvgIcon(m_playPauseButton, QStringLiteral(":/icons/playback_play.svg"));
    ThemeIconUtils::setThemedSvgIcon(m_nextFrameButton, QStringLiteral(":/icons/playback_next.svg"));
    ThemeIconUtils::setThemedSvgIcon(m_lastFrameButton, QStringLiteral(":/icons/playback_last.svg"));
    m_firstFrameButton->setToolTip(QStringLiteral("首帧"));
    m_prevFrameButton->setToolTip(QStringLiteral("上一帧"));
    m_playPauseButton->setToolTip(QStringLiteral("播放/暂停"));
    m_nextFrameButton->setToolTip(QStringLiteral("下一帧"));
    m_lastFrameButton->setToolTip(QStringLiteral("尾帧"));

    m_progressSlider = new QSlider(Qt::Horizontal, m_playbackBar);
    m_progressSlider->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    m_progressSlider->setMinimumWidth(180);
    m_progressSlider->installEventFilter(this);

    m_speedCombo = new QComboBox(m_playbackBar);
    m_speedCombo->addItems({QStringLiteral("x0.1"), QStringLiteral("x0.5"), QStringLiteral("x1.0"),
                            QStringLiteral("x2.0"), QStringLiteral("x4.0"), QStringLiteral("x8.0"),
                            QStringLiteral("x16.0")});
    m_modeCombo = new QComboBox(m_playbackBar);
    m_modeCombo->addItems({QStringLiteral("逐帧播放"), QStringLiteral("滑窗播放")});

    m_playbackFileLabel = new QLabel(m_playbackBar);
    m_playbackFileLabel->setObjectName(QStringLiteral("ImuPlaybackInfo"));
    m_playbackFileLabel->setMinimumWidth(0);
    m_playbackFileLabel->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    m_playbackFileLabel->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
    m_playbackTimeLabel = new QLabel(m_playbackBar);
    m_playbackTimeLabel->setObjectName(QStringLiteral("ImuPlaybackInfo"));
    m_playbackTimeLabel->setMinimumWidth(120);
    m_playbackTimeLabel->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
    m_playbackFrameLabel = new QLabel(m_playbackBar);
    m_playbackFrameLabel->setObjectName(QStringLiteral("ImuPlaybackInfo"));
    m_playbackFrameLabel->setMinimumWidth(92);
    m_playbackFrameLabel->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);

    controls->addWidget(m_firstFrameButton);
    controls->addWidget(m_prevFrameButton);
    controls->addWidget(m_playPauseButton);
    controls->addWidget(m_nextFrameButton);
    controls->addWidget(m_lastFrameButton);
    addSeparator();
    controls->addWidget(m_progressSlider, 1);
    controls->addWidget(m_speedCombo);
    controls->addWidget(m_modeCombo);

    QHBoxLayout* infoLayout = new QHBoxLayout();
    infoLayout->setContentsMargins(0, 0, 0, 0);
    infoLayout->setSpacing(16);
    infoLayout->addWidget(m_playbackFileLabel, 1);
    infoLayout->addWidget(m_playbackTimeLabel);
    infoLayout->addWidget(m_playbackFrameLabel);
    infoLayout->addStretch();

    root->addLayout(controls);
    root->addLayout(infoLayout);

    connect(m_firstFrameButton, &QPushButton::clicked, m_owner, &LivoxViewerWindow::playbackShowFirstFrame);
    connect(m_prevFrameButton, &QPushButton::clicked, m_owner, &LivoxViewerWindow::playbackShowPreviousFrame);
    connect(m_playPauseButton, &QPushButton::clicked, m_owner, &LivoxViewerWindow::playbackToggle);
    connect(m_nextFrameButton, &QPushButton::clicked, m_owner, &LivoxViewerWindow::playbackShowNextFrame);
    connect(m_lastFrameButton, &QPushButton::clicked, m_owner, &LivoxViewerWindow::playbackShowLastFrame);
    connect(m_progressSlider, &QSlider::valueChanged, this, [this](int value) {
        if (!m_updatingPlaybackControls) {
            m_owner->playbackSeekToDisplayFrame(value);
        }
    });
    connect(m_speedCombo, &QComboBox::currentTextChanged, this, [this](const QString& text) {
        if (!m_updatingPlaybackControls) {
            m_owner->playbackSetSpeedText(text);
        }
    });
    connect(m_modeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int index) {
        if (!m_updatingPlaybackControls) {
            m_owner->playbackSetModeIndex(index);
        }
    });

    auto bindPlaybackShortcut = [this](int key, const auto& callback) {
        QShortcut* shortcut = new QShortcut(QKeySequence(key), this);
        shortcut->setContext(Qt::WindowShortcut);
        connect(shortcut, &QShortcut::activated, this, callback);
    };
    bindPlaybackShortcut(Qt::Key_Space, [this]() { m_owner->playbackToggle(); });
    bindPlaybackShortcut(Qt::Key_Left, [this]() { m_owner->playbackShortcutPreviousFrame(); });
    bindPlaybackShortcut(Qt::Key_Right, [this]() { m_owner->playbackShortcutNextFrame(); });
    bindPlaybackShortcut(Qt::CTRL | Qt::Key_Left, [this]() { m_owner->playbackShowFirstFrame(); });
    bindPlaybackShortcut(Qt::CTRL | Qt::Key_Right, [this]() { m_owner->playbackShowLastFrame(); });

    m_playbackBar->hide();
    return m_playbackBar;
}

QWidget* ImuVisualizationDialog::createChartPanel(ImuPlot*& plot, const QString& title, const QString& yTitle,
                                                  ImuPlot::Fields fields, double minimum, double maximum)
{
    QFrame* frame = new QFrame(this);
    frame->setObjectName(QStringLiteral("ImuVisualizationPanel"));
    QVBoxLayout* layout = new QVBoxLayout(frame);
    layout->setContentsMargins(8, 8, 8, 8);
    layout->setSpacing(6);

    QWidget* titleRow = new QWidget(frame);
    QHBoxLayout* titleLayout = new QHBoxLayout(titleRow);
    titleLayout->setContentsMargins(0, 0, 0, 0);
    titleLayout->setSpacing(8);
    QLabel* titleLabel = new QLabel(title, titleRow);
    titleLabel->setObjectName(QStringLiteral("ImuPanelTitle"));
    titleLayout->addWidget(titleLabel);
    titleLayout->addStretch();
    const QStringList legendNames = title.contains(QStringLiteral("姿态角"))
        ? QStringList{QStringLiteral("Roll"), QStringLiteral("Pitch"), QStringLiteral("Yaw")}
        : QStringList{QStringLiteral("X"), QStringLiteral("Y"), QStringLiteral("Z")};
    titleLayout->addWidget(createInlineLegend(titleRow, legendNames, ImuPlot::colors));
    layout->addWidget(titleRow);

    plot = new ImuPlot(frame, yTitle, legendNames, fields, minimum, maximum);
    layout->addWidget(plot, 1);
    return frame;
}

QWidget* ImuVisualizationDialog::createOrientationPanel()
{
    QFrame* frame = new QFrame(this);
    frame->setObjectName(QStringLiteral("ImuVisualizationPanel"));
    QVBoxLayout* layout = new QVBoxLayout(frame);
    layout->setContentsMargins(8, 8, 8, 8);
    layout->setSpacing(6);

    QLabel* titleLabel = new QLabel(QStringLiteral("3D 模型姿态"), frame);
    titleLabel->setObjectName(QStringLiteral("ImuPanelTitle"));
    layout->addWidget(titleLabel);

    m_orientationView = new ImuOrientationView(frame);
    layout->addWidget(m_orientationView, 1);
    return frame;
}

QWidget* ImuVisualizationDialog::createRealtimeValuesPanel()
{
    QFrame* frame = new QFrame(this);
    frame->setObjectName(QStringLiteral("ImuVisualizationPanel"));
    frame->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    QVBoxLayout* layout = new QVBoxLayout(frame);
    layout->setContentsMargins(10, 10, 10, 10);
    layout->setSpacing(8);

    QLabel* titleLabel = new QLabel(QStringLiteral("实时数值"), frame);
    titleLabel->setObjectName(QStringLiteral("ImuPanelTitle"));
    layout->addWidget(titleLabel);

    layout->addStretch();

    auto addSeparator = [layout, frame]() {
        QFrame* separator = new QFrame(frame);
        separator->setObjectName(QStringLiteral("ImuMetricSeparator"));
        separator->setFrameShape(QFrame::HLine);
        layout->addWidget(separator);
    };

    auto addMetricSection = [this, layout, frame](const QString& title,
                                                  int group,
                                                  const QStringList& names,
                                                  const std::array<QColor, 3>& colors) {
        QLabel* sectionTitle = new QLabel(title, frame);
        sectionTitle->setObjectName(QStringLiteral("ImuMetricSectionTitle"));
        layout->addWidget(sectionTitle);

        QWidget* row = new QWidget(frame);
        QHBoxLayout* rowLayout = new QHBoxLayout(row);
        rowLayout->setContentsMargins(0, 0, 0, 0);
        rowLayout->setSpacing(0);

        for (int i = 0; i < 3; ++i) {
            QWidget* cell = new QWidget(row);
            QVBoxLayout* cellLayout = new QVBoxLayout(cell);
            cellLayout->setContentsMargins(0, 0, 0, 0);
            cellLayout->setSpacing(3);

            QLabel* nameLabel = new QLabel(names.at(i), cell);
            nameLabel->setObjectName(QStringLiteral("ImuMetricName"));
            nameLabel->setAlignment(Qt::AlignCenter);
            nameLabel->setStyleSheet(QStringLiteral("color: %1;").arg(colorName(colors.at(static_cast<size_t>(i)))));

            QLabel* valueLabel = new QLabel(QStringLiteral("--"), cell);
            valueLabel->setObjectName(QStringLiteral("ImuMetricValue"));
            valueLabel->setAlignment(Qt::AlignCenter);
            m_liveValueLabels[group][i] = valueLabel;

            cellLayout->addWidget(nameLabel);
            cellLayout->addWidget(valueLabel);
            rowLayout->addWidget(cell, 1);

            if (i < 2) {
                QFrame* separator = new QFrame(row);
                separator->setObjectName(QStringLiteral("ImuMetricVerticalSeparator"));
                separator->setFrameShape(QFrame::VLine);
                rowLayout->addWidget(separator);
            }
        }
        layout->addWidget(row);
    };

    const std::array<QColor, 3> axisColors = ImuPlot::colors;
    addMetricSection(QStringLiteral("加速度 (g)"),
                     0,
                     {QStringLiteral("Acc X"), QStringLiteral("Acc Y"), QStringLiteral("Acc Z")},
                     axisColors);
    addSeparator();
    addMetricSection(QStringLiteral("角速度 (rad/s)"),
                     1,
                     {QStringLiteral("Gyro X"), QStringLiteral("Gyro Y"), QStringLiteral("Gyro Z")},
                     axisColors);
    addSeparator();
    addMetricSection(QStringLiteral("姿态角 (deg)"),
                     2,
                     {QStringLiteral("Roll"), QStringLiteral("Pitch"), QStringLiteral("Yaw")},
                     axisColors);
    layout->addStretch();
    return frame;
}

void ImuVisualizationDialog::refreshPlaybackControls()
{
    if (!m_playbackBar || !m_owner) {
        return;
    }

    const LivoxViewerWindow::PlaybackUiSnapshot snapshot = m_owner->playbackUiSnapshot();
    m_playbackBar->setVisible(snapshot.available);
    if (!snapshot.available) {
        m_progressSliderDragging = false;
        return;
    }

    m_updatingPlaybackControls = true;

    const QString iconPath = snapshot.playing
        ? QStringLiteral(":/icons/playback_pause.svg")
        : QStringLiteral(":/icons/playback_play.svg");
    if (m_playPauseButton->property(ThemeIconUtils::kSvgIconPathProperty).toString() != iconPath) {
        ThemeIconUtils::setThemedSvgIcon(m_playPauseButton, iconPath);
    }
    m_playPauseButton->setToolTip(snapshot.playing ? QStringLiteral("暂停") : QStringLiteral("播放"));
    m_playPauseButton->setEnabled(snapshot.canPlayPause);
    m_firstFrameButton->setEnabled(snapshot.canFirst);
    m_prevFrameButton->setEnabled(snapshot.canPrevious);
    m_nextFrameButton->setEnabled(snapshot.canNext);
    m_lastFrameButton->setEnabled(snapshot.canLast);

    m_progressSlider->setRange(snapshot.sliderMinimum, snapshot.sliderMaximum);
    m_progressSlider->setEnabled(snapshot.active && !snapshot.loading && snapshot.sliderMaximum > snapshot.sliderMinimum);
    if (!m_progressSliderDragging) {
        m_progressSlider->setValue(snapshot.sliderValue);
    }

    m_speedCombo->setEnabled(snapshot.active && !snapshot.loading);
    m_speedCombo->setCurrentText(snapshot.speedText);
    m_modeCombo->setEnabled(snapshot.active && !snapshot.loading);
    m_modeCombo->setCurrentIndex(snapshot.modeIndex);

    if (m_playbackFileLabel) {
        m_playbackFileLabel->setToolTip(snapshot.pathText);
        m_playbackFileLabel->setText(m_playbackFileLabel->fontMetrics()
                                         .elidedText(snapshot.pathText, Qt::ElideMiddle, std::max(1, m_playbackFileLabel->width())));
    }
    if (m_playbackTimeLabel) {
        m_playbackTimeLabel->setToolTip(snapshot.timeText);
        m_playbackTimeLabel->setText(m_playbackTimeLabel->fontMetrics()
                                         .elidedText(snapshot.timeText, Qt::ElideRight, std::max(1, m_playbackTimeLabel->width())));
    }
    if (m_playbackFrameLabel) {
        m_playbackFrameLabel->setToolTip(snapshot.frameText);
        m_playbackFrameLabel->setText(m_playbackFrameLabel->fontMetrics()
                                          .elidedText(snapshot.frameText, Qt::ElideRight, std::max(1, m_playbackFrameLabel->width())));
    }

    m_updatingPlaybackControls = false;
}

void ImuVisualizationDialog::setPinned(bool pinned)
{
    if (m_embedded) {
        return;
    }

    if (m_pinButton) {
        ThemeIconUtils::setThemedSvgIcon(
            m_pinButton,
            pinned ? QStringLiteral(":/icons/window_pin_active.svg") : QStringLiteral(":/icons/window_pin.svg"));
    }

#ifdef Q_OS_WIN
    SetWindowPos(reinterpret_cast<HWND>(winId()),
                 pinned ? HWND_TOPMOST : HWND_NOTOPMOST,
                 0,
                 0,
                 0,
                 0,
                 SWP_NOMOVE | SWP_NOSIZE | SWP_NOACTIVATE | SWP_NOOWNERZORDER);
#else
    const QRect previousGeometry = geometry();
    setWindowFlag(Qt::WindowStaysOnTopHint, pinned);
    setGeometry(previousGeometry);
    show();
#endif
}

QWidget* ImuVisualizationDialog::createDeviceCard(const ImuVisualizationDeviceDescriptor& device)
{
    QWidget* card = new QWidget(m_deviceList);
    card->setObjectName(QStringLiteral("ImuDeviceCard"));
    card->setProperty("handle", QVariant::fromValue(static_cast<quint32>(device.handle)));
    card->setProperty("selected", false);
    QVBoxLayout* layout = new QVBoxLayout(card);
    layout->setContentsMargins(10, 8, 10, 8);
    layout->setSpacing(3);

    QLabel* modelLabel = new QLabel(device.modelDisplay.isEmpty() ? QStringLiteral("未知型号") : device.modelDisplay, card);
    modelLabel->setObjectName(QStringLiteral("ImuDeviceModel"));
    QLabel* sourceLabel = new QLabel(
        device.kind == ImuVisualizationDeviceKind::RosbagTopic
            ? QStringLiteral("离线 ROSbag")
            : (device.source == ImuVisualizationSource::Realtime ? QStringLiteral("实时数据流") : QStringLiteral("离线数据流")),
        card);
    sourceLabel->setObjectName(QStringLiteral("ImuDeviceSourceTag"));
    layout->addWidget(modelLabel);
    layout->addWidget(sourceLabel);
    if (device.kind == ImuVisualizationDeviceKind::RosbagTopic) {
        QLabel* topicLabel = new QLabel(device.topicName.isEmpty()
                                            ? QStringLiteral("Topic: --")
                                            : QStringLiteral("Topic: %1").arg(device.topicName),
                                        card);
        topicLabel->setObjectName(QStringLiteral("ImuDeviceSn"));
        QLabel* typeLabel = new QLabel(device.messageType.isEmpty()
                                           ? QStringLiteral("类型: --")
                                           : QStringLiteral("类型: %1").arg(device.messageType),
                                       card);
        typeLabel->setObjectName(QStringLiteral("ImuDeviceIp"));
        QLabel* countLabel = new QLabel(QStringLiteral("消息数: %1").arg(device.messageCount), card);
        countLabel->setObjectName(QStringLiteral("ImuDeviceIp"));
        topicLabel->setWordWrap(true);
        typeLabel->setWordWrap(true);
        layout->addWidget(topicLabel);
        layout->addWidget(typeLabel);
        layout->addWidget(countLabel);
    } else {
        QLabel* snLabel = new QLabel(device.serialNumber.isEmpty() ? QStringLiteral("SN: --") : QStringLiteral("SN: %1").arg(device.serialNumber), card);
        snLabel->setObjectName(QStringLiteral("ImuDeviceSn"));
        QLabel* ipLabel = new QLabel(device.ipAddress.isEmpty() ? QStringLiteral("IP: --") : QStringLiteral("IP: %1").arg(device.ipAddress), card);
        ipLabel->setObjectName(QStringLiteral("ImuDeviceIp"));
        layout->addWidget(snLabel);
        layout->addWidget(ipLabel);
    }
    return card;
}

void ImuVisualizationDialog::refreshDeviceList()
{
    const QVector<ImuVisualizationDeviceDescriptor> devices = m_owner->imuVisualizationDevicesSnapshot();
    const bool hadCurrentHandle = m_haveCurrentHandle;
    bool rebuild = devices.size() != m_devicesByHandle.size();
    for (const ImuVisualizationDeviceDescriptor& device : devices) {
        const auto it = m_devicesByHandle.constFind(device.handle);
        if (it == m_devicesByHandle.constEnd() ||
            it->kind != device.kind ||
            it->modelDisplay != device.modelDisplay ||
            it->serialNumber != device.serialNumber ||
            it->ipAddress != device.ipAddress ||
            it->topicName != device.topicName ||
            it->messageType != device.messageType ||
            it->messageCount != device.messageCount ||
            it->source != device.source) {
            rebuild = true;
            break;
        }
    }

    bool currentStillExists = false;
    for (const ImuVisualizationDeviceDescriptor& device : devices) {
        if (m_haveCurrentHandle && device.handle == m_currentHandle) {
            currentStillExists = true;
            break;
        }
    }
    if (!devices.isEmpty() && (!m_haveCurrentHandle || !currentStillExists)) {
        m_currentHandle = devices.first().handle;
        m_haveCurrentHandle = true;
        rebuild = true;
    } else if (devices.isEmpty()) {
        m_haveCurrentHandle = false;
        m_currentHandle = 0;
        if (hadCurrentHandle && m_orientationView) {
            m_orientationView->clearScene();
            refreshData(true);
        }
    }

    if (rebuild) {
        QSignalBlocker blocker(m_deviceList);
        m_deviceList->clear();
        m_devicesByHandle.clear();
        int selectedRow = -1;
        for (int i = 0; i < devices.size(); ++i) {
            const ImuVisualizationDeviceDescriptor& device = devices.at(i);
            m_devicesByHandle.insert(device.handle, device);
            QListWidgetItem* item = new QListWidgetItem();
            item->setData(Qt::UserRole, QVariant::fromValue(static_cast<quint32>(device.handle)));
            item->setSizeHint(QSize(m_embedded ? 190 : 236,
                                    device.kind == ImuVisualizationDeviceKind::RosbagTopic ? 116 : 92));
            m_deviceList->addItem(item);
            m_deviceList->setItemWidget(item, createDeviceCard(device));
            if (m_haveCurrentHandle && device.handle == m_currentHandle) {
                selectedRow = i;
            }
        }
        if (selectedRow >= 0) {
            m_deviceList->setCurrentRow(selectedRow);
        }
        updateOrientationModel();
        updateDeviceCardSelection();
        if (m_paused && !currentStillExists) refreshData(true);
    }
}

void ImuVisualizationDialog::updateDeviceCardSelection()
{
    for (int i = 0; i < m_deviceList->count(); ++i) {
        QListWidgetItem* item = m_deviceList->item(i);
        QWidget* card = m_deviceList->itemWidget(item);
        if (!item || !card) {
            continue;
        }
        const bool selected = m_haveCurrentHandle && item->data(Qt::UserRole).toUInt() == m_currentHandle;
        card->setProperty("selected", selected);
        card->style()->unpolish(card);
        card->style()->polish(card);
        card->update();
    }
}

void ImuVisualizationDialog::updateOrientationModel()
{
    if (!m_orientationView || !m_haveCurrentHandle || !m_devicesByHandle.contains(m_currentHandle)) {
        return;
    }
    const ImuVisualizationDeviceDescriptor device = m_devicesByHandle.value(m_currentHandle);
    m_orientationView->setDeviceModelName(device.modelDisplay);
}

void ImuVisualizationDialog::updateRealtimeValues(const ImuVisualizationSample* sample)
{
    auto setValue = [this](int group, int index, const QString& text) {
        if (m_liveValueLabels[group][index]) {
            m_liveValueLabels[group][index]->setText(text);
        }
    };

    if (!sample) {
        for (int group = 0; group < 3; ++group) {
            for (int index = 0; index < 3; ++index) {
                setValue(group, index, QStringLiteral("--"));
            }
        }
        return;
    }

    setValue(0, 0, QString::number(sample->ax, 'f', 3));
    setValue(0, 1, QString::number(sample->ay, 'f', 3));
    setValue(0, 2, QString::number(sample->az, 'f', 3));
    setValue(1, 0, QString::number(sample->gx, 'f', 3));
    setValue(1, 1, QString::number(sample->gy, 'f', 3));
    setValue(1, 2, QString::number(sample->gz, 'f', 3));
    setValue(2, 0, QString::number(sample->rollDeg, 'f', 3));
    setValue(2, 1, QString::number(sample->pitchDeg, 'f', 3));
    setValue(2, 2, QString::number(sample->yawDeg, 'f', 3));
}

void ImuVisualizationDialog::refreshData(bool force)
{
    const uint64_t previous = !force && m_currentHandle == m_lastSampleHandle ? m_lastSampleRevision : 0;
    const auto snapshot = m_haveCurrentHandle
        ? m_owner->imuVisualizationSamplesSnapshot(m_currentHandle, previous)
        : ImuVisualizationSamplesSnapshot{};

    m_orientationView->setHasData(snapshot.revision != 0);
    if (snapshot.revision) m_orientationView->setOrientation(snapshot.orientation);
    if (!force && m_lastSampleHandle == m_currentHandle && m_lastSampleRevision == snapshot.revision) return;

    m_lastSampleHandle = m_currentHandle;
    m_lastSampleRevision = snapshot.revision;
    m_samples = snapshot.samples;
    for (auto* plot : {m_accChart, m_gyroChart, m_attitudeChart}) plot->setSamples(m_samples);
    m_valuesDirty = true;
}

void ImuVisualizationDialog::resetZoom()
{
    for (auto* plot : {m_accChart, m_gyroChart, m_attitudeChart}) plot->resetScale();
}

void ImuVisualizationDialog::setPaused(bool paused)
{
    m_paused = paused;
    m_pauseButton->setText(paused ? QStringLiteral("继续") : QStringLiteral("冻结"));
}

void ImuVisualizationDialog::refreshTheme()
{
    const QPalette pal = QApplication::palette();
    setPalette(pal);
    const bool dark = isDarkPalette(pal);
    const QColor window = pal.color(QPalette::Window);
    const QColor base = pal.color(QPalette::Base);
    const QColor text = pal.color(QPalette::WindowText);
    const QColor hint = pal.color(QPalette::Mid);
    const QColor border = dark ? QColor(82, 86, 92) : QColor(210, 214, 220);
    const QColor selectedBg = dark ? QColor(47, 51, 57) : QColor(238, 241, 245);
    const QColor hoverBorder = dark ? QColor(142, 148, 156) : QColor(118, 126, 136);

    const QString styleSheet = QStringLiteral(
        "QDialog#ImuVisualizationDialog, QDialog#ImuVisualizationWidget { background: %1; color: %2; }"
        "QFrame#ImuToolbar, QFrame#ImuPlaybackBar, QFrame#ImuVisualizationPanel { background: %3; border: 1px solid %4; border-radius: 6px; }"
        "QFrame#ImuToolbarSeparator, QFrame#ImuMetricSeparator, QFrame#ImuMetricVerticalSeparator { color: %4; background: %4; border: none; }"
        "QFrame#ImuMetricSeparator { min-height: 1px; max-height: 1px; }"
        "QFrame#ImuMetricVerticalSeparator { min-width: 1px; max-width: 1px; }"
        "QLabel#ImuPanelTitle, QLabel#ImuDeviceModel { color: %2; font-weight: 600; }"
        "QLabel#ImuPanelHint, QLabel#ImuMetricSectionTitle { color: %5; }"
        "QLabel#ImuDeviceSourceTag { color: %2; }"
        "QLabel#ImuMetricName { font-weight: 600; }"
        "QLabel#ImuMetricValue { color: %2; }"
        "QListWidget#ImuDeviceList { background: transparent; border: none; outline: 0; }"
        "QListWidget#ImuDeviceList::item { border: none; padding: 0; background: transparent; }"
        "QWidget#ImuDeviceCard { background: %3; border: 1px solid %4; border-radius: 6px; }"
        "QWidget#ImuDeviceCard:hover { border-color: %6; }"
        "QWidget#ImuDeviceCard[selected=\"true\"] { background: %7; border-color: %6; }"
        "QToolButton#ImuPinButton { color: %2; background: transparent; border: 1px solid transparent; border-radius: 4px; }"
        "QToolButton#ImuPinButton:hover { background: %7; border-color: %6; }"
        "QToolButton#ImuPinButton:pressed, QToolButton#ImuPinButton:checked { background: %7; border-color: %6; }")
        .arg(colorName(window))
        .arg(colorName(text))
        .arg(colorName(base))
        .arg(colorName(border))
        .arg(colorName(hint))
        .arg(colorName(hoverBorder))
        .arg(colorName(selectedBg));
    if (this->styleSheet() != styleSheet) {
        setStyleSheet(styleSheet);
    }
    updateDeviceCardSelection();

    if (m_orientationView) {
        m_orientationView->refreshTheme();
    }
    ThemeIconUtils::refreshObject(this);
}

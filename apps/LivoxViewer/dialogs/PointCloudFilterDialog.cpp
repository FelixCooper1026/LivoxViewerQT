#include "LivoxViewerWindow.h"
#include "DialogWindowUtils.h"

#include <QColorDialog>
#include <QListWidget>
#include <QMessageBox>
#include <QRadioButton>
#include <QScreen>
#include <QSignalBlocker>
#include <QTimer>

#include <vector>

namespace {
using namespace PointCloudFilter;

QString hexTag(int tag)
{
    return "0x" + QString::number(tag, 16).rightJustified(2, '0').toUpper();
}

const QStringList fields{"保留位", "近处回吸噪点", "雨雾、灰尘等微小颗粒", "相近物体间的粘连点云"};
const QStringList confidence{"置信度优", "置信度中", "置信度差", "置信度极差"};

QString describeTag(int tag)
{
    QStringList parts;
    for (int i = 0; i < 4; ++i) {
        const int value = (tag >> (6 - i * 2)) & 3;
        if (value) parts << (i == 0 ? QString("保留位 %1").arg(value) : fields[i] + confidence[value]);
    }
    return parts.isEmpty() ? QString("默认置信度优点云") : parts.join("、");
}

class FilterDialog : public QDialog
{
public:
    FilterDialog(QScreen* targetScreen, Config& settings);
    QTimer refresh;
    QLabel* timing = new QLabel;
    void resetTiming() { timing->setText(config.enabled() ? "滤波耗时：—" : "滤波未启动"); }

private:
    Config& config;
    std::vector<std::function<void()>> loadControls;
    QSpinBox* tag = new QSpinBox;
    QSpinBox* bits[4];
    QLabel* descriptions[4];
    QListWidget* tags = new QListWidget;
    QPushButton* addTag = new QPushButton;
    QPushButton* removeTag = new QPushButton("移除选中项");
    QPushButton* clearTags = new QPushButton("清空列表");
    QPushButton* swatch = new QPushButton;

    void load();
    QGridLayout* section(QVBoxLayout* column, const QString& name, bool& enabled);
    QDoubleSpinBox* number(float& value, double low, double high, double step, int decimals = 2);
    QSpinBox* integer(int& value, int max);
    void range(QGridLayout* grid, const QString& title, Range& value, double low, double high);
    void box(QGridLayout* grid, Box& value);
    QGroupBox* buildRoi();
    void buildGeometry(QVBoxLayout* column);
    void buildTags(QVBoxLayout* column);
    void syncTag(int value);
    void refreshList();
    void setNoiseColor(const QColor& color);
};

QGridLayout* FilterDialog::section(QVBoxLayout* column, const QString& name, bool& enabled)
{
    auto* check = new QCheckBox(name);
    auto* panel = new QGroupBox;
    auto* grid = new QGridLayout(panel);
    grid->setContentsMargins(9, 6, 9, 6);
    grid->setVerticalSpacing(4);
    grid->setHorizontalSpacing(7);
    column->addWidget(check);
    column->addWidget(panel);
    connect(check, &QCheckBox::toggled, panel, &QWidget::setEnabled);
    connect(check, &QCheckBox::toggled, this, [this, &enabled](bool on) {
        enabled = on;
        refresh.start();
    });
    loadControls.push_back([check, panel, &enabled] {
        check->setChecked(enabled);
        panel->setEnabled(enabled);
    });
    return grid;
}

QDoubleSpinBox* FilterDialog::number(float& value, double low, double high, double step, int decimals)
{
    auto* spin = new QDoubleSpinBox;
    spin->setDecimals(decimals);
    spin->setRange(low, high);
    spin->setSingleStep(step);
    spin->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    spin->setMinimumWidth(70);
    connect(spin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this, &value](double v) {
        value = float(v);
        refresh.start();
    });
    loadControls.push_back([spin, &value] {
        const QSignalBlocker block(spin);
        spin->setValue(value);
    });
    return spin;
}

QSpinBox* FilterDialog::integer(int& value, int max)
{
    auto* spin = new QSpinBox;
    spin->setRange(1, max);
    connect(spin, QOverload<int>::of(&QSpinBox::valueChanged), this, [this, &value](int v) {
        value = v;
        refresh.start();
    });
    loadControls.push_back([spin, &value] {
        const QSignalBlocker block(spin);
        spin->setValue(value);
    });
    return spin;
}

void FilterDialog::range(QGridLayout* grid, const QString& title, Range& value, double low, double high)
{
    const int row = grid->count() / 4;
    auto* from = number(value.min, low, high, 0.1);
    auto* to = number(value.max, low, high, 0.1);
    grid->addWidget(new QLabel(title), row, 0);
    grid->addWidget(from, row, 1);
    grid->addWidget(new QLabel("～"), row, 2);
    grid->addWidget(to, row, 3);
    grid->setColumnStretch(1, 1);
    grid->setColumnStretch(3, 1);
    connect(from, QOverload<double>::of(&QDoubleSpinBox::valueChanged), to,
            [to](double v) { if (v > to->value()) to->setValue(v); });
    connect(to, QOverload<double>::of(&QDoubleSpinBox::valueChanged), from,
            [from](double v) { if (v < from->value()) from->setValue(v); });
}

void FilterDialog::box(QGridLayout* grid, Box& value)
{
    range(grid, "X 范围 (m)", value.x, -100000, 100000);
    range(grid, "Y 范围 (m)", value.y, -100000, 100000);
    range(grid, "Z 范围 (m)", value.z, -100000, 100000);
}

QGroupBox* FilterDialog::buildRoi()
{
    auto* group = new QGroupBox("ROI 设置（滤波生效范围）");
    auto* area = new QVBoxLayout(group);
    area->addWidget(new QLabel("仅对所有已启用范围的交集执行滤波，范围外的点保持不变。未启用任何范围时，滤波对全部点云生效。"));
    auto* row = new QHBoxLayout;
    area->addLayout(row);
    row->setSpacing(12);
    auto region = [this, row](const QString& title, bool& enabled) {
        auto* column = new QVBoxLayout;
        column->setSpacing(4);
        row->addLayout(column, 1);
        return section(column, title, enabled);
    };

    auto* fov = region("传感器视场角 (FOV)", config.fovEnabled);
    range(fov, "水平视场角 H-FOV (°)", config.horizontal, -180, 180);
    range(fov, "垂直视场角 V-FOV (°)", config.vertical, -90, 90);
    auto* radial = region("径向距离范围 (Radial Distance / 球壳)", config.radialEnabled);
    range(radial, "径向距离 R (m)", config.radial, 0, 100000);
    box(region("3D 笛卡尔边界框 (Bounding Box)", config.boxEnabled), config.roi);
    return group;
}

void FilterDialog::buildGeometry(QVBoxLayout* column)
{
    auto* pass = section(column, "直通滤波 (PassThrough)", config.passEnabled);
    box(pass, config.pass);
    auto* keep = new QRadioButton("保留范围内");
    auto* exclude = new QRadioButton("剔除范围内");
    pass->addWidget(keep, 3, 0, 1, 2);
    pass->addWidget(exclude, 3, 2, 1, 2);
    connect(keep, &QRadioButton::toggled, this, [this](bool on) {
        config.keepInside = on;
        refresh.start();
    });
    loadControls.push_back([this, keep, exclude] { (config.keepInside ? keep : exclude)->setChecked(true); });

    column->addStretch();
    auto* stat = section(column, "统计滤波 (StatisticalOutlier)", config.statisticalEnabled);
    stat->addWidget(new QLabel("邻近点数 (MeanK)"), 0, 0);
    stat->addWidget(integer(config.meanK, 256), 0, 1);
    stat->addWidget(new QLabel("标准差倍数"), 0, 2);
    stat->addWidget(number(config.stddev, 0, 100, 0.1), 0, 3);
    stat->setColumnStretch(3, 1);

    column->addStretch();
    auto* radius = section(column, "半径滤波 (RadiusOutlier)", config.radiusEnabled);
    radius->addWidget(new QLabel("搜索半径 (m)"), 0, 0);
    radius->addWidget(number(config.radius, 0.001, 100000, 0.01, 3), 0, 1);
    radius->addWidget(new QLabel("最小邻近点数"), 0, 2);
    radius->addWidget(integer(config.minNeighbors, 10000), 0, 3);
    radius->setColumnStretch(1, 1);

    column->addStretch();
    auto* voxel = section(column, "体素滤波 (VoxelGrid 下采样)", config.voxelEnabled);
    voxel->parentWidget()->setToolTip("每个体素保留最接近质心的原始点。下采样点不计为噪点。");
    for (int i = 0; i < 3; ++i) {
        voxel->addWidget(new QLabel(QString("%1 (m)").arg("XYZ"[i])), 0, 2 * i);
        voxel->addWidget(number(config.voxelSize[i], 0.001, 1000, 0.01, 3), 0, 2 * i + 1);
        voxel->setColumnStretch(2 * i + 1, 1);
    }
}

void FilterDialog::syncTag(int value)
{
    for (int i = 0; i < 4; ++i) {
        const QSignalBlocker block(bits[i]);
        const int field = (value >> (6 - 2 * i)) & 3;
        bits[i]->setValue(field);
        descriptions[i]->setText(i == 0 ? fields[i] : fields[i] + "（" + confidence[field] + "）");
    }
    const bool exists = config.noiseTags.contains(uint8_t(value));
    addTag->setEnabled(!exists);
    addTag->setText(exists ? "已在列表中" : "＋ 添加到滤噪列表");
}

void FilterDialog::refreshList()
{
    tags->clear();
    for (int v : config.noiseTags) {
        tags->addItem(QString("Tag %1 (%2)  %3").arg(v).arg(hexTag(v), describeTag(v)));
    }
    clearTags->setEnabled(!config.noiseTags.isEmpty());
    removeTag->setEnabled(false);
    syncTag(tag->value());
}

void FilterDialog::buildTags(QVBoxLayout* column)
{
    auto* manual = new QHBoxLayout;
    tag->setRange(0, 255);
    manual->addWidget(new QLabel("手动输入 Tag 值 (0–255)"));
    manual->addWidget(tag, 1);
    manual->addWidget(addTag);
    column->addLayout(manual);

    auto* grid = new QGridLayout;
    grid->setVerticalSpacing(6);
    grid->setColumnStretch(3, 1);
    for (int i = 0; i < 4; ++i) {
        auto* dot = new QLabel("●");
        dot->setStyleSheet("color: #5999ec; font-size: 9px;");
        bits[i] = new QSpinBox;
        bits[i]->setRange(0, 3);
        descriptions[i] = new QLabel;
        grid->addWidget(dot, i, 0);
        grid->addWidget(new QLabel(QString("Bit[%1-%2]").arg(7 - 2 * i).arg(6 - 2 * i)), i, 1);
        grid->addWidget(bits[i], i, 2);
        grid->addWidget(descriptions[i], i, 3);
        connect(bits[i], QOverload<int>::of(&QSpinBox::valueChanged), this, [this, i](int value) {
            const int shift = 6 - 2 * i;
            tag->setValue((tag->value() & ~(3 << shift)) | (value << shift));
        });
    }
    connect(tag, QOverload<int>::of(&QSpinBox::valueChanged), this, &FilterDialog::syncTag);
    column->addLayout(grid);

    tags->setWordWrap(true);
    tags->setTextElideMode(Qt::ElideNone);
    tags->setResizeMode(QListView::Adjust);
    tags->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    tags->setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);
    tags->setVerticalScrollMode(QAbstractItemView::ScrollPerPixel);
    tags->setSelectionMode(QAbstractItemView::ExtendedSelection);
    tags->setMinimumHeight(95);
    tags->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Ignored);
    tags->setStyleSheet("QListWidget::item { padding: 4px; border-bottom: 1px solid palette(midlight); }");
    column->addWidget(tags, 1);
    auto* buttons = new QHBoxLayout;
    buttons->addWidget(removeTag);
    buttons->addWidget(clearTags);
    column->addLayout(buttons);

    connect(addTag, &QPushButton::clicked, this, [this] {
        config.noiseTags.append(uint8_t(tag->value()));
        refreshList();
        refresh.start();
        tags->scrollToBottom();
    });
    connect(tags, &QListWidget::itemSelectionChanged, this, [this] {
        removeTag->setEnabled(!tags->selectedItems().isEmpty());
    });
    connect(removeTag, &QPushButton::clicked, this, [this] {
        for (int i = tags->count() - 1; i >= 0; --i) {
            if (tags->item(i)->isSelected()) config.noiseTags.removeAt(i);
        }
        refreshList();
        refresh.start();
    });
    connect(clearTags, &QPushButton::clicked, this, [this] {
        config.noiseTags.clear();
        refreshList();
        refresh.start();
    });
}

void FilterDialog::setNoiseColor(const QColor& color)
{
    config.noiseColor = color;
    swatch->setStyleSheet(QString("background-color: %1; border: 3px solid palette(mid); border-radius: 3px;")
                             .arg(color.name()));
}

void FilterDialog::load()
{
    for (const auto& update : loadControls) update();
    tag->setValue(0);
    refreshList();
    setNoiseColor(config.noiseColor);
}

FilterDialog::FilterDialog(QScreen* targetScreen, Config& settings) : QDialog(nullptr), config(settings)
{
    setWindowTitle("点云滤波");
    setAttribute(Qt::WA_DeleteOnClose);
    setAttribute(Qt::WA_QuitOnClose, false);
    DialogWindowUtils::enableTopLevelWindowControls(this);
    // Coalesce linked controls (range endpoints, output modes) within one event loop turn.
    refresh.setSingleShot(true);
    auto* root = new QVBoxLayout(this);
    auto* scroll = new QScrollArea;
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setWidgetResizable(true);
    auto* content = new QWidget;
    auto* layout = new QVBoxLayout(content);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(8);
    auto* pipeline = new QGroupBox("处理流水线");
    auto* stages = new QHBoxLayout(pipeline);
    stages->setContentsMargins(10, 6, 10, 6);
    const QStringList names{"Tag 值滤波", "直通滤波", "统计滤波", "半径滤波", "体素滤波"};
    for (int i = 0; i < names.size(); ++i) {
        if (i) stages->addWidget(new QLabel(" → "));
        auto* label = new QLabel(QString("%1. %2").arg(i + 1).arg(names[i]));
        label->setStyleSheet("padding: 5px 9px; border-radius: 3px; border: 1px solid palette(mid);"
                             "background: palette(button); color: palette(button-text);");
        stages->addWidget(label);
    }
    stages->addStretch();
    stages->addWidget(timing);
    layout->addWidget(pipeline);
    layout->addWidget(buildRoi());
    auto* columns = new QHBoxLayout;
    columns->setSpacing(10);
    auto column = [columns](const QString& title) {
        auto* group = new QGroupBox(title);
        auto* panel = new QVBoxLayout(group);
        panel->setSpacing(5);
        columns->addWidget(group, 1);
        return panel;
    };
    buildTags(column("Tag 值滤波"));
    buildGeometry(column("空间与几何滤波"));
    layout->addLayout(columns, 1);
    scroll->setWidget(content);
    root->addWidget(scroll, 1);

    auto* footer = new QHBoxLayout;
    auto* highlight = new QCheckBox("高亮显示噪点");
    auto* remove = new QCheckBox("移除噪点（仅影响显示，原始数据仍会输出）");
    swatch->setFixedSize(26, 26);
    swatch->setToolTip("选择噪点高亮颜色");
    connect(swatch, &QPushButton::clicked, this, [this] {
        const QColor color = QColorDialog::getColor(config.noiseColor, this, "噪点高亮颜色");
        if (color.isValid()) {
            setNoiseColor(color);
            refresh.start();
        }
    });
    connect(highlight, &QCheckBox::toggled, this, [this, remove](bool on) {
        config.showNoisePoints = on;
        swatch->setEnabled(on);
        if (on) remove->setChecked(false);
        refresh.start();
    });
    connect(remove, &QCheckBox::toggled, this, [this, highlight](bool on) {
        config.removeNoisePoints = on;
        if (on) highlight->setChecked(false);
        refresh.start();
    });
    loadControls.push_back([this, highlight, remove] {
        highlight->setChecked(config.showNoisePoints);
        remove->setChecked(config.removeNoisePoints);
        swatch->setEnabled(config.showNoisePoints);
    });
    footer->addWidget(new QLabel("噪点处理与输出设置"));
    footer->addWidget(highlight);
    footer->addWidget(swatch);
    footer->addSpacing(12);
    footer->addWidget(remove);
    footer->addStretch();
    auto* reset = new QPushButton("重置参数");
    auto* closeButton = new QPushButton("关闭");
    connect(reset, &QPushButton::clicked, this, [this] {
        QMessageBox confirm(QMessageBox::Question, "重置滤波参数",
                            "确定要恢复所有滤波参数的默认值并清空 Tag 滤噪列表吗？",
                            QMessageBox::Reset | QMessageBox::Cancel, this);
        confirm.button(QMessageBox::Reset)->setText("重置");
        confirm.button(QMessageBox::Cancel)->setText("取消");
        confirm.setDefaultButton(QMessageBox::Cancel);
        if (confirm.exec() != QMessageBox::Reset) return;
        config = Config{};
        load();
        refresh.start();
    });
    connect(closeButton, &QPushButton::clicked, this, &QDialog::close);
    for (auto* button : {reset, closeButton}) {
        button->setAutoDefault(false);
        button->setMinimumSize(90, 29);
        footer->addWidget(button);
    }
    root->addLayout(footer);
    load();
    resetTiming();
    refresh.stop();
    const QRect available = targetScreen->availableGeometry();
    const QSize desired = content->sizeHint().expandedTo(QSize(1190, 555)) + QSize(32, 70);
    resize(desired.boundedTo(available.size() - QSize(36, 70)));
    move(available.center() - rect().center());
}

} // namespace

void LivoxViewerWindow::showPointCloudFilterDialog()
{
    if (!filterState.dialog) {
        auto* dialog = new FilterDialog(screen(), filterState.config);
        filterState.dialog = dialog;
        filterState.timing = dialog->timing;
        auto refreshClouds = [this] {
            realtimeProjectionNeedsReset = true;
            for (auto& session : playbackStatesByTab) session.resetSlidingWindow();
            if (playbackState.active && playbackState.frame >= 0) {
                playbackState.resetSlidingWindow();
                showLvx2PlaybackFrame(playbackState.frame);
            }
            if (slamPointCloudView) {
                slamPointCloudView->clearPointCloudSegments();
                slamWorldDisplayedSegmentStart = slamWorldDisplayedSegmentEnd = 0;
                refreshSlamWorldPointCloud();
            }
        };
        connect(&dialog->refresh, &QTimer::timeout, this, [dialog, refreshClouds] {
            dialog->resetTiming();
            refreshClouds();
        });
        connect(dialog, &QDialog::finished, this, [this, dialog, refreshClouds] {
            const bool needsRefresh = filterState.config.enabled() || dialog->refresh.isActive();
            dialog->refresh.stop();
            filterState.dialog.clear();
            filterState.timing.clear();
            if (needsRefresh) refreshClouds();
        });
        if (filterState.config.enabled()) dialog->refresh.start();
    }
    DialogWindowUtils::showAndActivate(filterState.dialog);
}

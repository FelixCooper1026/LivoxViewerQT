#include "LivoxViewerWindow.h"
#include "NetworkInterfaceService.h"
#include "LidarParameterService.h"
#include "widgets/ParameterOptionButtons.h"
#include "widgets/SelectionThicknessPanel.h"
#include "widgets/SwitchCheckBox.h"
#include <QAbstractSpinBox>
#include <QApplication>
#include <QButtonGroup>
#include <QHeaderView>
#include <QPalette>
#include <QSizePolicy>
#include <QTableView>
#include <QToolButton>
#include <QSignalBlocker>
#include <cstring>

namespace {

struct ParameterOption
{
    QString text;
    int id;
};

QString parameterOptionButtonTheme()
{
    return QApplication::palette().color(QPalette::Window).lightness() < 128
        ? QStringLiteral("dark")
        : QStringLiteral("light");
}

QWidget* createParameterOptionButtons(const QVector<ParameterOption>& options, int currentIndex, QWidget* parent)
{
    QWidget* container = new QWidget(parent);
    container->setProperty(ParameterOptionButtons::kControlProperty, true);
    container->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);

    QGridLayout* layout = new QGridLayout(container);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setHorizontalSpacing(4);
    layout->setVerticalSpacing(4);

    QButtonGroup* group = new QButtonGroup(container);
    group->setObjectName(ParameterOptionButtons::groupObjectName());
    group->setExclusive(true);

    const int columnCount = options.size() > 2 ? 2 : options.size();
    for (int i = 0; i < options.size(); ++i) {
        QToolButton* button = new QToolButton(container);
        button->setText(options.at(i).text);
        button->setToolButtonStyle(Qt::ToolButtonTextOnly);
        button->setCheckable(true);
        button->setCursor(Qt::PointingHandCursor);
        button->setMinimumHeight(30);
        button->setMinimumWidth(button->fontMetrics().horizontalAdvance(options.at(i).text) + 22);
        button->setSizePolicy(QSizePolicy::Minimum, QSizePolicy::Fixed);
        button->setProperty("parameterOptionButton", true);
        button->setProperty("parameterOptionOrder", i);
        button->setProperty("parameterOptionButtonTheme", parameterOptionButtonTheme());
        button->setStyleSheet(
            "QToolButton {"
            "  border: 1px solid transparent;"
            "  border-radius: 15px;"
            "  padding: 4px 10px;"
            "  background: transparent;"
            "  color: palette(button-text);"
            "}"
            "QToolButton:hover {"
            "  background: transparent;"
            "  border-color: palette(mid);"
            "  color: palette(button-text);"
            "}"
            "QToolButton:pressed {"
            "  background: palette(alternate-base);"
            "  border-color: transparent;"
            "  color: palette(window-text);"
            "}"
            "QToolButton[parameterOptionButtonTheme=\"dark\"]:checked {"
            "  background: palette(window-text);"
            "  border-color: transparent;"
            "  color: palette(window);"
            "}"
            "QToolButton[parameterOptionButtonTheme=\"dark\"]:checked:hover {"
            "  background: palette(window-text);"
            "  border-color: palette(mid);"
            "  color: palette(window);"
            "}"
            "QToolButton[parameterOptionButtonTheme=\"dark\"]:checked:pressed {"
            "  background: palette(mid);"
            "  border-color: transparent;"
            "  color: palette(window-text);"
            "}"
            "QToolButton[parameterOptionButtonTheme=\"light\"]:checked {"
            "  background: #d8d8d8;"
            "  border-color: transparent;"
            "  color: #202020;"
            "  font-weight: 600;"
            "}"
            "QToolButton[parameterOptionButtonTheme=\"light\"]:checked:hover {"
            "  background: #d0d0d0;"
            "  border-color: palette(mid);"
            "  color: #202020;"
            "}"
            "QToolButton[parameterOptionButtonTheme=\"light\"]:checked:pressed {"
            "  background: #c6c6c6;"
            "  border-color: transparent;"
            "  color: #202020;"
            "}"
        );

        group->addButton(button, options.at(i).id);
        layout->addWidget(button, i / columnCount, i % columnCount);
    }

    for (int column = 0; column < columnCount; ++column) {
        layout->setColumnStretch(column, 0);
    }
    ParameterOptionButtons::setCurrentIndex(container, currentIndex);
    return container;
}

QFrame* createBasicConfigSection(const QString& title, QWidget* control, QWidget* parent)
{
    QFrame* section = new QFrame(parent);
    section->setObjectName("BasicConfigSection");
    section->setFrameShape(QFrame::StyledPanel);
    section->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    section->setStyleSheet("QFrame#BasicConfigSection { border: 1px solid palette(mid); border-radius: 6px; background: palette(base); }");

    QHBoxLayout* layout = new QHBoxLayout(section);
    layout->setContentsMargins(8, 4, 8, 4);
    layout->setSpacing(8);

    QLabel* titleLabel = new QLabel(title, section);
    QFont titleFont = titleLabel->font();
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    titleLabel->setMinimumWidth(titleLabel->fontMetrics().horizontalAdvance("异常时间过滤") + 6);
    titleLabel->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);

    layout->addWidget(titleLabel, 0, Qt::AlignVCenter);
    layout->addWidget(control, 1, Qt::AlignVCenter);
    return section;
}

QFrame* createStatusInfoSection(const QString& title, QLabel* valueLabel, QWidget* parent)
{
    QFrame* section = new QFrame(parent);
    section->setObjectName("StatusInfoSection");
    section->setFrameShape(QFrame::NoFrame);
    section->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    section->setStyleSheet(
        "QFrame#StatusInfoSection {"
        "  border: 0;"
        "  border-bottom: 1px solid palette(mid);"
        "  background: transparent;"
        "}"
    );

    QHBoxLayout* layout = new QHBoxLayout(section);
    layout->setContentsMargins(0, 7, 0, 7);
    layout->setSpacing(12);

    QLabel* titleLabel = new QLabel(title, section);
    QFont titleFont = titleLabel->font();
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    titleLabel->setMinimumWidth(titleLabel->fontMetrics().horizontalAdvance("时间同步类型") + 12);
    titleLabel->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);

    valueLabel->setParent(section);
    valueLabel->setWordWrap(true);
    valueLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
    valueLabel->setTextFormat(Qt::PlainText);
    valueLabel->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
    valueLabel->setMinimumWidth(0);
    valueLabel->setMinimumHeight(20);
    valueLabel->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    valueLabel->setStyleSheet("QLabel { background: transparent; color: palette(window-text); padding: 0; border: none; }");

    layout->addWidget(titleLabel, 0, Qt::AlignVCenter);
    layout->addWidget(valueLabel, 1, Qt::AlignVCenter);
    return section;
}

QFrame* createConfigPanelSection(const QString& title, QWidget* content, QWidget* parent)
{
    QFrame* section = new QFrame(parent);
    section->setObjectName("ConfigPanelSection");
    section->setFrameShape(QFrame::StyledPanel);
    section->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    section->setStyleSheet("QFrame#ConfigPanelSection { border: 1px solid palette(mid); border-radius: 6px; background: palette(base); }");

    QVBoxLayout* layout = new QVBoxLayout(section);
    layout->setContentsMargins(8, 6, 8, 8);
    layout->setSpacing(6);

    QLabel* titleLabel = new QLabel(title, section);
    QFont titleFont = titleLabel->font();
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    layout->addWidget(titleLabel);

    content->setParent(section);
    content->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    layout->addWidget(content);
    return section;
}

QTabWidget* createPanelTabs(QWidget* parent, const QString& name)
{
    auto* tabs = new QTabWidget(parent);
    tabs->setObjectName(name);
    tabs->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    tabs->setMinimumWidth(0);
    tabs->setDocumentMode(true);
    tabs->tabBar()->setDrawBase(false);
    tabs->tabBar()->setExpanding(false);
    tabs->tabBar()->setElideMode(Qt::ElideNone);
    tabs->tabBar()->setUsesScrollButtons(false);
    tabs->setStyleSheet(QStringLiteral(
        "QTabWidget#%1::pane {"
        "  border: none;"
        "}"
        "QTabWidget#%1 QTabBar {"
        "  qproperty-drawBase: false;"
        "  border: none;"
        "  background: transparent;"
        "}"
        "QTabWidget#%1 QTabBar::base {"
        "  border: none;"
        "  background: transparent;"
        "}"
        "QTabWidget#%1 QTabBar::tab {"
        "  border: none;"
        "  border-bottom: 2px solid transparent;"
        "  background: transparent;"
        "  padding: 5px 8px;"
        "  margin-right: 2px;"
        "}"
        "QTabWidget#%1 QTabBar::tab:selected {"
        "  color: #2f8cff;"
        "  border-bottom-color: #2f8cff;"
        "  font-weight: 600;"
        "}"
        "QTabWidget#%1 QTabBar::tab:!selected {"
        "  color: palette(window-text);"
        "}"
    ).arg(name));
    return tabs;
}

} // namespace

void LivoxViewerWindow::createParameterPanel()
{
    // 右侧：参数 Dock（包含标签页）
    paramsDock = new QDockWidget("参数", this);
    paramsDock->setObjectName("ParamsDock");
    paramsDock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
    paramsDock->setStyleSheet(QStringLiteral(
        "QDockWidget#ParamsDock {"
        "  border: none;"
        "}"
        "QDockWidget#ParamsDock::title {"
        "  border: none;"
        "}"
    ));
    QWidget* hiddenParamsTitleBar = new QWidget(paramsDock);
    hiddenParamsTitleBar->setFixedHeight(0);
    paramsDock->setTitleBarWidget(hiddenParamsTitleBar);

    QWidget* paramsDockContent = new QWidget(paramsDock);
    QVBoxLayout* paramsOuterLayout = new QVBoxLayout(paramsDockContent);
    paramsOuterLayout->setContentsMargins(8, 8, 8, 8);
    paramsOuterLayout->setSpacing(8);

    // 点属性 Dock（默认隐藏），尺寸与"参数"一致
    attrDock = new QDockWidget("点属性", this);
    attrDock->setObjectName("AttrDock");
    attrDock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
    attrDock->setStyleSheet(QStringLiteral(
        "QDockWidget#AttrDock {"
        "  border: none;"
        "}"
        "QDockWidget#AttrDock::title {"
        "  border: none;"
        "}"
    ));
    QWidget* hiddenAttrTitleBar = new QWidget(attrDock);
    hiddenAttrTitleBar->setFixedHeight(0);
    attrDock->setTitleBarWidget(hiddenAttrTitleBar);

    auto* attrPages = new QWidget(attrDock);
    auto* pagesLayout = new QVBoxLayout(attrPages);
    pagesLayout->setContentsMargins(8, 8, 8, 8);
    auto* tabs = createPanelTabs(attrPages, QStringLiteral("SelectionTabs"));
    pagesLayout->addWidget(tabs);
    QWidget* attrContent = new QWidget(tabs);
    QVBoxLayout* attrLayout = new QVBoxLayout(attrContent);
    attrLayout->setContentsMargins(0, 8, 0, 0);
    attrLayout->setSpacing(8);

    QFrame* selectionSummaryCard = new QFrame(attrContent);
    selectionSummaryCard->setObjectName("SelectionSummaryCard");
    selectionSummaryCard->setFrameShape(QFrame::StyledPanel);
    selectionSummaryCard->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    selectionSummaryCard->setStyleSheet(
        "QFrame#SelectionSummaryCard {"
        "  border: 1px solid palette(mid);"
        "  border-radius: 6px;"
        "  background: palette(alternate-base);"
        "}"
    );
    QVBoxLayout* summaryLayout = new QVBoxLayout(selectionSummaryCard);
    summaryLayout->setContentsMargins(10, 8, 10, 8);
    summaryLayout->setSpacing(4);
    selectionSummaryLabel = new QLabel("未框选点云", selectionSummaryCard);
    selectionSummaryLabel->setWordWrap(true);
    summaryLayout->addWidget(selectionSummaryLabel);
    attrLayout->addWidget(selectionSummaryCard);

    attrTable = new QTableView(attrContent);
    attrTable->verticalHeader()->setVisible(false);
    attrTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
    attrTable->setSelectionMode(QAbstractItemView::SingleSelection);
    attrTable->setSelectionBehavior(QAbstractItemView::SelectRows);
    attrTable->horizontalHeader()->setStretchLastSection(true);
    attrTable->setSortingEnabled(true);
    attrLayout->addWidget(attrTable);
    tabs->addTab(attrContent, "框选统计");
    thicknessPanel = new SelectionThicknessPanel(tabs);
    tabs->addTab(thicknessPanel, "厚度分析");
    attrDock->setWidget(attrPages);
    addDockWidget(Qt::RightDockWidgetArea, attrDock);
    attrDock->hide();

    // 可配置参数键集合
    QVector<uint16_t> configurableKeysVec = {
        kKeyPclDataType, kKeyPatternMode, kKeyDetectMode, kKeyWorkMode, kKeyImuDataEn,
        kKeyLidarIpCfg, kKeyStateInfoHostIpCfg, kKeyLidarPointDataHostIpCfg, kKeyLidarImuHostIpCfg,
        kKeySetNTPServerIp,
        kKeyFovCfg0, kKeyFovCfg1, kKeyFovCfgEn, kKeyInstallAttitude
    };
    // 状态参数
    QVector<uint16_t> statusKeysVec = {
        kKeySn, kKeyProductInfo, kKeyVersionApp, kKeyVersionLoader, kKeyVersionHardware, kKeyMac,
        kKeyCurWorkState, kKeyCoreTemp, kKeyPowerUpCnt, kKeyLocalTimeNow, kKeyLastSyncTime,
        kKeyTimeOffset, kKeyTimeSyncType, kKeyLidarDiagStatus, kKeyFwType, kKeyHmsCode
    };
    for (uint16_t key : configurableKeysVec) this->parameterState.configurableKeys.insert(key);
    for (uint16_t key : statusKeysVec) this->parameterState.statusKeys.insert(key);

    // 参数标签
    paramTabWidget = createPanelTabs(paramsDockContent, QStringLiteral("ParameterTabs"));

    // 基本配置页
    QWidget* basicTab = new QWidget();
    basicTab->setMinimumWidth(0);
    basicTab->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    QVBoxLayout* basicLayout = new QVBoxLayout(basicTab);
    basicLayout->setSpacing(6);
    basicLayout->setContentsMargins(8, 8, 8, 8);

    auto addBasicOptionRow = [this, basicLayout, basicTab](const QString& title,
                                                           uint16_t key,
                                                           const QVector<ParameterOption>& options,
                                                           int currentIndex) {
        QWidget* optionButtons = createParameterOptionButtons(options, currentIndex, basicTab);
        QWidget* section = createBasicConfigSection(title, optionButtons, basicTab);
        basicLayout->addWidget(section);
        parameterState.sections[key] = section;
        parameterState.controls[key] = optionButtons;
        connect(ParameterOptionButtons::buttonGroup(optionButtons), &QButtonGroup::idToggled, this, [this, key](int, bool checked) {
            if (checked) {
                onParamConfigChanged(key);
            }
        });
    };

    addBasicOptionRow("工作模式", kKeyWorkMode, {{"采样模式", 0}, {"待机模式", 1}}, 0);
    addBasicOptionRow("扫描模式", kKeyPatternMode, {{"非重复扫描", 0}, {"重复扫描", 1}, {"低帧率重复扫描", 2}}, 0);
    addBasicOptionRow("点云格式", kKeyPclDataType, {{"高精度直角", 0}, {"低精度直角", 1}, {"球坐标", 2}, {"双回波直角", 3}}, 0);
    addBasicOptionRow("探测模式", kKeyDetectMode, {{"正常模式", 0}, {"敏感模式", 1}}, 0);
    addBasicOptionRow("IMU数据发送", kKeyImuDataEn, {{"开启", 1}, {"关闭", 0}}, 0);
    addBasicOptionRow("电机转速", kKeySetEscMode, {{"正常转速", 0}, {"低转速", 1}, {"高转速", 2}}, 0);
    addBasicOptionRow("异常时间过滤", kKeySetTimeFilterMode, {{"开启", 0}, {"关闭", 1}}, 0);
    parameterState.controls[kKeySetTimeFilterMode]->setToolTip("开启：丢弃时间戳倒退的点云；关闭：允许时间戳倒退的点云输出。");
    addBasicOptionRow("FOV模式", kKeySetFovMode, {{"Normal", 1}, {"Focus", 0}}, 1);
    addBasicOptionRow("回波模式", kKeySetEchoMode, {{"最强回波", 0}, {"第一回波", 1}}, 0);
    addBasicOptionRow("窗口加热", kKeySetITOCtrl, {{"关闭", 0}, {"强制加热", 1}, {"恒温自动", 2}}, 0);
    parameterState.sections[kKeySetITOCtrl]->setToolTip("窗口玻璃加热：0：关闭；1：强制开启加热；2：恒温自动控制加热。");
    addBasicOptionRow("雨雾过滤", kKeySetFogNoiseFilter, {{"关闭", 0}, {"雨过滤", 1}, {"雾过滤", 2}}, 0);
    addBasicOptionRow("点频", kKeySetPclFreqMod, {{"80k", 0}, {"50k", 1}, {"100k", 2}}, 0);

    QWidget* imuRangeControl = new QWidget(basicTab);
    QGridLayout* imuRangeLayout = new QGridLayout(imuRangeControl);
    imuRangeLayout->setContentsMargins(0, 0, 0, 0);
    auto addImuCombo = [imuRangeControl, imuRangeLayout](int row, const QString& title,
                                                       const QString& name, const QStringList& values) {
        QComboBox* combo = new QComboBox(imuRangeControl);
        combo->setObjectName(name);
        combo->addItems(values);
        imuRangeLayout->addWidget(new QLabel(title, imuRangeControl), row, 0);
        imuRangeLayout->addWidget(combo, row, 1);
    };
    addImuCombo(0, "输出频率", "imuOutputRateCombo", {"200 Hz", "500 Hz", "100 Hz", "50 Hz"});
    addImuCombo(1, "加速度计", "imuAccelRangeCombo", {"±4 g", "±8 g", "±16 g", "±32 g"});
    addImuCombo(2, "陀螺仪", "imuGyroRangeCombo", {"±2000 dps", "±1000 dps", "±500 dps", "±250 dps",
                                               "±125 dps", "±62.5 dps", "±31.25 dps", "±15.625 dps"});
    QPushButton* imuApplyButton = new QPushButton("应用", imuRangeControl);
    imuRangeLayout->addWidget(imuApplyButton, 3, 1, Qt::AlignRight);
    QWidget* imuSection = createConfigPanelSection("IMU配置", imuRangeControl, basicTab);
    basicLayout->addWidget(imuSection);
    parameterState.sections[kKeySetImuRange] = imuSection;
    parameterState.controls[kKeySetImuRange] = imuRangeControl;
    connect(imuApplyButton, &QPushButton::clicked, this, [this]() { onParamConfigChanged(kKeySetImuRange); });

    basicLayout->addStretch();

    paramTabWidget->addTab(basicTab, "基本配置");

    // 网络配置页
    QWidget* networkTab = new QWidget();
    networkTab->setMinimumWidth(0);
    networkTab->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    QVBoxLayout* networkLayout = new QVBoxLayout(networkTab);
    networkLayout->setSpacing(6);
    networkLayout->setContentsMargins(8, 8, 8, 8);

    auto configureIpEdit = [](QLineEdit* edit) {
        edit->setMinimumWidth(0);
        edit->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    };
    auto configureApplyButton = [this](QPushButton* button, const QString& tooltip) {
        button->setText("应用");
        button->setToolTip(tooltip);
        button->setMinimumWidth(fontMetrics().horizontalAdvance("应用") + 28);
        button->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    };

    QWidget* lidarIpContainer = new QWidget(networkTab);
    lidarIpContainer->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    QGridLayout* lidarGrid = new QGridLayout(lidarIpContainer);
    lidarGrid->setContentsMargins(0, 0, 0, 0);
    lidarGrid->setHorizontalSpacing(6);
    lidarGrid->setVerticalSpacing(5);
    lidarGrid->setColumnStretch(1, 1);

    QLineEdit* lidarIpEdit = new QLineEdit(lidarIpContainer);
    QLineEdit* lidarMaskEdit = new QLineEdit(lidarIpContainer);
    QLineEdit* lidarGatewayEdit = new QLineEdit(lidarIpContainer);
    lidarIpEdit->setObjectName("deviceIpEdit");
    lidarMaskEdit->setObjectName("deviceMaskEdit");
    lidarGatewayEdit->setObjectName("deviceGatewayEdit");
    configureIpEdit(lidarIpEdit);
    configureIpEdit(lidarMaskEdit);
    configureIpEdit(lidarGatewayEdit);
    QPushButton* lidarIpButton = new QPushButton(lidarIpContainer);
    configureApplyButton(lidarIpButton, "应用雷达设备自身 IP、子网掩码和网关");

    lidarGrid->addWidget(new QLabel("设备 IP", lidarIpContainer), 0, 0);
    lidarGrid->addWidget(lidarIpEdit, 0, 1);
    lidarGrid->addWidget(new QLabel("子网掩码", lidarIpContainer), 1, 0);
    lidarGrid->addWidget(lidarMaskEdit, 1, 1);
    lidarGrid->addWidget(new QLabel("网关", lidarIpContainer), 2, 0);
    lidarGrid->addWidget(lidarGatewayEdit, 2, 1);
    lidarGrid->addWidget(lidarIpButton, 3, 1, Qt::AlignRight);
    networkLayout->addWidget(createConfigPanelSection("雷达设备网络", lidarIpContainer, networkTab));
    parameterState.controls[kKeyLidarIpCfg] = lidarIpContainer;
    parameterState.sections[kKeyLidarIpCfg] = lidarIpContainer->parentWidget();
    connect(lidarIpButton, &QPushButton::clicked, [this, lidarIpEdit, lidarMaskEdit, lidarGatewayEdit]() { applyIpConfig(kKeyLidarIpCfg, lidarIpEdit->text(), lidarMaskEdit->text(), lidarGatewayEdit->text()); });

    QWidget* targetGroup = new QWidget(networkTab);
    targetGroup->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    QGridLayout* targetLayout = new QGridLayout(targetGroup);
    targetLayout->setContentsMargins(0, 0, 0, 0);
    targetLayout->setHorizontalSpacing(6);
    targetLayout->setVerticalSpacing(5);
    targetLayout->setColumnStretch(0, 1);

    QVector<QLineEdit*> targetIpEdits;
    QPushButton* syncTargetIpButton = new QPushButton("同步目标 IP", targetGroup);
    syncTargetIpButton->setToolTip("将点云数据、IMU数据和推送信息的目标 IP 同步为当前选择网卡的主机 IP");
    syncTargetIpButton->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    targetLayout->addWidget(syncTargetIpButton, 0, 0, 1, 4, Qt::AlignRight);

    int targetRowIndex = 1;
    auto createTargetRow = [&](const QString& title, uint16_t key, int defaultPort, const QString& tooltip) {
        QWidget* row = new QWidget(targetGroup);
        QGridLayout* rowLayout = new QGridLayout(row);
        rowLayout->setContentsMargins(0, 0, 0, 0);
        rowLayout->setHorizontalSpacing(6);
        rowLayout->setVerticalSpacing(5);
        rowLayout->setColumnStretch(0, 1);
        QLabel* titleLabel = new QLabel(title, row);
        QFont titleFont = titleLabel->font();
        titleFont.setBold(true);
        titleLabel->setFont(titleFont);
        titleLabel->setToolTip(tooltip);
        QLineEdit* ipEdit = new QLineEdit(row);
        ipEdit->setObjectName(QString("targetIpEdit_%1").arg(key));
        ipEdit->setToolTip(tooltip);
        configureIpEdit(ipEdit);
        ipEdit->setMinimumWidth(fontMetrics().horizontalAdvance("255.255.255.255") + 8);
        targetIpEdits.append(ipEdit);
        QSpinBox* portEdit = new QSpinBox(row);
        portEdit->setObjectName(QString("targetPortSpin_%1").arg(key));
        portEdit->setToolTip(tooltip);
        portEdit->setRange(1, 65535);
        portEdit->setValue(defaultPort);
        portEdit->setButtonSymbols(QAbstractSpinBox::NoButtons);
        portEdit->setMinimumWidth(fontMetrics().horizontalAdvance("65535") + 24);
        portEdit->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
        QLabel* separator = new QLabel(":", row);
        separator->setAlignment(Qt::AlignCenter);
        QPushButton* applyButton = new QPushButton(row);
        configureApplyButton(applyButton, tooltip);
        rowLayout->addWidget(titleLabel, 0, 0, 1, 4);
        rowLayout->addWidget(ipEdit, 1, 0);
        rowLayout->addWidget(separator, 1, 1);
        rowLayout->addWidget(portEdit, 1, 2);
        rowLayout->addWidget(applyButton, 1, 3);
        targetLayout->addWidget(row, targetRowIndex++, 0, 1, 4);
        parameterState.controls[key] = row;
        parameterState.sections[key] = row;
        connect(applyButton, &QPushButton::clicked, [this, key, ipEdit, portEdit]() { applyHostIpConfig(key, ipEdit->text(), portEdit->value()); });
    };

    createTargetRow("点云数据", kKeyLidarPointDataHostIpCfg, 56301, "应用点云数据发送目标 IP 和端口");
    createTargetRow("IMU数据", kKeyLidarImuHostIpCfg, 56401, "应用 IMU 数据发送目标 IP 和端口");
    createTargetRow("推送信息", kKeyStateInfoHostIpCfg, 56201, "应用状态/推送信息发送目标 IP 和端口");
    connect(syncTargetIpButton, &QPushButton::clicked, this, [this, targetIpEdits]() {
        const QString selectedName = networkInterfaceCombo
            ? networkInterfaceCombo->currentData(Qt::UserRole).toString()
            : QString();
        QString hostIp;
        const auto selectedInterface = NetworkInterfaceService::findInterfaceByName(selectedName);
        if (selectedInterface.has_value()) {
            hostIp = selectedInterface->ipv4;
        } else {
            hostIp = NetworkInterfaceService::currentHostIp();
        }
        if (hostIp.isEmpty()) {
            statusLabelBar->setText("未找到可用主机 IP");
            logMessage("同步目标 IP 失败：未找到可用主机 IP");
            return;
        }
        for (QLineEdit* edit : targetIpEdits) {
            edit->setText(hostIp);
        }
        statusLabelBar->setText(QString("目标 IP 已同步为 %1").arg(hostIp));
        logMessage(QString("数据发送目标 IP 已同步为当前主机 IP: %1").arg(hostIp));
    });
    parameterState.targetIpSection = createConfigPanelSection("数据发送目标", targetGroup, networkTab);
    networkLayout->addWidget(parameterState.targetIpSection);

    QWidget* ntpGroup = new QWidget(networkTab);
    ntpGroup->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    QGridLayout* ntpLayout = new QGridLayout(ntpGroup);
    ntpLayout->setContentsMargins(0, 0, 0, 0);
    ntpLayout->setHorizontalSpacing(6);
    ntpLayout->setVerticalSpacing(5);
    ntpLayout->setColumnStretch(1, 1);

    QLineEdit* ntpIpEdit = new QLineEdit(ntpGroup);
    ntpIpEdit->setObjectName("ntpServerIpEdit");
    ntpIpEdit->setToolTip("应用 NTP 服务器 IP");
    configureIpEdit(ntpIpEdit);
    QPushButton* ntpApplyButton = new QPushButton(ntpGroup);
    configureApplyButton(ntpApplyButton, "应用 NTP 服务器 IP");

    ntpLayout->addWidget(new QLabel("服务器 IP", ntpGroup), 0, 0);
    ntpLayout->addWidget(ntpIpEdit, 0, 1);
    ntpLayout->addWidget(ntpApplyButton, 0, 2);
    networkLayout->addWidget(createConfigPanelSection("NTP 服务器", ntpGroup, networkTab));
    parameterState.controls[kKeySetNTPServerIp] = ntpGroup;
    parameterState.sections[kKeySetNTPServerIp] = ntpGroup->parentWidget();
    connect(ntpApplyButton, &QPushButton::clicked, [this, ntpIpEdit]() { applyNtpServerIpConfig(ntpIpEdit->text()); });

    networkLayout->addStretch();

    paramTabWidget->addTab(networkTab, "网络配置");
    networkTab->setLayout(networkLayout);

    // FOV 配置页
    QWidget* fovTab = new QWidget();
    fovTab->setMinimumWidth(0);
    fovTab->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    QVBoxLayout* fovLayout = new QVBoxLayout(fovTab);
    fovLayout->setSpacing(10);
    fovLayout->setContentsMargins(10, 10, 10, 10);
    QCheckBox* fov0EnableCheck = new SwitchCheckBox(fovTab);
    parameterState.controls[kKeyFovCfgEn] = fov0EnableCheck;
    QCheckBox* fov1EnableCheck = new SwitchCheckBox(fovTab);
    parameterState.controls[0x001F] = fov1EnableCheck;
    connect(fov0EnableCheck, &QCheckBox::toggled, [this, fov0EnableCheck, fov1EnableCheck]() { updateFovEnableState(fov0EnableCheck, fov1EnableCheck); });
    connect(fov1EnableCheck, &QCheckBox::toggled, [this, fov0EnableCheck, fov1EnableCheck]() { updateFovEnableState(fov0EnableCheck, fov1EnableCheck); });

    auto configureFovSpin = [](QSpinBox* spin, int minimum, int maximum) {
        spin->setRange(minimum, maximum);
        spin->setMinimumWidth(72);
        spin->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    };
    auto configureFovApplyButton = [this](QPushButton* button) {
        button->setText("应用");
        button->setMinimumWidth(fontMetrics().horizontalAdvance("应用") + 34);
        button->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    };
    auto createFovSection = [this, fovTab](const QString& title,
                                           QCheckBox* enableSwitch,
                                           QWidget* controls,
                                           QSpinBox* yawStart,
                                           QSpinBox* yawStop,
                                           QSpinBox* pitchStart,
                                           QSpinBox* pitchStop,
                                           QPushButton* applyButton) {
        QFrame* section = new QFrame(fovTab);
        section->setObjectName("FovConfigSection");
        section->setFrameShape(QFrame::StyledPanel);
        section->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        section->setStyleSheet("QFrame#FovConfigSection { border: 1px solid palette(mid); border-radius: 6px; background: palette(base); }");

        QVBoxLayout* sectionLayout = new QVBoxLayout(section);
        sectionLayout->setContentsMargins(10, 8, 10, 10);
        sectionLayout->setSpacing(8);

        QWidget* header = new QWidget(section);
        QHBoxLayout* headerLayout = new QHBoxLayout(header);
        headerLayout->setContentsMargins(0, 0, 0, 0);
        QLabel* titleLabel = new QLabel(title, header);
        QFont titleFont = titleLabel->font();
        titleFont.setBold(true);
        titleLabel->setFont(titleFont);
        headerLayout->addWidget(titleLabel);
        headerLayout->addStretch();
        headerLayout->addWidget(enableSwitch);
        sectionLayout->addWidget(header);

        controls->setParent(section);
        controls->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        QGridLayout* grid = new QGridLayout(controls);
        grid->setContentsMargins(0, 0, 0, 0);
        grid->setHorizontalSpacing(8);
        grid->setVerticalSpacing(6);
        grid->addWidget(new QLabel("水平", controls), 0, 0);
        grid->addWidget(yawStart, 0, 1);
        grid->addWidget(new QLabel("~", controls), 0, 2, Qt::AlignCenter);
        grid->addWidget(yawStop, 0, 3);
        grid->addWidget(new QLabel("垂直", controls), 1, 0);
        grid->addWidget(pitchStart, 1, 1);
        grid->addWidget(new QLabel("~", controls), 1, 2, Qt::AlignCenter);
        grid->addWidget(pitchStop, 1, 3);
        grid->addWidget(applyButton, 2, 0, 1, 4, Qt::AlignRight);
        grid->setColumnStretch(1, 1);
        grid->setColumnStretch(3, 1);
        sectionLayout->addWidget(controls);
        return section;
    };

    QSpinBox* fov0YawStartEdit = new QSpinBox();
    QSpinBox* fov0YawStopEdit = new QSpinBox();
    QSpinBox* fov0PitchStartEdit = new QSpinBox();
    QSpinBox* fov0PitchStopEdit = new QSpinBox();
    QPushButton* fov0Button = new QPushButton();
    configureFovSpin(fov0YawStartEdit, 0, 360);
    configureFovSpin(fov0YawStopEdit, 0, 360);
    configureFovSpin(fov0PitchStartEdit, -10, 60);
    configureFovSpin(fov0PitchStopEdit, -10, 60);
    configureFovApplyButton(fov0Button);
    QWidget* fov0Container = new QWidget();
    fovLayout->addWidget(createFovSection("FOV0配置", fov0EnableCheck, fov0Container, fov0YawStartEdit, fov0YawStopEdit, fov0PitchStartEdit, fov0PitchStopEdit, fov0Button));
    parameterState.controls[kKeyFovCfg0] = fov0Container;
    parameterState.sections[kKeyFovCfg0] = fov0Container->parentWidget();
    connect(fov0Button, &QPushButton::clicked, [this, fov0YawStartEdit, fov0YawStopEdit, fov0PitchStartEdit, fov0PitchStopEdit]() { applyFovConfig(kKeyFovCfg0, fov0YawStartEdit->value(), fov0YawStopEdit->value(), fov0PitchStartEdit->value(), fov0PitchStopEdit->value()); });

    QSpinBox* fov1YawStartEdit = new QSpinBox();
    QSpinBox* fov1YawStopEdit = new QSpinBox();
    QSpinBox* fov1PitchStartEdit = new QSpinBox();
    QSpinBox* fov1PitchStopEdit = new QSpinBox();
    QPushButton* fov1Button = new QPushButton();
    configureFovSpin(fov1YawStartEdit, 0, 360);
    configureFovSpin(fov1YawStopEdit, 0, 360);
    configureFovSpin(fov1PitchStartEdit, -10, 60);
    configureFovSpin(fov1PitchStopEdit, -10, 60);
    configureFovApplyButton(fov1Button);
    QWidget* fov1Container = new QWidget();
    fovLayout->addWidget(createFovSection("FOV1配置", fov1EnableCheck, fov1Container, fov1YawStartEdit, fov1YawStopEdit, fov1PitchStartEdit, fov1PitchStopEdit, fov1Button));
    parameterState.controls[kKeyFovCfg1] = fov1Container;
    parameterState.sections[kKeyFovCfg1] = fov1Container->parentWidget();
    connect(fov1Button, &QPushButton::clicked, [this, fov1YawStartEdit, fov1YawStopEdit, fov1PitchStartEdit, fov1PitchStopEdit]() { applyFovConfig(kKeyFovCfg1, fov1YawStartEdit->value(), fov1YawStopEdit->value(), fov1PitchStartEdit->value(), fov1PitchStopEdit->value()); });

    QDoubleSpinBox* rollEdit = new QDoubleSpinBox();
    QDoubleSpinBox* pitchEdit = new QDoubleSpinBox();
    QDoubleSpinBox* yawEdit = new QDoubleSpinBox();
    QSpinBox* xEdit = new QSpinBox();
    QSpinBox* yEdit = new QSpinBox();
    QSpinBox* zEdit = new QSpinBox();
    QPushButton* attitudeButton = new QPushButton("应用");
    rollEdit->setRange(-180.0, 180.0);
    pitchEdit->setRange(-90.0, 90.0);
    yawEdit->setRange(-180.0, 180.0);
    xEdit->setRange(-10000, 10000);
    yEdit->setRange(-10000, 10000);
    zEdit->setRange(-10000, 10000);

    auto configureAttitudeSpin = [](QAbstractSpinBox* spin) {
        spin->setMinimumWidth(76);
        spin->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    };
    configureAttitudeSpin(rollEdit);
    configureAttitudeSpin(pitchEdit);
    configureAttitudeSpin(yawEdit);
    configureAttitudeSpin(xEdit);
    configureAttitudeSpin(yEdit);
    configureAttitudeSpin(zEdit);

    QWidget* attitudeContent = new QWidget(fovTab);
    QGridLayout* attitudeGrid = new QGridLayout(attitudeContent);
    attitudeGrid->setContentsMargins(0, 0, 0, 0);
    attitudeGrid->setHorizontalSpacing(8);
    attitudeGrid->setVerticalSpacing(5);
    attitudeGrid->addWidget(new QLabel("Roll", attitudeContent), 0, 0);
    attitudeGrid->addWidget(new QLabel("Pitch", attitudeContent), 0, 1);
    attitudeGrid->addWidget(new QLabel("Yaw", attitudeContent), 0, 2);
    attitudeGrid->addWidget(rollEdit, 1, 0);
    attitudeGrid->addWidget(pitchEdit, 1, 1);
    attitudeGrid->addWidget(yawEdit, 1, 2);
    attitudeGrid->addWidget(new QLabel("X", attitudeContent), 2, 0);
    attitudeGrid->addWidget(new QLabel("Y", attitudeContent), 2, 1);
    attitudeGrid->addWidget(new QLabel("Z", attitudeContent), 2, 2);
    attitudeGrid->addWidget(xEdit, 3, 0);
    attitudeGrid->addWidget(yEdit, 3, 1);
    attitudeGrid->addWidget(zEdit, 3, 2);
    attitudeGrid->addWidget(attitudeButton, 4, 0, 1, 3, Qt::AlignRight);
    attitudeGrid->setColumnStretch(0, 1);
    attitudeGrid->setColumnStretch(1, 1);
    attitudeGrid->setColumnStretch(2, 1);

    QFrame* attitudeSection = createConfigPanelSection("安装姿态", attitudeContent, fovTab);
    fovLayout->addWidget(attitudeSection);
    fovLayout->addStretch();
    parameterState.controls[kKeyInstallAttitude] = attitudeSection;
    parameterState.sections[kKeyInstallAttitude] = attitudeSection;
    connect(attitudeButton, &QPushButton::clicked, [this, rollEdit, pitchEdit, yawEdit, xEdit, yEdit, zEdit]() { applyAttitudeConfig(kKeyInstallAttitude, rollEdit->value(), pitchEdit->value(), yawEdit->value(), xEdit->value(), yEdit->value(), zEdit->value()); });
    paramTabWidget->addTab(fovTab, "其他配置");

    // 状态信息页
    QWidget* statusTab = new QWidget();
    statusTab->setMinimumWidth(0);
    statusTab->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    QVBoxLayout* statusLayout = new QVBoxLayout(statusTab);
    statusLayout->setSpacing(0);
    statusLayout->setContentsMargins(8, 8, 8, 8);

    for (uint16_t key : statusKeysVec) {
        QLabel* valueLabel = new QLabel("无信息");
        QString statusTitle;
        switch (key) {
            case kKeySn: statusTitle = "序列号"; break;
            case kKeyProductInfo: statusTitle = "产品信息"; break;
            case kKeyVersionApp: statusTitle = "固件版本"; break;
            case kKeyVersionLoader: statusTitle = "LOADER版本"; break;
            case kKeyVersionHardware: statusTitle = "硬件版本"; break;
            case kKeyMac: statusTitle = "MAC地址"; break;
            case kKeyCurWorkState: statusTitle = "当前工作状态"; break;
            case kKeyCoreTemp: statusTitle = "核心温度"; break;
            case kKeyPowerUpCnt: statusTitle = "上电次数"; break;
            case kKeyLocalTimeNow: statusTitle = "本地时间"; break;
            case kKeyLastSyncTime: statusTitle = "最后同步时间"; break;
            case kKeyTimeOffset: statusTitle = "时间偏移"; break;
            case kKeyTimeSyncType: statusTitle = "时间同步类型"; break;
            case kKeyLidarDiagStatus: statusTitle = "雷达诊断状态"; break;
            case kKeyFwType: statusTitle = "固件类型"; break;
            case kKeyHmsCode: statusTitle = "HMS诊断码"; break;
        }
        statusLayout->addWidget(createStatusInfoSection(statusTitle, valueLabel, statusTab));
        parameterState.labels[key] = valueLabel;
    }
    statusLayout->addStretch();

    paramTabWidget->insertTab(0, statusTab, "设备参数");
    paramTabWidget->setCurrentIndex(0);

    paramsOuterLayout->addWidget(paramTabWidget);
    paramsDockContent->setLayout(paramsOuterLayout);

    QScrollArea* paramsScroll = new QScrollArea(paramsDock);
    paramsScroll->setObjectName(QStringLiteral("ParamsDockScroll"));
    paramsScroll->setWidgetResizable(true);
    paramsScroll->setFrameShape(QFrame::NoFrame);
    paramsScroll->setStyleSheet(QStringLiteral(
        "QScrollArea#ParamsDockScroll {"
        "  border: 0;"
        "  background: palette(window);"
        "}"
    ));
    paramsScroll->setWidget(paramsDockContent);
    paramsScroll->setSizeAdjustPolicy(QAbstractScrollArea::AdjustToContents);
    paramsDock->setWidget(paramsScroll);
    paramsDock->setMinimumWidth(0);

    addDockWidget(Qt::RightDockWidgetArea, paramsDock);
    tabifyDockWidget(paramsDock, attrDock);
    measurementDock = new QDockWidget("测量", this);
    measurementDock->setObjectName("MeasurementDock");
    measurementDock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
    auto* title = new QWidget(measurementDock);
    title->setFixedHeight(0);
    measurementDock->setTitleBarWidget(title);
    measurementPanel = new QScrollArea(measurementDock);
    measurementPanel->setFrameShape(QFrame::NoFrame);
    measurementPanel->setWidgetResizable(true);
    measurementDock->setWidget(measurementPanel);
    addDockWidget(Qt::RightDockWidgetArea, measurementDock);
    tabifyDockWidget(paramsDock, measurementDock);
    measurementDock->hide();
    hiddenRightDocks = {paramsDock};
    onMeasurementUpdated();
    paramsDock->raise();
    activeRightDock = paramsDock;
    attrDock->hide();
    for (QWidget* control : parameterState.controls) {
        if (ParameterOptionButtons::isOptionControl(control)) {
            control->setProperty("parameterDefaultOption", ParameterOptionButtons::currentIndex(control));
        }
        auto inputs = control->findChildren<QWidget*>();
        inputs.prepend(control);
        for (QWidget* input : inputs) {
            if (auto* spin = qobject_cast<QSpinBox*>(input)) input->setProperty("parameterDefaultValue", spin->value());
            else if (auto* doubleSpin = qobject_cast<QDoubleSpinBox*>(input)) input->setProperty("parameterDefaultValue", doubleSpin->value());
            else if (auto* edit = qobject_cast<QLineEdit*>(input)) input->setProperty("parameterDefaultValue", edit->text());
            else if (auto* combo = qobject_cast<QComboBox*>(input)) input->setProperty("parameterDefaultValue", combo->currentIndex());
            else if (auto* check = qobject_cast<QCheckBox*>(input)) input->setProperty("parameterDefaultValue", check->isChecked());
        }
    }
    updateParameterDeviceControls();
}

void LivoxViewerWindow::resetParameterDeviceControls()
{
    parameterState.availableKeys.clear();
    parameterState.values.clear();
    parameterState.csvValues.clear();
    parameterState.updatedConfigKeys.clear();
    for (QLabel* label : parameterState.labels) label->setText(QStringLiteral("无信息"));
    for (QWidget* control : parameterState.controls) {
        if (ParameterOptionButtons::isOptionControl(control)) {
            ParameterOptionButtons::setSignalsBlocked(control, true);
            ParameterOptionButtons::setCurrentIndex(control, control->property("parameterDefaultOption").toInt());
            ParameterOptionButtons::setSignalsBlocked(control, false);
        }
        auto inputs = control->findChildren<QWidget*>();
        inputs.prepend(control);
        for (QWidget* input : inputs) {
            const QSignalBlocker blocker(input);
            const QVariant value = input->property("parameterDefaultValue");
            if (auto* spin = qobject_cast<QSpinBox*>(input)) spin->setValue(value.toInt());
            else if (auto* doubleSpin = qobject_cast<QDoubleSpinBox*>(input)) doubleSpin->setValue(value.toDouble());
            else if (auto* edit = qobject_cast<QLineEdit*>(input)) edit->setText(value.toString());
            else if (auto* combo = qobject_cast<QComboBox*>(input)) combo->setCurrentIndex(value.toInt());
            else if (auto* check = qobject_cast<QCheckBox*>(input)) check->setChecked(value.toBool());
        }
    }
}

bool LivoxViewerWindow::updateParameterControl(uint16_t key, const uint8_t* value, uint16_t length)
{
    QWidget* control = parameterState.controls.value(key);
    if (ParameterOptionButtons::isOptionControl(control)) {
        int id = value[0];
        if (key == kKeyPclDataType) id = value[0] == kLivoxLidarDoubleEchoData ? 3 : value[0] - 1;
        if (key == kKeyWorkMode) id = value[0] == kLivoxLidarNormal ? 0 : value[0] == kLivoxLidarWakeUp ? 1 : -1;
        LidarDeviceInfo device;
        tryGetCurrentDevice(device);
        if (!LidarParameterService::isOptionSupported(device.dev_type, key, id)) id = -1;
        ParameterOptionButtons::setSignalsBlocked(control, true);
        ParameterOptionButtons::setCurrentIndex(control, id);
        ParameterOptionButtons::setSignalsBlocked(control, false);
        return true;
    }
    switch (key) {
    case kKeySetImuRange: {
        if (length < sizeof(LivoxLidarImuRange)) return false;
        const QStringList names = {"imuOutputRateCombo", "imuAccelRangeCombo", "imuGyroRangeCombo"};
        for (int i = 0; i < names.size(); ++i) {
            if (value[i] >= control->findChild<QComboBox*>(names[i])->count()) return false;
        }
        for (int i = 0; i < names.size(); ++i) control->findChild<QComboBox*>(names[i])->setCurrentIndex(value[i]);
        return true;
    }
    case kKeyFovCfgEn: {
        auto* fov0 = qobject_cast<QCheckBox*>(control);
        auto* fov1 = qobject_cast<QCheckBox*>(parameterState.controls.value(0x001F));
        const QSignalBlocker block0(fov0), block1(fov1);
        fov0->setChecked(value[0] & 1);
        fov1->setChecked(value[0] & 2);
        return true;
    }
    case kKeyLidarIpCfg:
        if (length < 12) return false;
        control->findChild<QLineEdit*>("deviceIpEdit")->setText(QString("%1.%2.%3.%4").arg(value[0]).arg(value[1]).arg(value[2]).arg(value[3]));
        control->findChild<QLineEdit*>("deviceMaskEdit")->setText(QString("%1.%2.%3.%4").arg(value[4]).arg(value[5]).arg(value[6]).arg(value[7]));
        control->findChild<QLineEdit*>("deviceGatewayEdit")->setText(QString("%1.%2.%3.%4").arg(value[8]).arg(value[9]).arg(value[10]).arg(value[11]));
        return true;
    case kKeyLidarPointDataHostIpCfg:
    case kKeyLidarImuHostIpCfg:
    case kKeyStateInfoHostIpCfg: {
        if (length < 8) return false;
        uint16_t port;
        std::memcpy(&port, value + 4, sizeof(port));
        control->findChild<QLineEdit*>(QString("targetIpEdit_%1").arg(key))->setText(
            QString("%1.%2.%3.%4").arg(value[0]).arg(value[1]).arg(value[2]).arg(value[3]));
        control->findChild<QSpinBox*>(QString("targetPortSpin_%1").arg(key))->setValue(port);
        return true;
    }
    case kKeySetNTPServerIp:
        if (length != 4) return false;
        control->findChild<QLineEdit*>("ntpServerIpEdit")->setText(
            QString("%1.%2.%3.%4").arg(value[0]).arg(value[1]).arg(value[2]).arg(value[3]));
        return true;
    case kKeyFovCfg0:
    case kKeyFovCfg1: {
        if (length < sizeof(FovCfg)) return false;
        FovCfg config;
        std::memcpy(&config, value, sizeof(config));
        const auto spins = control->findChildren<QSpinBox*>();
        spins[0]->setValue(config.yaw_start);
        spins[1]->setValue(config.yaw_stop);
        spins[2]->setValue(config.pitch_start);
        spins[3]->setValue(config.pitch_stop);
        return true;
    }
    case kKeyInstallAttitude: {
        if (length < sizeof(LivoxLidarInstallAttitude)) return false;
        LivoxLidarInstallAttitude config;
        std::memcpy(&config, value, sizeof(config));
        const auto angles = control->findChildren<QDoubleSpinBox*>();
        const auto offsets = control->findChildren<QSpinBox*>();
        angles[0]->setValue(config.roll_deg);
        angles[1]->setValue(config.pitch_deg);
        angles[2]->setValue(config.yaw_deg);
        offsets[0]->setValue(config.x);
        offsets[1]->setValue(config.y);
        offsets[2]->setValue(config.z);
        return true;
    }
    default:
        return false;
    }
}

void LivoxViewerWindow::updateParameterDeviceControls()
{
    LidarDeviceInfo device;
    const bool connected = tryGetCurrentDevice(device) && device.is_connected;
    const bool reading = connected && parameterState.availableKeys.isEmpty();
    const uint8_t displayType = connected && !reading ? device.dev_type : kLivoxLidarTypeMid360s;
    QSet<uint16_t> keys = parameterState.availableKeys;
    if (!connected || reading) {
        keys = parameterState.statusKeys;
        keys.unite({kKeyPclDataType, kKeyPatternMode, kKeyDetectMode, kKeyWorkMode, kKeyImuDataEn,
                    kKeyLidarIpCfg, kKeyStateInfoHostIpCfg, kKeyLidarPointDataHostIpCfg, kKeyLidarImuHostIpCfg,
                    kKeyFovCfg0, kKeyFovCfg1, kKeyFovCfgEn, kKeyInstallAttitude,
                    kKeySetEscMode, kKeySetTimeFilterMode, kKeySetImuRange});
    }
    for (auto it = parameterState.controls.cbegin(); it != parameterState.controls.cend(); ++it) {
        const uint16_t key = it.key();
        QWidget* control = it.value();
        const auto& readKeys = parameterState.availableKeys;
        bool available = readKeys.contains(key);
        if (key == kKeyFovCfgEn) available = available && readKeys.contains(kKeyFovCfg0);
        if (key == 0x001F) available = readKeys.contains(kKeyFovCfgEn) && readKeys.contains(kKeyFovCfg1);
        control->setEnabled(connected && device.parameter_query_ready && available);
        if (ParameterOptionButtons::isOptionControl(control)) {
            QButtonGroup* group = ParameterOptionButtons::buttonGroup(control);
            for (QAbstractButton* button : group->buttons()) {
                button->setVisible(LidarParameterService::isOptionSupported(displayType, key, group->id(button)));
            }
            ParameterOptionButtons::relayoutVisibleButtons(control);
        }
    }
    for (auto it = parameterState.sections.cbegin(); it != parameterState.sections.cend(); ++it) {
        it.value()->setVisible(keys.contains(it.key()));
    }
    if (parameterState.targetIpSection) {
        parameterState.targetIpSection->setVisible(keys.contains(kKeyLidarPointDataHostIpCfg) ||
            keys.contains(kKeyLidarImuHostIpCfg) || keys.contains(kKeyStateInfoHostIpCfg));
        parameterState.targetIpSection->setEnabled(connected && !reading);
    }
    for (auto it = parameterState.labels.cbegin(); it != parameterState.labels.cend(); ++it) {
        it.value()->parentWidget()->setVisible(keys.contains(it.key()));
        if (!connected || reading) {
            it.value()->setTextFormat(Qt::PlainText);
            it.value()->setText(reading ? QStringLiteral("正在读取设备参数...") : QStringLiteral("无信息"));
        }
    }
    if (paramTabWidget) {
        const QSignalBlocker blocker(paramTabWidget);
        for (int tab = 1; tab < paramTabWidget->count(); ++tab) {
            QWidget* page = paramTabWidget->widget(tab);
            bool hasParameters = false;
            for (QWidget* section : parameterState.sections) {
                if (page->isAncestorOf(section) && !section->isHidden()) hasParameters = true;
            }
            paramTabWidget->setTabVisible(tab, hasParameters);
        }
        if (!paramTabWidget->isTabVisible(paramTabWidget->currentIndex())) paramTabWidget->setCurrentIndex(0);
    }
}

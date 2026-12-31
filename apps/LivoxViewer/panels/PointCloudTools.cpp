#include "LivoxViewerWindow.h"
#include "ThemeIconUtils.h"

#include <cmath>

namespace {

using MeasureTool = PointCloudView::MeasureTool;
using Shape = PointCloudView::SelectionShape;

struct ToolButton {
    const char* icon;
    const char* name;
    const char* hint;
};

const ToolButton selectionTools[] = {
    {"select_rect", "矩形框选", "按住 Ctrl + 左键拖动，松开完成框选"},
    {"select_polygon", "多段线框选", "Ctrl + 左键开始，单击添加顶点，双击、右键或回车闭合，Esc 取消"},
    {"select_lasso", "套索框选", "按住 Ctrl + 左键描绘轮廓，松开自动闭合"}
};
const ToolButton measureTools[] = {
    {"measure_distance", "两点测距", "左键依次单击 A、B 两点"},
    {"measure_angle", "角度测量", "左键依次单击 A、B、C 三个不同的点，查看三个空间夹角"},
    {"measure_point", "单点选择", "左键单击一个点查看属性"}
};

QString meters(double value)
{
    return QString::number(value, 'f', 3) + " m";
}

} // namespace

void LivoxViewerWindow::createPointCloudToolBars()
{
    auto createBar = [this](const ToolButton (&tools)[3]) {
        auto* bar = new QFrame(visualizationWorkspace);
        bar->setObjectName("PointCloudToolBar");
        bar->setStyleSheet(
            "QFrame#PointCloudToolBar {background: palette(window); border: 1px solid palette(mid); border-radius: 6px;}"
            "QToolButton {background: transparent; border: 1px solid transparent; border-radius: 4px;}"
            "QToolButton:hover {background: palette(midlight);}"
            "QToolButton:checked {background: rgba(47,140,255,55); border-color: #2f8cff;}");
        auto* row = new QHBoxLayout(bar);
        row->setContentsMargins(6, 4, 6, 4);
        row->setSpacing(5);
        for (int i = 0; i < 3; ++i) {
            auto* button = new QToolButton(bar);
            button->setCheckable(true);
            button->setAutoExclusive(true);
            button->setFocusPolicy(Qt::NoFocus);
            button->setFixedSize(36, 30);
            button->setIconSize(QSize(21, 21));
            button->setAccessibleName(tools[i].name);
            button->setToolTip(QString("%1\n%2").arg(tools[i].name, tools[i].hint));
            ThemeIconUtils::setThemedSvgIcon(button, QString(":/icons/%1.svg").arg(tools[i].icon));
            row->addWidget(button);
            connect(button, &QToolButton::clicked, this, [this, i] { activatePointCloudSubtool(i); });
        }
        bar->adjustSize();
        bar->hide();
        return bar;
    };
    selectionBar = createBar(selectionTools);
    measurementBar = createBar(measureTools);
}

void LivoxViewerWindow::updatePointCloudToolBarGeometry()
{
    auto* bar = pointCloudToolMode == PointCloudToolMode::Selection ? selectionBar :
                pointCloudToolMode == PointCloudToolMode::Measurement ? measurementBar : nullptr;
    if (!bar || !pointCloudView) return;
    // Full screen reparents the view into a separate window.
    QWidget* host = visualizationWorkspace;
    if (!visualizationWorkspace->isAncestorOf(pointCloudView)) host = pointCloudView;
    if (bar->parentWidget() != host) {
        bar->setParent(host);
        bar->show();
    }
    const QPoint origin = pointCloudView->mapTo(host, QPoint(0, 0));
    const int margin = 10;
    int top = origin.y() + margin;
    for (QWidget* other : {playbackState.bar, slamControlBar}) {
        if (other && other->isVisible() && other->parentWidget() == host)
            top = std::max(top, other->geometry().bottom() + 1 + margin);
    }
    bar->move(origin.x() + pointCloudView->width() - bar->width() - margin, top);
    bar->raise();
}

QList<QDockWidget*> LivoxViewerWindow::visibleRightDocks() const
{
    QList<QDockWidget*> result;
    for (auto* dock : {paramsDock, attrDock, measurementDock}) {
        if (dock->isVisible()) result.append(dock);
    }
    return result;
}

void LivoxViewerWindow::showRightDocks(const QList<QDockWidget*>& docks, QDockWidget* active)
{
    for (auto* dock : {paramsDock, attrDock, measurementDock}) dock->setVisible(docks.contains(dock));
    if (!docks.isEmpty()) {
        activeRightDock = docks.contains(active) ? active : docks.first();
        activeRightDock->raise();
    }
}

void LivoxViewerWindow::setPointCloudTool(PointCloudToolMode mode)
{
    if (pointCloudToolMode == mode) return;
    if (pointCloudToolMode != PointCloudToolMode::None) {
        const bool measuring = pointCloudToolMode == PointCloudToolMode::Measurement;
        pointCloudToolMode = PointCloudToolMode::None;
        selectionBar->hide();
        measurementBar->hide();
        if (measuring) {
            forEachPointCloudView([](PointCloudView* view) { view->setMeasurementModeEnabled(false); });
            onPointCloudVisualizationToggled(pointCloudVisualizationBeforeMeasurement);
            onMeasurementUpdated();
        } else {
            ++selectionTableGeneration;
            forEachPointCloudView([](PointCloudView* view) { view->setSelectionModeEnabled(false); });
            clearSelectionTableAndSummary();
        }
        const bool hide = rightPanelWasHidden || visibleRightDocks().isEmpty();
        hiddenRightDocks = docksBeforeTool;
        showRightDocks(hide ? QList<QDockWidget*>() : docksBeforeTool, activeDockBeforeTool);
        if (hide) activeRightDock = activeDockBeforeTool;
        updateStatus();
    }
    if (mode != PointCloudToolMode::None && pointCloudView) {
        docksBeforeTool = visibleRightDocks();
        rightPanelWasHidden = docksBeforeTool.isEmpty();
        if (rightPanelWasHidden) docksBeforeTool = hiddenRightDocks;
        activeDockBeforeTool = activeRightDock;
        pointCloudToolMode = mode;
        const bool measuring = mode == PointCloudToolMode::Measurement;
        if (measuring) {
            pointCloudVisualizationBeforeMeasurement = pointCloudVisualizationEnabled;
            onPointCloudVisualizationToggled(false);
            pointCloudView->setMeasurementModeEnabled(true);
        } else {
            forEachPointCloudView([](PointCloudView* view) { view->setSelectionModeEnabled(true); });
            updateSelectionTableAndLog();
        }
        auto* dock = measuring ? measurementDock : attrDock;
        dock->show();
        dock->raise();
        activeRightDock = dock;
        auto* bar = measuring ? measurementBar : selectionBar;
        bar->show();
        updatePointCloudToolBarGeometry();
        activatePointCloudSubtool(0);
    }
    syncPointCloudToolActions();
}

void LivoxViewerWindow::activatePointCloudSubtool(int index)
{
    currentSubtool = index;
    const bool measuring = pointCloudToolMode == PointCloudToolMode::Measurement;
    auto* bar = measuring ? measurementBar : selectionBar;
    static_cast<QToolButton*>(bar->layout()->itemAt(index)->widget())->setChecked(true);
    if (measuring) {
        pointCloudView->setMeasureTool(static_cast<MeasureTool>(index));
        onMeasurementUpdated();
    } else {
        forEachPointCloudView([index](PointCloudView* view) { view->setSelectionShape(static_cast<Shape>(index)); });
        const auto& tool = selectionTools[index];
        statusLabelBar->setText(QString("%1　%2").arg(tool.name, tool.hint));
    }
    pointCloudView->setFocus();
}

void LivoxViewerWindow::onMeasurementUpdated()
{
    auto* content = new QWidget;
    auto* root = new QVBoxLayout(content);
    root->setContentsMargins(12, 14, 12, 12);
    root->setSpacing(10);
    root->setAlignment(Qt::AlignTop);
    if (pointCloudToolMode != PointCloudToolMode::Measurement) {
        root->addWidget(new QLabel("请在工具栏中开启点云测量。"));
        measurementPanel->setWidget(content);
        return;
    }
    const auto& m = pointCloudView->measurement();
    const auto& tool = measureTools[int(m.tool)];
    auto* heading = new QLabel(QString("%1　%2 / %3").arg(tool.name).arg(m.points.size()).arg(m.required()));
    heading->setStyleSheet("font-size: 15px; font-weight: bold;");
    root->addWidget(heading);
    const QString hint = m.complete() ? QStringLiteral("左键单击开始下一次测量，Esc 清除结果") : QString(tool.hint);
    auto* help = new QLabel(hint);
    help->setWordWrap(true);
    root->addWidget(help);

    auto card = [root]() {
        auto* frame = new QFrame;
        frame->setObjectName("MeasureCard");
        frame->setStyleSheet("QFrame#MeasureCard {background: palette(alternate-base);"
                             "border: 1px solid palette(mid); border-radius: 6px;}");
        root->addWidget(frame);
        auto* grid = new QGridLayout(frame);
        grid->setContentsMargins(12, 10, 12, 10);
        grid->setVerticalSpacing(8);
        return grid;
    };
    auto row = [](QGridLayout* grid, const QString& key, const QString& value) {
        auto* field = new QLabel(value);
        field->setTextInteractionFlags(Qt::TextSelectableByMouse);
        const int y = grid->count() / 2;
        grid->addWidget(new QLabel(key), y, 0);
        grid->addWidget(field, y, 1, Qt::AlignRight);
        return field;
    };
    const QString metric = m.tool == MeasureTool::Distance ? "直线距离 AB" :
                           m.tool == MeasureTool::Angle ? "空间夹角" : "距原点";
    auto* result = card();
    const QString valueStyle = "font-size: 20px; font-weight: bold; color: #2f8cff;";
    if (m.tool == MeasureTool::Angle) {
        row(result, "A 点　∠BAC", m.angleText(0))->setStyleSheet(valueStyle);
        row(result, "B 点　∠ABC", m.angleText(1))->setStyleSheet(valueStyle);
        row(result, "C 点　∠ACB", m.angleText(2))->setStyleSheet(valueStyle);
    } else {
        row(result, metric, m.resultText())->setStyleSheet(valueStyle);
    }
    const bool ab = m.points.size() >= 2;
    if (m.tool == MeasureTool::Distance) {
        const auto d = ab ? m.position(1) - m.position(0) : QVector3D();
        root->addWidget(new QLabel("坐标差值（B − A）"));
        auto* axes = card();
        row(axes, "ΔX", ab ? meters(d.x()) : "—");
        row(axes, "ΔY", ab ? meters(d.y()) : "—");
        row(axes, "ΔZ", ab ? meters(d.z()) : "—");
        root->addWidget(new QLabel("平面投影距离"));
        auto* planes = card();
        row(planes, "ΔXY", ab ? meters(std::hypot(d.x(), d.y())) : "—");
        row(planes, "ΔXZ", ab ? meters(std::hypot(d.x(), d.z())) : "—");
        row(planes, "ΔYZ", ab ? meters(std::hypot(d.y(), d.z())) : "—");
    } else if (m.tool == MeasureTool::Angle) {
        root->addWidget(new QLabel("边长"));
        auto* lengths = card();
        row(lengths, "AB", ab ? meters((m.position(1) - m.position(0)).length()) : "—");
        row(lengths, "BC", m.complete() ? meters((m.position(2) - m.position(1)).length()) : "—");
        row(lengths, "AC", m.complete() ? meters((m.position(2) - m.position(0)).length()) : "—");
    }
    if (!m.points.isEmpty()) {
        root->addWidget(new QLabel("坐标（m）"));
        auto* coords = card();
        const QStringList names = {"", "X", "Y", "Z"};
        for (int j = 1; j <= 3; ++j) coords->addWidget(new QLabel(names[j]), 0, j, Qt::AlignRight);
        for (int i = 0; i < m.points.size(); ++i) {
            const QString name = m.tool == MeasureTool::Point ? QStringLiteral("P") : QString(QChar('A' + i));
            coords->addWidget(new QLabel(name), i + 1, 0);
            for (int j = 0; j < 3; ++j) {
                auto* value = new QLabel(QString::number(m.position(i)[j], 'f', 3));
                value->setTextInteractionFlags(Qt::TextSelectableByMouse);
                coords->addWidget(value, i + 1, j + 1, Qt::AlignRight);
            }
        }
    }
    if (m.tool == MeasureTool::Point && m.complete()) {
        const auto& p = m.points.first();
        root->addWidget(new QLabel("单点属性"));
        auto* attrs = card();
        row(attrs, "反射率", QString::number(p.reflectivity));
        row(attrs, "Tag", QString::number(p.tag));
        row(attrs, "线号", QString::number(p.line));
        if (p.spherical) {
            row(attrs, "Theta", QString::number(p.theta, 'f', 2) + "°");
            row(attrs, "Phi", QString::number(p.phi, 'f', 2) + "°");
            row(attrs, "Depth", meters(p.depth));
        }
    }
    measurementPanel->setWidget(content);
    const QString message = m.complete() ? metric + "　" + m.resultText()
        : QString("%1　左键单击选择 %2 点，拖动旋转视图").arg(tool.name, QString(QChar('A' + int(m.points.size()))));
    statusLabelBar->setText(message);
    if (m.complete() && sender() == pointCloudView) logMessage(message);
}

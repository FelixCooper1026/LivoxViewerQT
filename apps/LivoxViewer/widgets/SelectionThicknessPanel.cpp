#include "SelectionThicknessPanel.h"

#include <QCheckBox>
#include <QComboBox>
#include <QFutureWatcher>
#include <QGridLayout>
#include <QImage>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QPushButton>
#include <QTabBar>
#include <QToolTip>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <QtConcurrent/QtConcurrentRun>
#include <algorithm>
#include <cmath>

using PointCloudThickness::Result;

namespace {

QString fixed(double value)
{
    return QString::number(value, 'f', 2);
}

const QColor blue("#2f8cff");
const QColor orange("#ed8741");

} // namespace

class ThicknessChart final : public QWidget
{
public:
    enum View { Side, Density, Histogram, Cumulative, Heatmap };
    Result dataSet;
    int view = Side;
    bool alongU = false, enlarge = false;

    void resetZoom()
    {
        endPan();
        zoom_ = 1;
        focusX_ = focusY_ = 0.5;
        update();
    }

    ThicknessChart() { setMouseTracking(true); }

private:
    QRect plot_;
    double sideLeftM_ = 0, sideRightM_ = 0, sideHeightMm_ = 0;
    double zoom_ = 1;
    double focusX_ = 0.5, focusY_ = 0.5;
    bool panning_ = false;
    QPoint lastPos_;

    void endPan()
    {
        panning_ = false;
        unsetCursor();
    }

    void mousePressEvent(QMouseEvent* event) override
    {
        if (view == Side && dataSet.fitCount && event->button() == Qt::LeftButton && plot_.contains(event->pos())) {
            panning_ = true;
            lastPos_ = event->pos();
            setCursor(Qt::ClosedHandCursor);
            QToolTip::hideText();
            return;
        }
        QWidget::mousePressEvent(event);
    }

    void mouseReleaseEvent(QMouseEvent* event) override
    {
        if (panning_ && event->button() == Qt::LeftButton) {
            endPan();
            return;
        }
        QWidget::mouseReleaseEvent(event);
    }

    void moveFocus(double dx, double dy)
    {
        focusX_ = std::clamp(focusX_ + dx, 0.0, 1.0);
        focusY_ = std::clamp(focusY_ + dy, 0.0, 1.0);
        update();
    }

    void wheelEvent(QWheelEvent* event) override
    {
        if (view != Side || !dataSet.fitCount || !plot_.contains(event->position().toPoint())) {
            event->ignore();
            return;
        }
        const auto pos = event->position() - plot_.topLeft();
        const double next = std::clamp(zoom_ * std::pow(1.25, event->angleDelta().y() / 120.0), 1.0, 256.0);
        const double delta = 1 / zoom_ - 1 / next;
        zoom_ = next;
        QToolTip::hideText();
        moveFocus((pos.x() / plot_.width() - 0.5) * delta, (pos.y() / plot_.height() - 0.5) * delta);
    }

    void mouseDoubleClickEvent(QMouseEvent* event) override
    {
        if (view == Side && event->button() == Qt::LeftButton) resetZoom();
    }

    double sideY(double mm) const
    {
        return plot_.top() + (0.5 + (0.5 - focusY_) * zoom_ - mm / sideHeightMm_) * plot_.height();
    }

    void drawBackground(QPainter& p) const
    {
        p.fillRect(plot_, palette().color(QPalette::AlternateBase));
        p.setPen(palette().color(QPalette::Mid));
        for (int i = 0; i <= 4; ++i) {
            const int y = plot_.top() + i * (plot_.height() - 1) / 4;
            p.drawLine(plot_.left(), y, plot_.right(), y);
        }
    }

    void drawSide(QPainter& p, int line)
    {
        const auto& r = dataSet;
        const double minM = alongU ? -r.maxV : r.minU;
        const double maxM = alongU ? -r.minV : r.maxU;
        const double spanMm = (maxM - minM) * 1000 * 1.04;
        const double centerM = (maxM + minM) * 0.5;
        const double extentMm = 2 * r.sideLimitMm;
        const int gutter = fontMetrics().horizontalAdvance("−" + fixed(std::max(spanMm, extentMm))) + 6;
        plot_ = rect().adjusted(gutter, line + 9, -2, -line - 8);
        const double ratio = double(plot_.width()) / plot_.height();
        const double widthM = std::max(spanMm, extentMm * ratio) / 1000;
        const double trueHeightMm = widthM * 1000 / ratio;
        sideHeightMm_ = (enlarge ? extentMm : trueHeightMm) / zoom_;
        sideLeftM_ = centerM + (focusX_ - 0.5 - 0.5 / zoom_) * widthM;
        sideRightM_ = sideLeftM_ + widthM / zoom_;
        const double centerMm = (0.5 - focusY_) * sideHeightMm_ * zoom_;
        const auto text = palette().color(QPalette::WindowText);
        const QColor green("#119e7f");
        p.setPen(text);
        const QString title = enlarge ? QString("法向 (mm) ×%1").arg(trueHeightMm / extentMm, 0, 'g', 3)
                                      : QStringLiteral("法向 (mm) · 等比例");
        p.drawText(QRect(0, 0, width(), line), Qt::AlignLeft, title);
        const auto legend = [&](int x, QColor color, const QString& name) {
            p.setPen(QPen(color, 2));
            p.drawLine(x, line / 2, x + 13, line / 2);
            p.setPen(text);
            p.drawText(QRect(x + 18, 0, 42, line), Qt::AlignLeft, name);
        };
        legend(width() - 117, green, "P95");
        legend(width() - 56, orange, "P99");
        for (int i = -1; i <= 1; ++i) {
            const int y = plot_.center().y() - i * (plot_.height() - 1) / 2;
            p.drawText(QRect(0, y - line / 2, gutter - 6, line), Qt::AlignRight,
                       fixed(centerMm + i * sideHeightMm_ * 0.5));
        }
        const QRect bottom(plot_.left(), height() - line, plot_.width(), line);
        const int decimals = sideRightM_ - sideLeftM_ < 0.02 ? 4 : 2;
        p.drawText(bottom, Qt::AlignLeft, QString::number(sideLeftM_, 'f', decimals));
        p.drawText(bottom, Qt::AlignRight, QString::number(sideRightM_, 'f', decimals));
        p.drawText(bottom, Qt::AlignCenter, alongU ? "−次轴 (m)" : "主轴 (m)");

        // Looking along V gives (U, normal). A quarter turn gives (-V, normal).
        // At 1:1 a metre spans the same number of pixels in both directions.
        drawBackground(p);
        const qreal dpr = devicePixelRatioF();
        const int pointSize = qRound(2 * dpr);
        QImage layer(plot_.size() * dpr, QImage::Format_ARGB32_Premultiplied);
        layer.fill(Qt::transparent);
        const double sx = layer.width() / (sideRightM_ - sideLeftM_);
        const double sy = layer.height() / sideHeightMm_;
        const double originY = layer.height() * 0.5 + centerMm * sy;
        auto* pixels = reinterpret_cast<QRgb*>(layer.bits());
        const QRgb single = qPremultiply(qRgba(blue.red(), blue.green(), blue.blue(), 165));
        const QRgb overlap = blue.rgb();
        for (const auto& point : r.projected) {
            const double x = ((alongU ? -point.vM : point.uM) - sideLeftM_) * sx;
            const double y = originY - point.distanceMm * sy;
            const int left = qRound(x - pointSize * 0.5);
            const int top = qRound(y - pointSize * 0.5);
            const int right = std::min(left + pointSize, layer.width());
            const int rowEnd = std::min(top + pointSize, layer.height());
            for (int row = std::max(0, top); row < rowEnd; ++row) {
                auto* scanline = pixels + row * layer.width();
                for (int col = std::max(0, left); col < right; ++col)
                    scanline[col] = scanline[col] ? overlap : single;
            }
        }
        p.drawImage(plot_, layer);
        p.save();
        p.setClipRect(plot_);
        auto boundary = [&](double mm, QColor color, Qt::PenStyle style) {
            p.setPen(QPen(color, 1.3, style));
            const double y = sideY(mm);
            p.drawLine(QPointF(plot_.left(), y), QPointF(plot_.right(), y));
        };
        boundary(0, text, Qt::DotLine);
        for (double d : {r.lower99Mm, r.upper99Mm}) boundary(d, orange, Qt::DashLine);
        for (double d : {r.lower95Mm, r.upper95Mm}) boundary(d, green, Qt::DashLine);
        p.restore();
    }

    void drawHistogram(QPainter& p, const QRect& top)
    {
        const auto& r = dataSet;
        const int peak = *std::max_element(r.bins.begin(), r.bins.end());
        const bool fit = r.canFitNormal();
        const double step = double(plot_.width()) / r.bins.size();
        const double binMm = 2 * r.histogramLimitMm / r.bins.size();
        // Scale the normal density to the expected number of points per bin.
        const double amplitude = fit ? r.validCount * binMm / (r.sigmaMm * std::sqrt(2 * std::acos(-1.0))) : 0;
        const double scale = (plot_.height() - 2) / std::max(double(peak), amplitude);
        for (int i = 0; i < int(r.bins.size()); ++i) {
            const double h = r.bins[i] * scale;
            p.fillRect(QRectF(plot_.left() + i * step, plot_.bottom() + 1 - h, step - 1, h), blue);
        }
        if (!fit) {
            p.drawText(top, Qt::AlignRight, "σ ≈ 0，无法拟合");
            return;
        }
        p.setPen(QPen(orange, 2));
        const int xLegend = top.right() - fontMetrics().horizontalAdvance("正态拟合") - 6;
        p.drawLine(xLegend - 15, top.center().y(), xLegend, top.center().y());
        const auto text = palette().color(QPalette::WindowText);
        p.setPen(text);
        p.drawText(top, Qt::AlignRight, "正态拟合");
        const double center = plot_.left() + plot_.width() * 0.5;
        const double sigma = plot_.width() * 0.5 * r.sigmaMm / r.histogramLimitMm;
        for (int i = -3; i <= 3; ++i) {
            const int x = qRound(center + i * sigma);
            const QString label = i == 0 ? QStringLiteral("μ")
                : QString("%1%2σ").arg(i > 0 ? "+" : "−").arg(std::abs(i));
            p.setPen(text);
            p.drawText(QRect(x - 18, top.height() + 3, 36, top.height()), Qt::AlignCenter, label);
            QColor guide = text;
            guide.setAlpha(140);
            p.setPen(QPen(guide, 1, i ? Qt::DashLine : Qt::DotLine));
            p.drawLine(x, plot_.top(), x, plot_.bottom());
        }
        QPolygonF curve;
        for (int x = plot_.left(); x <= plot_.right(); ++x) {
            const double z = (x - center) / sigma;
            curve.append(QPointF(x, plot_.bottom() - scale * amplitude * std::exp(-0.5 * z * z)));
        }
        p.setRenderHint(QPainter::Antialiasing);
        p.setPen(QPen(orange, 2));
        p.drawPolyline(curve);
    }

    void drawCumulative(QPainter& p, int line)
    {
        const auto& r = dataSet;
        QPolygonF curve;
        for (int i = 0; i < int(r.cumulative.size()); ++i) {
            const double x = plot_.left() + double(i) * (plot_.width() - 1) / (r.cumulative.size() - 1);
            const double y = plot_.bottom() - double(r.cumulative[i]) * (plot_.height() - 1) / r.validCount;
            curve.append(QPointF(x, y));
        }
        p.setRenderHint(QPainter::Antialiasing);
        p.setPen(QPen(blue, 2));
        p.drawPolyline(curve);
        curve << plot_.bottomRight() << plot_.bottomLeft();
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(47, 140, 255, 36));
        p.drawPolygon(curve);

        const QColor colors[] = {QColor("#119e7f"), QColor("#9963df"), orange};
        const int column = width() / int(Result::coverage.size());
        for (size_t i = 0; i < Result::coverage.size(); ++i) {
            const double x = plot_.left() + (plot_.width() - 1) * r.coverageMm[i] / r.cdfLimitMm;
            const double y = plot_.bottom() - (plot_.height() - 1) * Result::coverage[i] / 100.0;
            const QColor color = colors[i];
            p.setPen(QPen(color, 1.2, Qt::DashLine));
            p.drawLine(QPointF(plot_.left(), y), QPointF(x, y));
            p.drawLine(QPointF(x, y), QPointF(x, plot_.bottom()));
            p.setBrush(color);
            p.setPen(Qt::NoPen);
            p.drawEllipse(QPointF(x, y), 3, 3);
            const QRect label(int(i) * column, 0, column, line);
            p.setPen(QPen(color, 2));
            p.drawLine(label.center().x() - 32, line / 2, label.center().x() - 20, line / 2);
            p.setPen(palette().color(QPalette::WindowText));
            p.drawText(label, Qt::AlignCenter, QString::number(Result::coverage[i]) + "%");
            p.drawText(label.translated(0, line), Qt::AlignCenter, fixed(r.coverageMm[i]) + " mm");
        }
    }

    void mouseMoveEvent(QMouseEvent* event) override
    {
        if (panning_) {
            const QPoint delta = event->pos() - lastPos_;
            lastPos_ = event->pos();
            moveFocus(-delta.x() / (zoom_ * plot_.width()), -delta.y() / (zoom_ * plot_.height()));
            return;
        }
        if (!dataSet.fitCount || !plot_.contains(event->pos())) {
            QToolTip::hideText();
            return;
        }
        const auto& r = dataSet;
        const double x = double(event->pos().x() - plot_.left()) / plot_.width();
        const double y = double(event->pos().y() - plot_.top()) / plot_.height();
        QString text;
        if (view == Side) {
            const double mm = (sideY(0) - event->pos().y()) * sideHeightMm_ / plot_.height();
            text = QString("%1 %2 m  ·  法向 %3 mm\nP95  %4 ～ %5 mm\nP99  %6 ～ %7 mm")
                   .arg(alongU ? "−次轴" : "主轴", QString::number(sideLeftM_ + x * (sideRightM_ - sideLeftM_), 'f', 4),
                        fixed(mm), fixed(r.lower95Mm), fixed(r.upper95Mm), fixed(r.lower99Mm), fixed(r.upper99Mm));
        } else if (view == Cumulative) {
            const int i = qRound(double(event->pos().x() - plot_.left()) * (r.cumulative.size() - 1) / (plot_.width() - 1));
            text = QString("距平面 ≤ %1 mm  ·  %2%（%3 点）")
                   .arg(fixed(i * r.cdfLimitMm / (r.cumulative.size() - 1)),
                        fixed(100.0 * r.cumulative[i] / r.validCount)).arg(r.cumulative[i]);
        } else if (view == Heatmap) {
            const auto& cell = r.map.at(int(y * Result::mapRows) * Result::mapCols + int(x * Result::mapCols));
            text = cell.count ? QString("平均偏差 %1 mm  ·  %2 点").arg(fixed(cell.meanMm)).arg(cell.count)
                              : QStringLiteral("无采样点");
        } else if (view == Histogram) {
            const int i = int(x * r.bins.size());
            const double bin = 2 * r.histogramLimitMm / r.bins.size();
            const double start = r.meanMm - r.histogramLimitMm + i * bin;
            const QString range = i == 0 ? "< " + fixed(start + bin)
                : i == int(r.bins.size()) - 1 ? "≥ " + fixed(start)
                : fixed(start) + " ～ " + fixed(start + bin);
            text = QString("%1 mm  ·  %2 点  ·  %3%").arg(range).arg(r.bins[i])
                   .arg(fixed(100.0 * r.bins[i] / r.validCount));
        } else {
            text = QString("平面内 %1 m  ·  法向 %2 mm")
                   .arg(fixed(r.minU + x * (r.maxU - r.minU)), fixed((1 - 2 * y) * r.sideLimitMm));
        }
        QToolTip::showText(mapToGlobal(event->pos()), text, this);
    }

    void paintEvent(QPaintEvent*) override
    {
        QPainter p(this);
        const auto& r = dataSet;
        const int line = fontMetrics().height();
        const QColor text = palette().color(QPalette::WindowText);
        if (!r.fitCount) {
            p.setPen(palette().color(QPalette::Disabled, QPalette::WindowText));
            p.drawText(rect(), Qt::AlignCenter, "计算后显示图表");
            return;
        }

        if (view == Side) {
            drawSide(p, line);
            return;
        }

        QString title, low, high, mid;
        QStringList ticks;
        if (view == Histogram) {
            title = "法向距离 (mm)";
            low = fixed(r.meanMm - r.histogramLimitMm);
            high = fixed(r.meanMm + r.histogramLimitMm);
            mid = fixed(r.meanMm);
        } else if (view == Cumulative) {
            ticks = QStringList{"100%", "50%", "0%"};
            low = "0";
            high = fixed(r.cdfLimitMm);
            mid = "绝对距离 (mm)";
        } else {
            low = fixed(r.minU);
            high = fixed(r.maxU);
            mid = "主轴 (m)";
            if (view == Density) {
                title = "法向偏差 (mm)";
                ticks = QStringList{"+" + fixed(r.sideLimitMm), "0", "−" + fixed(r.sideLimitMm)};
            } else {
                title = "平均偏差 (mm)";
                mid = "主轴 / 次轴 (m)";
                ticks = QStringList{fixed(r.maxV), fixed((r.minV + r.maxV) * 0.5), fixed(r.minV)};
            }
        }
        int left = 1;
        for (const auto& tick : ticks) left = std::max(left, fontMetrics().horizontalAdvance(tick) + 7);
        const int rows = view == Histogram || view == Cumulative ? 2 : 1;
        plot_ = rect().adjusted(left, rows * line + 8, -2, -line - 9);
        const QRect top(0, 0, width(), line);
        const QRect bottom(left, height() - line, plot_.width(), line);
        p.setPen(text);
        p.drawText(top, Qt::AlignLeft, title);
        p.drawText(bottom, Qt::AlignLeft, low);
        p.drawText(bottom, Qt::AlignCenter, mid);
        p.drawText(bottom, Qt::AlignRight, high);
        for (int i = 0; i < ticks.size(); ++i) {
            const int y = plot_.top() + i * plot_.height() / 2;
            p.drawText(QRect(0, y - line / 2, left - 6, line), Qt::AlignRight, ticks[i]);
        }
        drawBackground(p);
        p.setPen(text);
        if (view == Density) {
            const int peak = *std::max_element(r.side.begin(), r.side.end());
            QImage layer(Result::sideCols, Result::sideRows, QImage::Format_ARGB32);
            layer.fill(Qt::transparent);
            const double scale = 185.0 / std::log1p(peak);
            for (int i = 0; i < r.side.size(); ++i) {
                const int n = r.side.at(i);
                if (n) layer.setPixel(i % Result::sideCols, i / Result::sideCols,
                                      qRgba(47, 140, 255, 70 + qRound(scale * std::log1p(n))));
            }
            p.drawText(top, Qt::AlignRight, "颜色越深，点越密集");
            p.drawImage(plot_, layer);
            p.setPen(QPen(text, 1, Qt::DashLine));
            p.drawLine(plot_.left(), plot_.center().y(), plot_.right(), plot_.center().y());
        } else if (view == Histogram) {
            drawHistogram(p, top);
        } else if (view == Cumulative) {
            drawCumulative(p, line);
        } else {
            const QString limit = fixed(r.mapLimitMm);
            const int label = fontMetrics().horizontalAdvance("−" + limit);
            const int right = width() - label - 6;
            const int start = right - 65;
            QLinearGradient ramp(start, 0, right, 0);
            ramp.setColorAt(0, blue);
            ramp.setColorAt(0.5, QColor("#f1f3f6"));
            ramp.setColorAt(1, orange);
            p.fillRect(QRect(start, line / 2 - 4, 65, 8), ramp);
            p.drawText(QRect(0, 0, start - 5, line), Qt::AlignRight, "−" + limit);
            p.drawText(top, Qt::AlignRight, "+" + limit);
            QImage layer(Result::mapCols, Result::mapRows, QImage::Format_ARGB32);
            layer.fill(Qt::transparent);
            for (int i = 0; i < r.map.size(); ++i) {
                const auto& cell = r.map.at(i);
                if (!cell.count) continue;
                const double t = std::abs(cell.meanMm) / r.mapLimitMm;
                const QColor edge = cell.meanMm < 0 ? blue : orange;
                layer.setPixel(i % Result::mapCols, i / Result::mapCols,
                               qRgb(qRound(241 + (edge.red() - 241) * t),
                                    qRound(243 + (edge.green() - 243) * t),
                                    qRound(246 + (edge.blue() - 246) * t)));
            }
            p.drawImage(plot_, layer);
        }
    }
};

SelectionThicknessPanel::SelectionThicknessPanel(QWidget* parent) : QScrollArea(parent)
{
    setFrameShape(QFrame::NoFrame);
    setWidgetResizable(true);
    auto* content = new QWidget;
    auto* layout = new QVBoxLayout(content);
    layout->setContentsMargins(0, 8, 0, 4);
    layout->setSpacing(7);
    auto* header = new QHBoxLayout;
    elapsed_ = new QLabel;
    header->addWidget(elapsed_);
    header->addStretch();
    calculate_ = new QPushButton("计算");
    calculate_->setMinimumSize(82, 28);
    header->addWidget(calculate_);
    layout->addLayout(header);

    auto* card = new QFrame;
    card->setObjectName("ThicknessCard");
    card->setStyleSheet("QFrame#ThicknessCard {border: 1px solid palette(mid); border-radius: 6px;"
                        "background: palette(alternate-base);}");
    auto* metrics = new QGridLayout(card);
    metrics->setContentsMargins(12, 10, 12, 10);
    metrics->setVerticalSpacing(5);
    auto metric = [metrics](int row, const QString& title) {
        auto* value = new QLabel;
        value->setTextInteractionFlags(Qt::TextSelectableByMouse);
        metrics->addWidget(new QLabel(title), row, 0);
        metrics->addWidget(value, row, 1, Qt::AlignRight);
        return value;
    };
    width95_ = metric(0, "P95 厚度");
    width95_->setStyleSheet("font-size: 18px; font-weight: bold; color: #2f8cff;");
    width95_->setToolTip("法向距离的第 97.5 百分位与第 2.5 百分位之差");
    const QStringList names{"P99 厚度", "最大厚度", "标准差 σ", "3σ", "均方根 RMS", "有效点数", "平均距离"};
    for (int i = 0; i < names.size(); ++i) values_[i] = metric(i + 1, names[i]);
    values_[0]->setToolTip("法向距离的第 99.5 百分位与第 0.5 百分位之差");
    layout->addWidget(card);

    auto* charts = new QTabBar;
    charts->setDrawBase(false);
    charts->setExpanding(true);
    charts->setStyleSheet("QTabBar::tab {padding: 5px 3px; border-bottom: 2px solid transparent;}"
                          "QTabBar::tab:selected {color: #2f8cff; border-bottom-color: #2f8cff; font-weight: 600;}");
    charts->addTab("侧视图");
    charts->addTab("密度图");
    charts->addTab("直方图");
    charts->addTab("累计分布");
    charts->addTab("热力图");
    charts->setTabToolTip(ThicknessChart::Side, "点线表示拟合平面，绿色和橙色虚线分别表示中央 95% 和 99% 的上下边界。\n左键拖动平移，滚轮缩放，双击复位。");
    charts->setTabToolTip(ThicknessChart::Density, "沿主轴展开，颜色表示网格内点数，虚线为拟合平面。");
    charts->setTabToolTip(ThicknessChart::Histogram, "橙线为按均值 μ 和标准差 σ 拟合的正态分布。超出显示范围的点计入两端。");
    charts->setTabToolTip(ThicknessChart::Cumulative, "横轴为到平面的绝对距离，纵轴为累计点数占比。标注达到各占比所需的最小距离。");
    charts->setTabToolTip(ThicknessChart::Heatmap, "沿主轴和次轴划分网格，颜色表示平均法向偏差。蓝色为负，橙色为正，空白处无数据。");
    layout->addWidget(charts);

    auto* controls = new QWidget;
    auto* row = new QHBoxLayout(controls);
    row->setContentsMargins(0, 0, 0, 0);
    auto* direction = new QComboBox;
    direction->addItems({"长边侧视（沿次轴）", "短边侧视（沿主轴）"});
    direction->setToolTip("长边侧视沿主轴展开，短边侧视沿次轴展开。两个观察方向均平行于拟合平面。");
    auto* enlarge = new QCheckBox("放大厚度");
    enlarge->setToolTip("默认横纵等比例。勾选后单独拉伸法向，便于观察薄层。滚轮缩放，双击复位。");
    row->addWidget(direction);
    row->addStretch();
    row->addWidget(enlarge);
    layout->addWidget(controls);

    chart_ = new ThicknessChart;
    chart_->setMinimumSize(245, 185);
    layout->addWidget(chart_, 1);
    connect(direction, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int index) {
        chart_->alongU = index == 1;
        chart_->resetZoom();
    });
    connect(enlarge, &QCheckBox::toggled, this, [this](bool checked) {
        chart_->enlarge = checked;
        chart_->resetZoom();
    });
    connect(charts, &QTabBar::currentChanged, this, [this, controls](int index) {
        controls->setVisible(index == ThicknessChart::Side);
        chart_->view = index;
        chart_->update();
    });
    auto* reportTitle = new QLabel("分析结果");
    reportTitle->setStyleSheet("font-weight: bold;");
    layout->addWidget(reportTitle);
    report_ = new QLabel;
    report_->setWordWrap(true);
    report_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    layout->addWidget(report_);
    setWidget(content);
    connect(calculate_, &QPushButton::clicked, this, &SelectionThicknessPanel::calculate);
    clearSelection();
}

void SelectionThicknessPanel::clearSelection(bool projected)
{
    ++selection_;
    busy_ = false;
    hasResult_ = false;
    points_.clear();
    calculate_->setEnabled(false);
    calculate_->setText("计算");
    showResult({});
    report_->setText(projected ? "请先关闭平面投影和深度投影，再测量点云厚度。"
                               : "请先框选一块平面点云。");
}

void SelectionThicknessPanel::setPoints(const QVector<PointCloudPoint>& points)
{
    points_ = points;
    calculate_->setEnabled(!busy_ && !points_.isEmpty());
    if (!busy_ && !hasResult_) {
        report_->setText(points_.isEmpty() ? "选区内没有点云。" : "点击“计算”查看当前选区的分析结果。");
    }
}

void SelectionThicknessPanel::calculate()
{
    busy_ = true;
    calculate_->setEnabled(false);
    calculate_->setText("计算中…");
    auto* watcher = new QFutureWatcher<Result>(this);
    connect(watcher, &QFutureWatcher<Result>::finished, this, [this, watcher, id = selection_] {
        watcher->deleteLater();
        if (id != selection_) return;
        busy_ = false;
        hasResult_ = true;
        calculate_->setText("计算");
        calculate_->setEnabled(!points_.isEmpty());
        showResult(watcher->result());
    });
    watcher->setFuture(QtConcurrent::run([points = points_] { return PointCloudThickness::analyze(points); }));
}

void SelectionThicknessPanel::showResult(const Result& result)
{
    chart_->dataSet = result;
    chart_->resetZoom();
    if (!result.fitCount) {
        elapsed_->setText("耗时：—");
        width95_->setText("—");
        for (auto* value : values_) value->setText("—");
        if (hasResult_) {
            values_[5]->setText(QString::number(result.validCount));
            report_->setText(result.validCount < 3 ? "有效点少于 3 个，请扩大选区。"
                                                   : "无法确定平面，请框选一块非共线的平面点云。");
        }
        return;
    }
    elapsed_->setText(QString("耗时：%1 ms").arg(result.elapsedMs, 0, 'f', 2));
    auto mm = [](double v) { return QString::number(v, 'f', 2) + " mm"; };
    width95_->setText(mm(result.width95Mm));
    values_[0]->setText(mm(result.width99Mm));
    values_[1]->setText(mm(result.fullWidthMm));
    values_[2]->setText(mm(result.sigmaMm));
    values_[3]->setText(mm(3 * result.sigmaMm));
    values_[4]->setText(mm(result.rmsMm));
    values_[5]->setText(QString::number(result.validCount));
    values_[6]->setText(QString::number(result.meanRangeM, 'f', 3) + " m");
    const auto section = [](const QString& heading, const QString& body) {
        return QString("<p style='margin: 0 0 6px 0'><b>%1</b>　%2</p>").arg(heading, body);
    };
    const QString tail = result.fullWidthMm - result.width99Mm >= 0.005
        ? QString("比 P99 多 %1，反映两端少量点的影响。").arg(mm(result.fullWidthMm - result.width99Mm))
        : QStringLiteral("与 P99 在当前精度下基本一致。");
    const QString spread = result.outside3Sigma
        ? QString("%1 个点（%2%）落在均值 ±3σ 之外。").arg(result.outside3Sigma)
              .arg(fixed(100.0 * result.outside3Sigma / result.validCount))
        : QStringLiteral("全部点均落在均值 ±3σ 内。");
    const QString shift = fixed(result.rmsMm) == fixed(result.sigmaMm)
        ? QStringLiteral("与 σ 接近，整体偏移对 RMS 的影响很小。")
        : QString("高于 σ，包含 %1 的平均法向偏移。").arg(mm(result.meanMm));
    QString report = section("主体厚度", QString("中央 95% 的点跨 %1（P95），中央 99% 跨 %2（P99），相差 %3。")
        .arg(mm(result.width95Mm), mm(result.width99Mm), mm(result.width99Mm - result.width95Mm)));
    report += section("极端偏差", QString("最大厚度为 %1，%2").arg(mm(result.fullWidthMm), tail));
    report += section("离散程度", QString("σ 为 %1，3σ 为 %2。%3")
        .arg(mm(result.sigmaMm), mm(3 * result.sigmaMm), spread));
    report += section("整体偏差", QString("RMS 为 %1，%2").arg(mm(result.rmsMm), shift));
    if (result.validCount < 200)
        report += QStringLiteral("样本不足 200 个，P99 易受单个点影响。");
    report_->setText(report);
}

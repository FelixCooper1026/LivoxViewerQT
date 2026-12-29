#include "widgets/ImuPlot.h"

#include <QIcon>
#include <QMouseEvent>
#include <QPainter>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

const std::array<QColor, 3> ImuPlot::colors = {QColor(214, 64, 69), QColor(45, 156, 99), QColor(47, 111, 196)};

ImuPlot::ImuPlot(QWidget* parent, const QString& title, const QStringList& names,
                 Fields fields, double minimum, double maximum)
    : QWidget(parent), m_title(title), m_names(names),
      m_unit(title.section('(', 1).section(')', 0, 0)), m_fields(fields),
      m_defaultMin(minimum), m_defaultMax(maximum), m_min(minimum), m_max(maximum)
{
    setMouseTracking(true);
    setAttribute(Qt::WA_OpaquePaintEvent);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

void ImuPlot::setSamples(const QVector<ImuVisualizationSample>& samples)
{
    if (samples.isEmpty() || m_samples.isEmpty() ||
        samples.last().timestampSec < m_samples.constLast().timestampSec) {
        resetScale();
    }
    m_samples = samples;
    m_start = samples.isEmpty() ? 0 : std::max(0.0, samples.last().timestampSec - kImuVisibleWindowSec);
    m_frameDirty = true;
    update();
}

void ImuPlot::setAutoScale(bool enabled)
{
    m_autoScale = enabled;
    if (enabled) {
        m_fitScale = true;
        m_frameDirty = true;
        update();
    }
}

void ImuPlot::resetScale()
{
    m_min = m_defaultMin;
    m_max = m_defaultMax;
    m_fitScale = true;
    m_grid = {};
    m_frameDirty = true;
    update();
}

double ImuPlot::xForTime(double time) const
{
    return m_plot.left() + (time - m_start) * (m_plot.width() - 1) / kImuVisibleWindowSec;
}

double ImuPlot::yForValue(double value) const
{
    return m_plot.bottom() - (value - m_min) * (m_plot.height() - 1) / (m_max - m_min);
}

void ImuPlot::buildCurves()
{
    // Keep each pixel column's extrema in sample order. Hover always uses the full data.
    struct Column {
        QPointF low, high;
        void flush(QVector<QPointF>& line) const
        {
            if (low.x() < high.x()) line << low << high;
            else if (low != high) line << high << low;
            else line << low;
        }
    };
    std::array<Column, 3> columns;
    int column = -1;
    double low = std::numeric_limits<double>::max();
    double high = std::numeric_limits<double>::lowest();
    for (auto& curve : m_curves) {
        curve.resize(0);
        curve.reserve(std::min(int(m_samples.size()), 2 * m_plot.width()));
    }
    for (const auto& sample : std::as_const(m_samples)) {
        const double x = xForTime(sample.timestampSec);
        const int next = int(x);
        for (int i = 0; i < 3; ++i) {
            const double value = sample.*m_fields[i];
            low = std::min(low, value);
            high = std::max(high, value);
            auto& bucket = columns[i];
            if (next != column) {
                if (column >= 0) bucket.flush(m_curves[i]);
                bucket.low = bucket.high = QPointF(x, value);
            } else {
                if (value < bucket.low.y()) bucket.low = QPointF(x, value);
                if (value > bucket.high.y()) bucket.high = QPointF(x, value);
            }
        }
        column = next;
    }
    for (int i = 0; i < 3; ++i) columns[i].flush(m_curves[i]);

    if (m_autoScale) {
        const double margin = std::max(0.05, (high - low) * 0.12);
        const double targetMin = low - margin;
        const double targetMax = high + margin;
        if (m_fitScale || low < m_min || high > m_max) {
            m_min = m_fitScale ? targetMin : std::min(m_min, targetMin);
            m_max = m_fitScale ? targetMax : std::max(m_max, targetMax);
        } else if (targetMax - targetMin < 0.75 * (m_max - m_min)) {
            m_min += (targetMin - m_min) * 0.06;
            m_max += (targetMax - m_max) * 0.06;
        }
        m_fitScale = false;
    }
    for (auto& curve : m_curves) {
        for (auto& p : curve) p.setY(yForValue(p.y()));
    }
}

void ImuPlot::drawGrid()
{
    m_grid = QPixmap(size() * devicePixelRatioF());
    m_grid.setDevicePixelRatio(devicePixelRatioF());
    m_grid.fill(palette().color(QPalette::Base));
    QPainter p(&m_grid);
    p.setFont(font());
    const int h = fontMetrics().height();
    p.setPen(palette().color(QPalette::Midlight));
    for (int i = 0; i <= 5; ++i) {
        const int x = m_plot.left() + i * (m_plot.width() - 1) / 5;
        p.drawLine(x, m_plot.top(), x, m_plot.bottom());
    }
    for (int i = 0; i <= 4; ++i) {
        const int y = m_plot.top() + i * (m_plot.height() - 1) / 4;
        p.drawLine(m_plot.left(), y, m_plot.right(), y);
    }
    p.setPen(palette().color(QPalette::Text));
    p.drawText(QRect(m_plot.left(), height() - h, m_plot.width(), h), Qt::AlignCenter, QStringLiteral("时间 (s)"));
    p.translate(0, m_plot.bottom());
    p.rotate(-90);
    p.drawText(QRect(0, 0, m_plot.height(), h), Qt::AlignCenter, m_title);
}

void ImuPlot::drawFrame()
{
    const QFontMetrics fm = fontMetrics();
    const int h = fm.height();
    const int right = fm.horizontalAdvance(QString::number(m_start + kImuVisibleWindowSec, 'f', 2)) / 2 + 6;
    const QRect previousPlot = m_plot;
    m_plot = rect().adjusted(h + fm.horizontalAdvance("-000.00") + 10, h / 2 + 4, -right, -2 * h - 6);
    if (previousPlot != m_plot || m_grid.isNull() || m_grid.devicePixelRatio() != devicePixelRatioF()) {
        drawGrid();
        m_frame = QPixmap(m_grid.size());
        m_frame.setDevicePixelRatio(devicePixelRatioF());
    }
    QPainter p(&m_frame);
    p.drawPixmap(0, 0, m_grid);
    p.setFont(font());
    p.setPen(palette().color(QPalette::Text));
    if (!m_plot.isValid()) return;
    if (!m_samples.isEmpty()) buildCurves();
    for (int i = 0; i <= 4; ++i) {
        const int y = m_plot.top() + i * (m_plot.height() - 1) / 4;
        p.drawText(QRect(h, y - h / 2, m_plot.left() - h - 5, h), Qt::AlignRight | Qt::AlignVCenter,
                   QString::number(m_max - (m_max - m_min) * i / 4, 'f', 2));
    }
    for (int i = 0; i <= 5; ++i) {
        const int x = m_plot.left() + i * (m_plot.width() - 1) / 5;
        const QString tick = QString::number(m_start + i, 'f', 2);
        p.drawText(x - fm.horizontalAdvance(tick) / 2, m_plot.bottom() + h, tick);
    }
    if (m_samples.isEmpty()) {
        const QPoint c = m_plot.center();
        QIcon(QStringLiteral(":/icons/status_pending.svg")).paint(&p, QRect(c.x() - 16, c.y() - 28, 32, 32));
        p.drawText(m_plot.translated(0, 10 + h / 2), Qt::AlignCenter, QStringLiteral("等待 IMU 数据"));
        return;
    }
    p.setClipRect(m_plot);
    p.setRenderHint(QPainter::Antialiasing);
    // Cosmetic pens keep Qt's fast line rasterizer even on scaled displays.
    const bool highDpi = devicePixelRatioF() >= 1.5;
    const qreal halfWidth = highDpi ? 0.45 : 0.35;
    for (int i = 0; i < 3; ++i) {
        p.setPen(QPen(colors[i], 0));
        const auto& line = m_curves[i];
        if (line.size() == 1) {
            p.drawPoint(line.first());
        } else {
            p.save();
            p.translate(highDpi ? -0.2 : -0.15, -halfWidth);
            p.drawPolyline(line.constData(), int(line.size()));
            p.translate(highDpi ? 0 : 0.3, 2 * halfWidth);
            p.drawPolyline(line.constData(), int(line.size()));
            if (highDpi) {
                p.translate(0.6, -halfWidth);
                p.drawPolyline(line.constData(), int(line.size()));
            }
            p.restore();
        }
    }
}

void ImuPlot::mouseMoveEvent(QMouseEvent* event)
{
    m_mouse = event->pos();
    m_mouseMoved = true;
}

void ImuPlot::leaveEvent(QEvent*)
{
    m_mouse = {-1, -1};
    m_mouseMoved = true;
    refreshHover();
}

void ImuPlot::refreshHover()
{
    if (!m_mouseMoved || m_frameDirty) return;
    const QRegion previous = m_hoverRegion;
    updateHover();
    update(previous | m_hoverRegion);
}

void ImuPlot::updateHover()
{
    m_mouseMoved = false;
    m_hoverRegion = {};
    if (!m_plot.contains(m_mouse) || m_samples.isEmpty()) {
        m_hoverIndex = -1;
        return;
    }
    const double time = m_start + (m_mouse.x() - m_plot.left()) * kImuVisibleWindowSec / (m_plot.width() - 1);
    auto it = std::lower_bound(m_samples.cbegin(), m_samples.cend(), time,
        [](const ImuVisualizationSample& sample, double t) { return sample.timestampSec < t; });
    if (it == m_samples.cend() || (it != m_samples.cbegin() &&
        time - (it - 1)->timestampSec <= it->timestampSec - time)) {
        --it;
    }
    const int index = int(it - m_samples.cbegin());
    if (m_hoverIndex != index) {
        m_hoverIndex = index;
        m_lines[0] = QStringLiteral("时间：%1 s").arg(it->timestampSec, 0, 'f', 3);
        int width = 0;
        const QFontMetrics fm = fontMetrics();
        for (int i = 0; i < 3; ++i) {
            m_lines[i + 1] = QStringLiteral("%1：%2 %3").arg(m_names[i]).arg((*it).*m_fields[i], 0, 'f', 3).arg(m_unit);
            width = std::max(width, fm.horizontalAdvance(m_lines[i + 1]));
        }
        m_tooltip.setSize(QSize(std::max(width, fm.horizontalAdvance(m_lines[0])) + 32, fm.height() * 4 + 12));
    }
    int x = m_mouse.x() + 14;
    if (x + m_tooltip.width() > m_plot.right()) x = m_mouse.x() - 14 - m_tooltip.width();
    int y = m_mouse.y() - 14 - m_tooltip.height();
    if (y < m_plot.top()) y = m_mouse.y() + 14;
    m_tooltip.moveTo(std::max(m_plot.left(), x),
                     std::max(m_plot.top(), std::min(y, m_plot.bottom() - m_tooltip.height())));
    m_hoverRegion = QRegion(m_tooltip.adjusted(-2, -2, 2, 2)) |
                    QRect(qRound(xForTime(it->timestampSec)) - 7, m_plot.top(), 15, m_plot.height());
}

void ImuPlot::drawHover(QPainter& p)
{
    const auto& sample = m_samples.at(m_hoverIndex);
    const double x = xForTime(sample.timestampSec);
    p.setClipRect(m_plot);
    p.setRenderHint(QPainter::Antialiasing);
    p.setPen(QPen(palette().color(QPalette::Text), 1, Qt::DashLine));
    p.drawLine(QPointF(x, m_plot.top()), QPointF(x, m_plot.bottom()));
    p.setPen(QPen(palette().color(QPalette::Base), 1.4));
    for (int i = 0; i < 3; ++i) {
        p.setBrush(colors[i]);
        p.drawEllipse(QPointF(x, yForValue(sample.*m_fields[i])), 4.5, 4.5);
    }
    p.setPen(palette().color(QPalette::Mid));
    p.setBrush(palette().color(QPalette::Base));
    p.drawRoundedRect(m_tooltip, 4, 4);
    p.setPen(palette().color(QPalette::Text));
    const int h = fontMetrics().height();
    for (int i = 0; i < 4; ++i) {
        const int top = m_tooltip.top() + 6 + i * h;
        if (i) p.fillRect(m_tooltip.left() + 8, top + h / 2 - 3, 7, 7, colors[i - 1]);
        p.drawText(m_tooltip.left() + (i ? 21 : 8), top + fontMetrics().ascent(), m_lines[i]);
    }
}

void ImuPlot::paintEvent(QPaintEvent*)
{
    if (m_frameDirty) {
        drawFrame();
        m_frameDirty = false;
        m_hoverIndex = -1;
        updateHover();
    }
    QPainter p(this);
    p.drawPixmap(0, 0, m_frame);
    if (m_hoverIndex >= 0) drawHover(p);
}

void ImuPlot::resizeEvent(QResizeEvent*)
{
    m_frameDirty = true;
}

void ImuPlot::changeEvent(QEvent* event)
{
    QWidget::changeEvent(event);
    if (event->type() == QEvent::PaletteChange || event->type() == QEvent::FontChange) {
        m_grid = {};
        m_frameDirty = true;
        update();
    }
}

#pragma once

#include "imu/ImuVisualizationData.h"

#include <QPixmap>
#include <QWidget>
#include <array>

class ImuPlot final : public QWidget
{
public:
    using Field = double ImuVisualizationSample::*;
    using Fields = std::array<Field, 3>;
    static const std::array<QColor, 3> colors;

    ImuPlot(QWidget* parent, const QString& title, const QStringList& names,
            Fields fields, double minimum, double maximum);

    void setSamples(const QVector<ImuVisualizationSample>& samples);
    void setAutoScale(bool enabled);
    void resetScale();
    void refreshHover();

protected:
    void paintEvent(QPaintEvent*) override;
    void resizeEvent(QResizeEvent*) override;
    void changeEvent(QEvent*) override;
    void mouseMoveEvent(QMouseEvent*) override;
    void leaveEvent(QEvent*) override;

private:
    void buildCurves();
    void drawGrid();
    void drawFrame();
    void updateHover();
    void drawHover(QPainter& painter);
    double xForTime(double time) const;
    double yForValue(double value) const;

    QString m_title;
    QStringList m_names;
    QString m_unit;
    Fields m_fields;
    double m_defaultMin, m_defaultMax;
    double m_min, m_max;
    double m_start = 0;
    bool m_autoScale = true;
    bool m_fitScale = true;
    QVector<ImuVisualizationSample> m_samples;
    std::array<QVector<QPointF>, 3> m_curves;
    QRect m_plot;
    QPixmap m_grid;
    QPixmap m_frame;
    bool m_frameDirty = true;
    QPoint m_mouse{-1, -1};
    bool m_mouseMoved = false;
    int m_hoverIndex = -1;
    QRect m_tooltip;
    QRegion m_hoverRegion;
    std::array<QString, 4> m_lines;
};

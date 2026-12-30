#pragma once

#include "PointCloudThickness.h"
#include <QScrollArea>

class QLabel;
class QPushButton;
class ThicknessChart;

class SelectionThicknessPanel : public QScrollArea
{
public:
    explicit SelectionThicknessPanel(QWidget* parent);
    void setPoints(const QVector<PointCloudPoint>& points);
    void clearSelection(bool projected = false);

private:
    void calculate();
    void showResult(const PointCloudThickness::Result& result);

    QVector<PointCloudPoint> points_;
    quint64 selection_ = 0;
    bool busy_ = false;
    bool hasResult_ = false;
    QPushButton* calculate_;
    QLabel* elapsed_;
    QLabel* report_;
    QLabel* width95_;
    std::array<QLabel*, 7> values_;
    ThicknessChart* chart_;
};

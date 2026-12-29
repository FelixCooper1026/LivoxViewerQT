#ifndef LIVOXVIEWER_POINTCLOUDFILTERSTATE_H
#define LIVOXVIEWER_POINTCLOUDFILTERSTATE_H

#include "PointCloudFilter.h"

#include <QPointer>

class QDialog;
class QLabel;

struct PointCloudFilterState
{
    PointCloudFilter::Config config;
    QPointer<QDialog> dialog;
    QPointer<QLabel> timing;

    const PointCloudFilter::Config& activeConfig() const
    {
        static const PointCloudFilter::Config disabled;
        return dialog.isNull() ? disabled : config;
    }
};

#endif // LIVOXVIEWER_POINTCLOUDFILTERSTATE_H

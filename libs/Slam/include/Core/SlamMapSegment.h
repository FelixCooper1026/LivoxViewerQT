#pragma once

#include "Core/SlamTypes.h"
#include <QMatrix4x4>
#include <QQuaternion>
#include <algorithm>

// The dense map and the display window share the original frame storage.
// Repeated closures change only the absolute transform, never the points.
struct SlamMapSegment {
    int64_t timestampNs = 0;
    QVector<SlamPoint> points;
    QMatrix4x4 odomFromPublished;
    QMatrix4x4 correction;

    static QMatrix4x4 matrix(const SlamPose& p)
    {
        QMatrix4x4 m;
        m.translate(float(p.tx), float(p.ty), float(p.tz));
        m.rotate(QQuaternion(float(p.qw), float(p.qx), float(p.qy), float(p.qz)).normalized());
        return m;
    }

    void correct(const QVector<SlamPose>& nodes)
    {
        auto it = std::lower_bound(nodes.cbegin(), nodes.cend(), timestampNs,
            [](const auto& node, int64_t time) { return node.timestampNs < time; });
        if (it == nodes.cbegin() || it == nodes.cend()) {
            correction = matrix(it == nodes.cbegin() ? nodes.front() : nodes.back()) * odomFromPublished;
            return;
        }
        const auto& a = *(it - 1);
        const auto& b = *it;
        const double t = double(timestampNs - a.timestampNs) / double(b.timestampNs - a.timestampNs);
        QMatrix4x4 mapFromOdom;
        mapFromOdom.translate(float(a.tx + t * (b.tx - a.tx)), float(a.ty + t * (b.ty - a.ty)),
                              float(a.tz + t * (b.tz - a.tz)));
        mapFromOdom.rotate(QQuaternion::slerp(QQuaternion(a.qw, a.qx, a.qy, a.qz),
                                             QQuaternion(b.qw, b.qx, b.qy, b.qz), float(t)).normalized());
        correction = mapFromOdom * odomFromPublished;
    }
};

struct SlamMapSnapshot {
    QVector<SlamMapSegment> segments;
    qsizetype count = 0;
    qsizetype size() const { return count; }
    bool isEmpty() const { return count == 0; }
};

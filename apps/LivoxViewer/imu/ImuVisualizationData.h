#pragma once

#include "PlaybackSource.h"

#include <QByteArray>
#include <QMap>
#include <QQuaternion>
#include <QThreadPool>
#include <QVector>

#include <memory>

struct ImuVisualizationSample
{
    double timestampSec;
    double gx, gy, gz;
    double ax, ay, az;
    double rollDeg, pitchDeg, yawDeg;
    QQuaternion orientation;
};

struct ImuVisualizationSamplesSnapshot
{
    QVector<ImuVisualizationSample> samples;
    uint64_t revision = 0;
    QQuaternion orientation;
};

class LiveImuHistory
{
public:
    LiveImuHistory();
    void append(uint32_t handle, const QByteArray& packet, bool reset);
    void remove(uint32_t handle);
    ImuVisualizationSamplesSnapshot snapshot(uint32_t handle, uint64_t previousRevision) const;

private:
    struct Track;
    QMap<uint32_t, std::shared_ptr<Track>> m_tracks;
    uint64_t m_revision = 0;
    QThreadPool m_worker;
};

struct PlaybackImuTrack
{
    uint64_t originNs = 0;
    QVector<ImuVisualizationSample> samples;
    ImuVisualizationSamplesSnapshot snapshot(uint64_t timeNs, uint64_t previousRevision) const;
};

using PlaybackImuTracks = QMap<uint32_t, PlaybackImuTrack>;
PlaybackImuTracks preparePlaybackImu(const Playback::Source& source);

constexpr double kImuVisibleWindowSec = 5.0;

#ifndef LIVOXVIEWER_PLAYBACKCONTROLLERSTATE_H
#define LIVOXVIEWER_PLAYBACKCONTROLLERSTATE_H

#include <QElapsedTimer>
#include <QMap>
#include <QString>
#include <QtGlobal>
#include <QVector>
#include <cstdint>
#include <memory>

#include "Lvx2PlaybackController.h"
#include "PlaybackSource.h"
#include "imu/ImuVisualizationData.h"
#include "PointCloudFrame.h"

class QLabel;
class QPushButton;
class QComboBox;
class QSlider;
class QTimer;
class QWidget;

struct PlaybackImuClock
{
    uint64_t startNs = 0;
    uint64_t endNs = 0;
    QElapsedTimer elapsed;
    double fraction = 0;
    double intervalMs = 1;

    double progress() const
    {
        return elapsed.isValid() ? std::min(1.0, fraction + elapsed.nsecsElapsed() / (intervalMs * 1e6))
                                 : fraction;
    }

    void pause()
    {
        fraction = progress();
        elapsed.invalidate();
    }

    uint64_t timeNs() const
    {
        if (endNs <= startNs) return startNs;
        return startNs + uint64_t(progress() * double(endNs - startNs - 1));
    }
};

struct PlaybackControllerState
{
    std::shared_ptr<Playback::Source> source;
    QVector<Playback::DeviceInfo> devices;
    QMap<uint32_t, bool> deviceVisible;
    QString path;
    bool active = false;
    bool loading = false;
    bool playing = false;
    bool fileInfoDockVisible = false;
    int frame = -1;
    int frameCount = 0;
    quint64 loadToken = 0;

    QTimer* timer = nullptr;
    QElapsedTimer flightBarRefresh;
    QWidget* bar = nullptr;
    QPushButton* playPauseButton = nullptr;
    QPushButton* firstFrameButton = nullptr;
    QPushButton* prevFrameButton = nullptr;
    QPushButton* nextFrameButton = nullptr;
    QPushButton* lastFrameButton = nullptr;
    QSlider* progressSlider = nullptr;
    QLabel* label = nullptr;
    QComboBox* speedCombo = nullptr;
    QComboBox* modeCombo = nullptr;

    bool updatingSlider = false;
    bool progressSliderDragging = false;
    double speed = 1.0;
    Lvx2Playback::Mode mode = Lvx2Playback::Mode::SlidingWindow;

    int slidingWindowStart = -1;
    int slidingWindowEnd = -1;
    QVector<PointCloudPoint> slidingWindowPoints;
    QVector<int> slidingWindowSegmentPointCounts;
    QVector<uint64_t> slidingWindowSegmentTimestamps;
    QVector<QVector<int>> slidingWindowSegmentLineNumbers;
    uint64_t slidingWindowTimestamp = 0;
    PlaybackImuTracks imuTracks;
    PlaybackImuClock imuClock;
    QMap<uint32_t, uint32_t> imuHandleByLidarId;
    uint32_t nextPlaybackImuHandle = 0x80000001u;

    void resetSlidingWindow()
    {
        slidingWindowStart = -1;
        slidingWindowEnd = -1;
        slidingWindowPoints.clear();
        slidingWindowSegmentPointCounts.clear();
        slidingWindowSegmentTimestamps.clear();
        slidingWindowSegmentLineNumbers.clear();
        slidingWindowTimestamp = 0;
    }

    void resetPlaybackImuHandles()
    {
        imuTracks.clear();
        imuClock = {};
        imuHandleByLidarId.clear();
        nextPlaybackImuHandle = 0x80000001u;
    }

    uint32_t playbackImuHandleForLidarId(uint32_t lidarId)
    {
        auto it = imuHandleByLidarId.find(lidarId);
        if (it != imuHandleByLidarId.end()) {
            return it.value();
        }
        const uint32_t handle = nextPlaybackImuHandle++;
        imuHandleByLidarId.insert(lidarId, handle);
        return handle;
    }
};

#endif // LIVOXVIEWER_PLAYBACKCONTROLLERSTATE_H

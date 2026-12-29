#include "imu/ImuVisualizationData.h"

#include "imu/ImuAttitudeEstimator.h"
#include "LidarPacketUtils.h"
#include "LidarSdkTypes.h"

#include <QMutexLocker>
#include <QVarLengthArray>
#include <boost/circular_buffer.hpp>
#include <algorithm>
#include <limits>

namespace {

ImuVisualizationSample estimate(ImuAttitudeEstimator& estimator, double seconds,
                                float gx, float gy, float gz, float ax, float ay, float az)
{
    const auto attitude = estimator.update(seconds, gx, gy, gz, ax, ay, az);
    return {seconds, gx, gy, gz, ax, ay, az, attitude.rollDeg, attitude.pitchDeg,
            attitude.yawDeg, attitude.orientation};
}

template<typename Iterator>
QVector<ImuVisualizationSample> visibleSamples(Iterator begin, Iterator end)
{
    const double start = (end - 1)->timestampSec - kImuVisibleWindowSec;
    const auto first = std::lower_bound(begin, end, start,
        [](const ImuVisualizationSample& sample, double t) { return sample.timestampSec < t; });
    return QVector<ImuVisualizationSample>(first, end);
}

} // namespace

struct LiveImuHistory::Track
{
    QMutex mutex;
    uint64_t revision = 0;
    uint64_t originNs = 0;
    ImuAttitudeEstimator estimator;
    boost::circular_buffer<ImuVisualizationSample> samples{1024};
};

LiveImuHistory::LiveImuHistory()
{
    // One FIFO worker preserves estimator order across packets.
    m_worker.setMaxThreadCount(1);
}

void LiveImuHistory::remove(uint32_t handle)
{
    m_tracks.remove(handle);
}

void LiveImuHistory::append(uint32_t handle, const QByteArray& packet, bool reset)
{
    auto& track = m_tracks[handle];
    if (!track || reset) {
        // Queued work for an old connection can only write to the old track.
        track = std::make_shared<Track>();
    }
    m_worker.start([track, packet, revision = ++m_revision]() {
        const auto* header = reinterpret_cast<const LivoxLidarEthernetPacket*>(packet.constData());
        const auto* data = reinterpret_cast<const LivoxLidarImuRawPoint*>(header->data);
        const uint64_t timestamp = LivoxCore::parseLivoxTimestamp(header->timestamp);
        if (!track->revision) {
            track->originNs = timestamp;
        }
        const double seconds = double(timestamp - track->originNs) / 1e9;
        QVarLengthArray<ImuVisualizationSample, 4> batch;
        for (int i = 0; i < header->dot_num; ++i) {
            const auto& raw = data[i];
            batch.append(estimate(track->estimator, seconds, raw.gyro_x, raw.gyro_y,
                                  raw.gyro_z, raw.acc_x, raw.acc_y, raw.acc_z));
        }
        QMutexLocker lock(&track->mutex);
        auto& history = track->samples;
        while (!history.empty() && seconds - history.front().timestampSec > 60.0) {
            history.pop_front();
        }
        if (history.size() + batch.size() > history.capacity()) {
            history.set_capacity(history.capacity() * 2);
        }
        history.insert(history.end(), batch.begin(), batch.end());
        track->revision = revision;
    });
}

ImuVisualizationSamplesSnapshot LiveImuHistory::snapshot(uint32_t handle, uint64_t previousRevision) const
{
    const auto track = m_tracks.value(handle);
    if (!track) return {};
    QMutexLocker lock(&track->mutex);
    if (track->samples.empty()) return {};
    ImuVisualizationSamplesSnapshot result;
    result.revision = track->revision;
    result.orientation = track->samples.back().orientation;
    if (result.revision != previousRevision) {
        result.samples = visibleSamples(track->samples.cbegin(), track->samples.cend());
    }
    return result;
}

PlaybackImuTracks preparePlaybackImu(const Playback::Source& source)
{
    PlaybackImuTracks tracks;
    QMap<uint32_t, ImuAttitudeEstimator> estimators;
    const auto samples = source.readImuSamples(0, std::numeric_limits<uint64_t>::max());
    for (const auto& raw : samples) {
        auto& track = tracks[raw.lidarId];
        if (track.samples.isEmpty()) track.originNs = raw.timestampNs;
        const double seconds = double(raw.timestampNs - track.originNs) / 1e9;
        track.samples.append(estimate(estimators[raw.lidarId], seconds, raw.gyroX, raw.gyroY,
                                      raw.gyroZ, raw.accX, raw.accY, raw.accZ));
    }
    return tracks;
}

ImuVisualizationSamplesSnapshot PlaybackImuTrack::snapshot(uint64_t timeNs, uint64_t previousRevision) const
{
    if (timeNs < originNs) return {};
    const double seconds = double(timeNs - originNs) / 1e9;
    const auto next = std::upper_bound(samples.cbegin(), samples.cend(), seconds,
        [](double t, const ImuVisualizationSample& sample) { return t < sample.timestampSec; });
    if (next == samples.cbegin()) return {};

    ImuVisualizationSamplesSnapshot result;
    result.revision = uint64_t(next - samples.cbegin());
    if (result.revision != previousRevision) {
        result.samples = visibleSamples(samples.cbegin(), next);
    }
    const auto& last = *(next - 1);
    result.orientation = last.orientation;
    if (next != samples.cend()) {
        const double interval = next->timestampSec - last.timestampSec;
        if (interval <= 1.0) {
            result.orientation = QQuaternion::slerp(last.orientation, next->orientation,
                                                    float((seconds - last.timestampSec) / interval));
        }
    }
    return result;
}

#include "Io/PcapSlamSource.h"
#include "Io/RosbagSlamSource.h"
#include "LvxReader.h"
#include "Lvx2Reader.h"
#include "PlaybackSource.h"

#include <QCommandLineParser>
#include <QCoreApplication>
#include <QDataStream>
#include <QFileInfo>
#include <QSaveFile>
#include <QTextStream>
#include <limits>
#include <exception>
#include <memory>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <string>

namespace {
bool preparePcapLibrary(bool allowLegacy)
{
    wchar_t systemDirectory[MAX_PATH] = {};
    const auto length = GetSystemDirectoryW(systemDirectory, MAX_PATH);
    if (length == 0 || length >= MAX_PATH)
        return false;
    const std::wstring directory(systemDirectory, length);
    const auto npcap = directory + LR"(\Npcap\wpcap.dll)";
    // Keep this module loaded for the delay-load import. The absolute path and
    // altered search path also pick up Npcap's matching Packet.dll beside it.
    if (LoadLibraryExW(npcap.c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH))
        return true;
    const auto legacy = directory + LR"(\wpcap.dll)";
    return allowLegacy && LoadLibraryExW(legacy.c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH);
}
}
#endif

int main(int argc, char** argv) try
{
    QCoreApplication app(argc, argv);
    QCoreApplication::setApplicationName(QStringLiteral("AngleSpacingTool"));
    QCommandLineParser parser;
    parser.setApplicationDescription(QStringLiteral("Extract native lidar frames for angular spacing analysis (no SLAM)."));
    parser.addHelpOption();
    parser.addPositionalArgument("input", "Livox PCAP, LVX/LVX2, ROS bag/db3/metadata.yaml or MCAP.");
    parser.addPositionalArgument("output", "Binary exchange file for angle_spacing.py.");
    const QCommandLineOption topic("topic", "ROS lidar topic (default: auto-detect).", "name");
    const QCommandLineOption limit("limit-ms", "Stop after the requested input span plus a look-ahead frame.", "ms", "1000");
    const QCommandLineOption packetFrames("pcap-frame-ms", "PCAP grouping period for approximate frame mode.", "ms", "100");
    parser.addOptions({topic, limit, packetFrames});
    parser.process(app);
    QTextStream err(stderr);
    const auto args = parser.positionalArguments();
    if (args.size() != 2)
        parser.showHelp(2);
    const QFileInfo input(args[0]), output(args[1]);
    bool limitOk = false, groupOk = false;
    const auto spanMs = parser.value(limit).toLongLong(&limitOk);
    const auto groupMs = parser.value(packetFrames).toInt(&groupOk);
    if (!input.isFile() || output.exists() || !limitOk || spanMs < 1 || spanMs > 3600000 ||
        !groupOk || groupMs < 1 || groupMs > 1000) {
        err << "Input must exist, output must be new, and time limits must be valid.\n";
        return 2;
    }
    QSaveFile file(args[1]);
    if (!file.open(QIODevice::WriteOnly)) {
        err << file.errorString() << '\n';
        return 1;
    }
    QDataStream out(&file);
    out.setByteOrder(QDataStream::LittleEndian);
    out.setFloatingPointPrecision(QDataStream::SinglePrecision);
    out.writeRawData("LVA1", 4);
    const qint64 spanNs = spanMs * 1000000;
    int frames = 0;
    qint64 first = 0;
    quint32 id = 0;
    QString error;
    bool multipleDevices = false;
    bool reachedLimit = false;
    auto startFrame = [&](qint64 begin, qint64 end, quint8 quality, qsizetype count) {
        if (out.status() != QDataStream::Ok || count > 10000000) {
            error = QStringLiteral("Frame exceeds output limit or writing failed.");
            return false;
        }
        if (frames == 0)
            first = begin;
        ++frames;
        out << begin << end << quality << quint32(count);
        return true;
    };
    auto consume = [&](SlamInputFrame&& frame) {
        if (frames && id != frame.sourceId) {
            multipleDevices = true;
            return false;
        }
        id = frame.sourceId;
        const bool real = frame.hasPointOffsetTime && frame.timeSource == SlamTimeSource::LivoxPacketTimestamp;
        if (!startFrame(frame.frameStartNs, frame.frameEndNs, real ? 1 : 0, frame.points.size()))
            return false;
        for (const auto& p : frame.points) {
            const qint64 timestamp = p.hasOffsetTime && p.offsetNs >= 0 &&
                                     frame.frameStartNs <= (std::numeric_limits<qint64>::max)() - p.offsetNs
                                         ? frame.frameStartNs + p.offsetNs : -1;
            out << timestamp << p.x << p.y << p.z;
        }
        reachedLimit = frame.frameStartNs - first >= spanNs;
        return !reachedLimit && out.status() == QDataStream::Ok;
    };
    bool ok = false;
    const QString ext = input.suffix().toLower();
    if (ext == "pcap" || ext == "pcapng" || ext == "cap") {
#ifdef _WIN32
        if (!preparePcapLibrary(ext != "pcapng")) {
            err << "Npcap runtime is missing or cannot be loaded. PCAPNG requires Npcap.\n";
            return 1;
        }
#endif
        PcapSlamSource source(groupMs);
        ok = source.streamFrames(args[0], false, nullptr, consume, [](int64_t, int64_t) {}, &error);
        multipleDevices = multipleDevices || source.summary().devices.size() > 1;
    } else if (ext == "bag" || ext == "db3" || ext == "mcap" || input.fileName() == "metadata.yaml") {
        RosbagSlamSourceConfig config;
        config.lidarTopic = parser.value(topic);
        config.requireImu = false;
        config.requirePointOffsetTime = false;
        config.allowLivoxDriver2PointCloud2 = true;
        config.allowLivoxDriverPointCloud2SynthesizedTime = true;
        config.synthesizePointOffsetTime = true;
        config.useLivoxCustomTimebase = true;
        RosbagSlamSource source(config);
        ok = source.streamFrames(args[0], nullptr, consume, [](int64_t, int64_t) {}, &error);
        if (ok)
            QTextStream(stdout) << "Lidar topic: " << source.summary().lidarTopic << '\n';
    } else if (ext == "lvx" || ext == "lvx2") {
        std::unique_ptr<Playback::Source> source;
        if (ext == "lvx")
            source = std::make_unique<Lvx::LvxReader>(false, nullptr, false);
        else
            source = std::make_unique<Lvx2::Lvx2Reader>(false, nullptr, false);
        if (source->load(args[0])) {
            const auto devices = source->devices();
            multipleDevices = devices.size() != 1;
            if (!multipleDevices) {
                const QMap<uint32_t, bool> visible{{devices.first().lidarId, true}};
                const auto duration = qint64(source->nominalFrameDurationNs());
                ok = duration > 0 && duration <= 10000000000LL;
                for (int i = 0; ok && i < source->frameCount() && i * duration < spanNs; ++i) {
                    PointCloudFrame frame{};
                    const auto begin = i * duration;
                    ok = source->readFrame(i, visible, frame) &&
                         startFrame(begin, begin + duration, 2, frame.points.size());
                    if (!ok)
                        break;
                    for (const auto& p : frame.points)
                        out << qint64(-1) << p.x << p.y << p.z;
                }
            }
        }
        if (!ok && error.isEmpty())
            error = source->errorMessage();
    } else {
        error = QStringLiteral("Unsupported input extension.");
    }
    if (multipleDevices) {
        err << "Input must contain only one lidar; split devices first.\n";
        return 1;
    }
    if ((!ok && !reachedLimit) || !frames || out.status() != QDataStream::Ok || !file.commit()) {
        err << "Extraction failed: " << (error.isEmpty() ? file.errorString() : error) << '\n';
        return 1;
    }
    QTextStream(stdout) << "Extracted frames: " << frames << '\n';
    return 0;
}
catch (const std::exception& error)
{
    QTextStream(stderr) << "Extraction error: " << error.what() << '\n';
    return 1;
}

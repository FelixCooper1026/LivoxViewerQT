#include "DynamicFilterController.h"

#include "FreeDomDynamicPointFilter.h"
#include "MDetectorDynamicPointFilter.h"

bool DynamicFilterController::configure(const DynamicFilterRuntimeConfig& config,
                                        std::string* error)
{
    finalMap_.reset();
    config_ = config;
    backend_ = config.backend;
    switch(backend_)
    {
    case DynamicFilterBackend::MDetector:
        filter_ = std::make_unique<MDetectorDynamicPointFilter>();
        break;
    case DynamicFilterBackend::FreeDOM:
        filter_ = std::make_unique<FreeDomDynamicPointFilter>();
        break;
    case DynamicFilterBackend::Disabled:
        filter_.reset();
        if(error)
            error->clear();
        return true;
    }
    return filter_->configure(config_, error);
}

void DynamicFilterController::reset()
{
    std::lock_guard<std::mutex> lock(mapMutex_);
    if(filter_)
        filter_->reset();
}

std::shared_ptr<const FreeDomMapSnapshot> DynamicFilterController::freeDomSnapshot(bool finalize)
{
    std::lock_guard<std::mutex> lock(mapMutex_);
    if (finalMap_) return finalMap_;
    auto map = std::make_shared<FreeDomMapSnapshot>(
        static_cast<const FreeDomDynamicPointFilter&>(*filter_).snapshot());
    if (finalize) {
        // Release the voxel blocks on the mapping worker. A queued export can still
        // read this immutable snapshot while the UI processes the last few frames.
        finalMap_ = map;
        filter_.reset();
    }
    return map;
}

bool DynamicFilterController::processFrame(const DynamicFilterFrame& frame,
                                           DynamicFilterResult* result,
                                           std::string* error)
{
    if(result == nullptr || frame.lidarFrameCloud == nullptr)
    {
        if(error)
            *error = "Dynamic filter received a null frame cloud or result.";
        return false;
    }
    if (backend_ == DynamicFilterBackend::FreeDOM) {
        std::lock_guard<std::mutex> lock(mapMutex_);
        return filter_->processFrame(frame, result, error);
    }
    if(filter_)
        return filter_->processFrame(frame, result, error);

    *result = DynamicFilterResult{};
    result->timestampNs = frame.timestampNs;
    result->labels.resize(frame.lidarFrameCloud->points.size());
    result->stats.backend = DynamicFilterBackend::Disabled;
    result->stats.inputPointCount =
        static_cast<int>(frame.lidarFrameCloud->points.size());
    result->stats.staticPointCount = result->stats.inputPointCount;
    if(error)
        error->clear();
    return true;
}

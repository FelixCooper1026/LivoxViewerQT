#ifndef DYNAMICFILTER_DYNAMICFILTERCONTROLLER_H
#define DYNAMICFILTER_DYNAMICFILTERCONTROLLER_H

#include "IDynamicPointFilter.h"

#include <memory>
#include <mutex>

class DynamicFilterController {
public:
    bool configure(const DynamicFilterRuntimeConfig& config,
                   std::string* error);
    void reset();
    bool processFrame(const DynamicFilterFrame& frame,
                      DynamicFilterResult* result,
                      std::string* error);
    DynamicFilterBackend backend() const noexcept { return backend_; }
    std::shared_ptr<const FreeDomMapSnapshot> freeDomSnapshot(bool finalize = false);

private:
    DynamicFilterRuntimeConfig config_;
    DynamicFilterBackend backend_ = DynamicFilterBackend::Disabled;
    std::unique_ptr<IDynamicPointFilter> filter_;
    std::mutex mapMutex_;
    std::shared_ptr<const FreeDomMapSnapshot> finalMap_;
};

#endif // DYNAMICFILTER_DYNAMICFILTERCONTROLLER_H

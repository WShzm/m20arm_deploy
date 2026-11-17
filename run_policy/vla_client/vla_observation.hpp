#pragma once
#include "vla_protocol.hpp"
#include "vla_websocket_client.hpp"
#include <memory>

namespace manipulator {
class VlaObservationUnavailable : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

// 后台读取接口快照并组装观测，控制线程只提交电机快照。
class VlaObservationAssembler {
public:
    VlaObservationAssembler(VlaObservationConfig config, VlaObservationSources sources);
    ~VlaObservationAssembler();
    VlaObservation BuildObservation(const VlaChunkRequest& request) const;
private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};
}  // namespace manipulator

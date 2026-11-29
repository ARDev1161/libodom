#pragma once
#include "odom/fusion.hpp"
#include <functional>
namespace odom {
enum class BackendFamily { recursive_gaussian, fixed_lag, batch, multi_hypothesis, external };
struct BackendInfo {
    std::string id;
    BackendFamily family;
    std::string state_layout;
    bool requires_core_imu{false};
    bool delayed_measurements{false};
    bool multiple_hypotheses{false};
    std::optional<BackendCapabilities> capabilities;
};
using BackendFactory=std::function<std::unique_ptr<IEstimatorBackend>()>;
// Application-owned registry, no process-wide static registration or dependencies.
class BackendRegistry {
public:
    Status add(BackendInfo,BackendFactory);
    std::vector<BackendInfo> available()const;
    std::unique_ptr<IEstimatorBackend> create(const std::string& id)const;
    std::unique_ptr<IEstimatorBackend> create(const std::string& id,const BackendRequirements&)const;
private:
    struct Entry {BackendInfo info;BackendFactory factory;};
    std::map<std::string,Entry> entries_;
};
}

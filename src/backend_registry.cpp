#include "odom/backend_registry.hpp"
#include <utility>
#include <algorithm>
namespace odom {
Status BackendRegistry::add(BackendInfo info,BackendFactory factory){
    if(info.id.empty()||info.state_layout.empty()||!factory||entries_.count(info.id))return Status::invalid_configuration;
    if(info.capabilities){
        const auto& c=*info.capabilities;
        const bool multi=std::find(c.outputs.begin(),c.outputs.end(),BackendOutput::multiple_hypotheses)!=c.outputs.end();
        if(!valid_backend_capabilities(c)||c.state_layout!=info.state_layout||
           info.delayed_measurements!=(c.temporal.delayed_replay||c.temporal.fixed_lag)||info.multiple_hypotheses!=multi||
           (info.requires_core_imu&&c.required_model_groups.empty()))return Status::invalid_configuration;
    }
    auto id=info.id;entries_.emplace(std::move(id),Entry{std::move(info),std::move(factory)});
    return Status::ok;
}
std::vector<BackendInfo> BackendRegistry::available()const{
    std::vector<BackendInfo> out;for(const auto& e:entries_)out.push_back(e.second.info);return out;
}
std::unique_ptr<IEstimatorBackend> BackendRegistry::create(const std::string& id)const{
    auto it=entries_.find(id);if(it==entries_.end())return nullptr;
    auto backend=it->second.factory();if(!backend)return nullptr;
    if(auto c=backend->capabilities()){
        const auto& info=it->second.info;auto t=backend->temporal_capabilities();
        if(!valid_backend_capabilities(*c)||c->state_layout!=info.state_layout||
           c->temporal.delayed_replay!=t.delayed_replay||c->temporal.fixed_lag!=t.fixed_lag||c->temporal.joint_intervals!=t.joint_intervals||c->temporal.process_intervals!=t.process_intervals||
           c->adaptive_noise!=backend->supports_adaptive_noise()||
           (info.capabilities&&!same_backend_capabilities(*c,*info.capabilities)))return nullptr;
    }else if(it->second.info.capabilities)return nullptr;
    return backend;
}
std::unique_ptr<IEstimatorBackend> BackendRegistry::create(const std::string& id,const BackendRequirements& req)const{
    auto backend=create(id);if(!backend)return nullptr;
    auto c=backend->capabilities();
    if(!c||!supports_backend_requirements(*c,req))return nullptr;
    if(req.temporal==TemporalPolicy::rewind_and_replay&&!backend->checkpoint())return nullptr;
    return backend;
}
}

#include "odom/backend_registry.hpp"
#include <utility>
namespace odom {
Status BackendRegistry::add(BackendInfo info,BackendFactory factory){
    if(info.id.empty()||info.state_layout.empty()||!factory||entries_.count(info.id))return Status::invalid_configuration;
    auto id=info.id;entries_.emplace(std::move(id),Entry{std::move(info),std::move(factory)});
    return Status::ok;
}
std::vector<BackendInfo> BackendRegistry::available()const{
    std::vector<BackendInfo> out;for(const auto& e:entries_)out.push_back(e.second.info);return out;
}
std::unique_ptr<IEstimatorBackend> BackendRegistry::create(const std::string& id)const{
    auto it=entries_.find(id);return it==entries_.end()?nullptr:it->second.factory();
}
}

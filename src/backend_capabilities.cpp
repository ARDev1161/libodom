#include "odom/backend_capabilities.hpp"
#include <algorithm>
#include <set>
namespace odom {
namespace {
template<class T>bool contains(const std::vector<T>& v,const T& x){return std::find(v.begin(),v.end(),x)!=v.end();}
template<class T>bool unique(const std::vector<T>& v){return std::set<T>(v.begin(),v.end()).size()==v.size();}
bool name(const std::string& s){return !s.empty()&&s.size()<=128;}
bool known(BackendOutput o){
    switch(o){
    case BackendOutput::local_pose:case BackendOutput::body_twist:case BackendOutput::pose_covariance:
    case BackendOutput::twist_covariance:case BackendOutput::planar_observability:case BackendOutput::forecast:
    case BackendOutput::multiple_hypotheses:case BackendOutput::offline_trajectory:case BackendOutput::motion_modes:case BackendOutput::spatial_observability:case BackendOutput::inertial_status:return true;
    }
    return false;
}
bool same_temporal(TemporalCapabilities a,TemporalCapabilities b){
    return a.delayed_replay==b.delayed_replay&&a.fixed_lag==b.fixed_lag&&a.joint_intervals==b.joint_intervals&&a.process_intervals==b.process_intervals;
}
}
bool valid_backend_capabilities(const BackendCapabilities& c){
    if(!name(c.state_layout)||c.measurement_models.size()>256||!unique(c.measurement_models)||
       c.required_model_groups.size()>32||c.outputs.size()>16||!unique(c.outputs))return false;
    for(const auto& m:c.measurement_models)if(!name(m))return false;
    for(auto o:c.outputs)if(!known(o))return false;
    for(const auto& g:c.required_model_groups){
        if(g.empty()||g.size()>32||!unique(g))return false;
        for(const auto& m:g)if(!contains(c.measurement_models,m))return false;
    }
    return true;
}
bool same_backend_capabilities(const BackendCapabilities& a,const BackendCapabilities& b){
    return a.state_layout==b.state_layout&&a.measurement_models==b.measurement_models&&
        a.required_model_groups==b.required_model_groups&&a.outputs==b.outputs&&same_temporal(a.temporal,b.temporal)&&
        a.innovation_statistics==b.innovation_statistics&&a.adaptive_noise==b.adaptive_noise;
}
bool supports_backend_requirements(const BackendCapabilities& c,const BackendRequirements& r){
    if(!valid_backend_capabilities(c)||(!r.state_layout.empty()&&r.state_layout!=c.state_layout)||
       (r.joint_intervals&&!c.temporal.joint_intervals)||(r.innovation_statistics&&!c.innovation_statistics)||
       (r.adaptive_noise&&!c.adaptive_noise)||(r.process_intervals&&!c.temporal.process_intervals)||
       (c.temporal.process_intervals&&r.temporal!=TemporalPolicy::reject_late))return false;
    switch(r.temporal){
    case TemporalPolicy::reject_late:case TemporalPolicy::reorder:break;
    case TemporalPolicy::rewind_and_replay:if(!c.temporal.delayed_replay)return false;break;
    case TemporalPolicy::fixed_lag:if(!c.temporal.fixed_lag)return false;break;
    default:return false;
    }
    for(const auto& m:r.measurement_models)if(!contains(c.measurement_models,m))return false;
    for(auto o:r.outputs)if(!contains(c.outputs,o))return false;
    return true;
}
bool satisfies_backend_sources(const BackendCapabilities& c,const std::vector<SourceConfig>& sources){
    if(!valid_backend_capabilities(c))return false;
    for(const auto& s:sources)if(!contains(c.measurement_models,s.model))return false;
    for(const auto& g:c.required_model_groups){
        bool found=false;
        for(const auto& s:sources)if(s.enabled&&contains(g,s.model)){found=true;break;}
        if(!found)return false;
    }
    return true;
}
}

#include "odom/model_quality_profile.hpp"
#include <algorithm>
#include <cmath>
namespace odom {
namespace {
bool compatible(const std::string& model,ModelQualityProfile p){
    switch(p){
    case ModelQualityProfile::wheel_contact:
        return model=="wheel_linear_speed"||model=="wheel_twist"||model=="wheel_planar_twist";
    case ModelQualityProfile::lidar_valid_fraction:
    case ModelQualityProfile::lidar_static_fraction:
        return model=="lidar_twist_se2";
    case ModelQualityProfile::optical_texture:
        return model=="flow_xy"||model=="floor_flow_xy";
    case ModelQualityProfile::vio_inliers:
        return model=="vio_twist_se2"||model=="camera_twist_se2";
    case ModelQualityProfile::imu_excess_vibration:
        return model=="gyro_z"||model=="gyro_xyz"||model=="ahrs_yaw";
    case ModelQualityProfile::uwb_nlos:
        return model=="anchor_range";
    }
    return false;
}
bool fraction(double v){return std::isfinite(v)&&v>=0.&&v<=1.;}
bool same_schema(const EvidenceSchema& a,const EvidenceSchema& b){
    return a.producer==b.producer&&a.metric==b.metric&&a.unit==b.unit&&a.kind==b.kind&&
        a.type==b.type&&a.version==b.version&&a.max_age_ns==b.max_age_ns&&
        a.minimum==b.minimum&&a.maximum==b.maximum&&a.enum_values==b.enum_values;
}
}
std::optional<ModelQualityProfileInfo> model_quality_profile_info(ModelQualityProfile p)noexcept{
    switch(p){
    case ModelQualityProfile::wheel_contact:return ModelQualityProfileInfo{"wheel.contact_confidence",false,""};
    case ModelQualityProfile::lidar_valid_fraction:return ModelQualityProfileInfo{"lidar.valid_fraction",false,"libodom.lidar_scan"};
    case ModelQualityProfile::lidar_static_fraction:return ModelQualityProfileInfo{"lidar.static_fraction",false,""};
    case ModelQualityProfile::optical_texture:return ModelQualityProfileInfo{"optical.texture_support_fraction",false,""};
    case ModelQualityProfile::vio_inliers:return ModelQualityProfileInfo{"vio.inlier_fraction",false,""};
    case ModelQualityProfile::imu_excess_vibration:return ModelQualityProfileInfo{"imu.excess_vibration_score",true,""};
    case ModelQualityProfile::uwb_nlos:return ModelQualityProfileInfo{"uwb.nlos_score",true,""};
    }
    return std::nullopt;
}
Status configure_model_quality(SourceConfig& c,ModelQualityProfile profile,const ModelQualityOptions& o){
    const auto info=model_quality_profile_info(profile);
    if(!info||!compatible(c.model,profile))return Status::unsupported;
    if(c.adaptive_noise||!o.not_accounted_in_covariance||o.producer.empty()||o.producer.size()>128||
       (*info->fixed_producer&&o.producer!=info->fixed_producer)||!fraction(o.good_threshold)||!fraction(o.bad_threshold)||
       o.max_age_ns<=0||(c.health_policy&&!valid_health_policy(*c.health_policy)))return Status::invalid_configuration;
    auto health=c.health_policy?std::make_shared<SourceHealthPolicy>(*c.health_policy):std::make_shared<SourceHealthPolicy>();
    EvidenceSchema s;s.producer=o.producer;s.metric=info->metric;s.unit="1";s.minimum=0.;s.maximum=1.;s.max_age_ns=o.max_age_ns;
    auto existing=std::find_if(health->schemas.begin(),health->schemas.end(),[&](const auto& v){return v.metric==s.metric;});
    if(existing==health->schemas.end())health->schemas.push_back(s);
    else if(!same_schema(*existing,s))return Status::invalid_configuration;
    // Existing deliberately-required schema is preserved, not silently weakened.
    auto policy=std::make_shared<AdaptiveNoisePolicy>();
    policy->max_scale=o.max_scale;policy->increase_factor=o.increase_factor;policy->decrease_factor=o.decrease_factor;
    policy->bad_after=o.bad_after;policy->good_after=o.good_after;
    policy->intrinsic=IntrinsicNoiseRule{s.metric,{o.good_threshold,o.bad_threshold,info->higher_is_worse},true};
    auto next=c;next.health_policy=health;next.adaptive_noise=policy;
    if(!valid_health_policy(*health)||!valid_adaptive_noise(next))return Status::invalid_configuration;
    c=std::move(next);return Status::ok;
}
}

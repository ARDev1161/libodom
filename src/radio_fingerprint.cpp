#include "odom/radio_fingerprint.hpp"
#include <cmath>
namespace odom {
namespace {
bool likelihood_ok(double v){return std::isfinite(v)&&v>0&&v<=1;}
bool finite(const std::array<double,2>& p){return std::isfinite(p[0])&&std::isfinite(p[1]);}
}
Status validate_radio_fingerprint(const RadioFingerprintObservation& o){
    if(o.map_frame.empty()||o.base_frame.empty()||o.map_frame==o.base_frame||o.calibration_revision.empty()||o.calibration_revision.size()>128)
        return Status::invalid_configuration;
    if((o.evidence.stream.empty()||o.evidence.stream.size()>128)||!finite(o.base_receiver_xy)||!likelihood_ok(o.outside_likelihood)||o.regions.empty())
        return Status::invalid_measurement;
    if(o.technology!=RadioTechnology::wifi&&o.technology!=RadioTechnology::ble&&o.technology!=RadioTechnology::jointly_calibrated)
        return Status::invalid_measurement;
    if(o.regions.size()>max_radio_fingerprint_regions)return Status::queue_overflow;
    for(std::size_t i=0;i<o.regions.size();++i){
        const auto& a=o.regions[i];
        if(!finite(a.min_xy)||!finite(a.max_xy)||!likelihood_ok(a.likelihood)||
           a.min_xy[0]>=a.max_xy[0]||a.min_xy[1]>=a.max_xy[1])return Status::invalid_measurement;
        for(std::size_t j=0;j<i;++j){
            const auto& b=o.regions[j];
            if(a.min_xy[0]<b.max_xy[0]&&b.min_xy[0]<a.max_xy[0]&&a.min_xy[1]<b.max_xy[1]&&b.min_xy[1]<a.max_xy[1])
                return Status::invalid_measurement;
        }
    }
    return Status::ok;
}
RadioLikelihoodQuery evaluate_validated_radio_fingerprint(const RadioFingerprintObservation& o,const std::array<double,3>& p){
    constexpr double pi=3.14159265358979323846;
    if(o.regions.size()>max_radio_fingerprint_regions)return {Status::queue_overflow,{}};
    if(!std::isfinite(p[0])||!std::isfinite(p[1])||!std::isfinite(p[2])||p[2]<-pi||p[2]>=pi)
        return {Status::invalid_measurement,{}};
    const double c=std::cos(p[2]),s=std::sin(p[2]);
    const std::array<double,2> xy{p[0]+c*o.base_receiver_xy[0]-s*o.base_receiver_xy[1],
                                  p[1]+s*o.base_receiver_xy[0]+c*o.base_receiver_xy[1]};
    if(!finite(xy))return {Status::numerical_failure,{}};
    for(const auto& a:o.regions){
        if(xy[0]>=a.min_xy[0]&&xy[0]<a.max_xy[0]&&xy[1]>=a.min_xy[1]&&xy[1]<a.max_xy[1]){
            if(!likelihood_ok(a.likelihood))return {Status::invalid_measurement,{}};
            return {Status::ok,std::log(a.likelihood)};
        }
    }
    if(!likelihood_ok(o.outside_likelihood))return {Status::invalid_measurement,{}};
    return {Status::ok,std::log(o.outside_likelihood)};
}
RadioLikelihoodQuery radio_fingerprint_log_likelihood(const RadioFingerprintObservation& o,const std::array<double,3>& p){
    const auto status=validate_radio_fingerprint(o);
    if(status!=Status::ok)return {status,{}};
    return evaluate_validated_radio_fingerprint(o,p);
}
}

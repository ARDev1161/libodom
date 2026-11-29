#include "odom/processors/lidar_evidence.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace odom {
namespace {
constexpr double tau=6.2831853071795864769;
constexpr const char* producer="libodom.lidar_scan";
struct Metric {const char* id;const char* unit;double maximum;};
constexpr Metric metrics[]={
    {"lidar.finite_fraction","1",1.},
    {"lidar.valid_fraction","1",1.},
    {"lidar.scan_aperture","rad",tau},
    {"lidar.valid_angular_coverage","rad",tau},
    {"lidar.max_invalid_run","rad",tau}
};
class Processor final:public ISourceProcessor{
public:
    explicit Processor(LidarEvidenceOptions o):options_(o){}
    void reset()noexcept override{}
    std::optional<ProcessedSample> process(const NumericSample& s)override{
        if(s.schema!=lidar_scan_schema||s.value.size()<5||s.value.size()-4>options_.max_beams||
           !s.covariance.empty()||s.source.id.empty()||s.source.id.size()>128||!s.source.generation||
           (s.start_stamp&&*s.start_stamp>=s.stamp))return std::nullopt;
        const auto& v=s.value;const std::size_t n=v.size()-4;
        const double step=std::abs(v[1]),lo=v[2],hi=v[3],span=step*n;
        if(!std::isfinite(v[0])||!std::isfinite(step)||step<=0.||!std::isfinite(lo)||!std::isfinite(hi)||
           lo<0.||hi<=lo||!std::isfinite(span)||span>tau+1e-6)return std::nullopt;
        std::size_t finite=0,valid=0,run=0,max_run=0,prefix=0;
        for(std::size_t i=0;i<n;++i){
            const double x=v[i+4];const bool f=std::isfinite(x);
            finite+=f;
            if(f&&x>=lo&&x<=hi){++valid;run=0;}
            else{++run;max_run=std::max(max_run,run);if(valid==0)++prefix;}
        }
        if(std::abs(span-tau)<=1e-6&&valid)max_run=std::max(max_run,prefix+run);
        const double values[]={double(finite)/n,double(valid)/n,std::min(span,tau),std::min(step*valid,tau),std::min(step*max_run,tau)};
        ProcessedSample out;
        for(std::size_t i=0;i<5;++i){
            QualityEvidence e;e.source=s.source;e.stamp=s.stamp;e.sequence=s.sequence;e.valid_for=options_.max_age_ns;
            e.producer=producer;e.metric=metrics[i].id;e.unit=metrics[i].unit;e.value=values[i];
            out.evidence.push_back(std::move(e));
        }
        return out; // no motion estimate from one scan
    }
private:
    LidarEvidenceOptions options_;
};
}
SourceHealthPolicy lidar_evidence_schema(Stamp age){
    if(age<=0)throw std::invalid_argument("invalid LiDAR evidence age");
    SourceHealthPolicy p;
    for(const auto& m:metrics){
        EvidenceSchema s;s.producer=producer;s.metric=m.id;s.unit=m.unit;s.minimum=0.;s.maximum=m.maximum;s.max_age_ns=age;
        p.schemas.push_back(std::move(s));
    }
    return p;
}
std::unique_ptr<ISourceProcessor> make_lidar_evidence_processor(LidarEvidenceOptions o){
    if(!o.max_beams||o.max_beams>65536||o.max_age_ns<=0)throw std::invalid_argument("invalid LiDAR evidence options");
    return std::make_unique<Processor>(o);
}
}

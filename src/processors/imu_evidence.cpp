#include "odom/processors/imu_evidence.hpp"
#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>
namespace odom {
namespace {
constexpr const char* producer="libodom.imu_numeric";
class Processor final:public ISourceProcessor {
public:
    explicit Processor(ImuEvidenceOptions o):o_(o){}
    void reset()noexcept override{window_.clear();last_.reset();}
    std::optional<ProcessedSample> process(const NumericSample& s)override{
        if(s.schema!=imu_sample_schema||s.start_stamp||(s.value.size()!=6&&s.value.size()!=7)||!s.covariance.empty()||
           s.source.id.empty()||s.source.id.size()>128||!s.source.generation)return std::nullopt;
        for(std::size_t i=0;i<6;++i)if(!std::isfinite(s.value[i])||std::abs(s.value[i])>1e9)return std::nullopt;
        if(s.value.size()==7&&!std::isnan(s.value[6])&&!std::isfinite(s.value[6]))return std::nullopt;
        if(last_&&(s.source.id!=last_->source.id||s.source.generation!=last_->source.generation||
            s.stamp<=last_->stamp||s.sequence<=last_->sequence))return std::nullopt;
        const bool gap=last_&&static_cast<long double>(s.stamp)-last_->stamp>o_.max_gap_ns;
        if(gap)window_.clear();
        last_=s;
        std::array<double,6> sample{};std::copy_n(s.value.begin(),6,sample.begin());
        window_.push_back(sample);if(window_.size()>o_.window_samples)window_.pop_front();
        ProcessedSample out;
        auto emit=[&](const char* metric,const char* unit,EvidenceValue value,EvidenceKind kind=EvidenceKind::quality){
            QualityEvidence e;e.source=s.source;e.stamp=s.stamp;e.sequence=s.sequence;e.valid_for=o_.max_age_ns;
            e.producer=producer;e.metric=metric;e.unit=unit;e.kind=kind;e.value=std::move(value);out.evidence.push_back(std::move(e));
        };
        emit("imu.window_samples","1",static_cast<std::int64_t>(window_.size()));
        emit("imu.sample_gap","1",gap);
        auto saturated=[&](int offset,double range){
            for(int i=offset;i<offset+3;++i)if(std::abs(sample[i])>=o_.saturation_fraction*range)return true;
            return false;
        };
        if(o_.gyro_full_scale_rad_s)emit("imu.gyro_saturated","1",saturated(0,*o_.gyro_full_scale_rad_s));
        if(o_.accel_full_scale_m_s2)emit("imu.accel_saturated","1",saturated(3,*o_.accel_full_scale_m_s2));
        if(s.value.size()==7&&!std::isnan(s.value[6]))emit("imu.temperature","degC",s.value[6],EvidenceKind::context);
        if(window_.size()>=o_.min_samples){
            // Stable per-window Welford variance; bounded by window_samples.
            std::array<double,6> mean{},m2{};double n=0.;
            for(const auto& v:window_){++n;for(std::size_t i=0;i<6;++i){
                const double d=v[i]-mean[i];mean[i]+=d/n;m2[i]+=d*(v[i]-mean[i]);
            }}
            double gv=0.,av=0.;
            for(int i=0;i<3;++i){gv+=std::max(0.,m2[i])/(n-1.);av+=std::max(0.,m2[i+3])/(n-1.);}
            emit("imu.gyro_variance","(rad/s)^2",gv);
            emit("imu.accel_variance","(m/s^2)^2",av);
        }
        return out;
    }
private:
    ImuEvidenceOptions o_;
    std::optional<NumericSample> last_;
    std::deque<std::array<double,6>> window_;
};
}
std::unique_ptr<ISourceProcessor> make_imu_evidence_processor(ImuEvidenceOptions o){
    auto good=[](const std::optional<double>& x){return !x||(std::isfinite(*x)&&*x>0.);};
    if(o.window_samples<2||o.window_samples>512||o.min_samples<2||o.min_samples>o.window_samples||
       o.max_gap_ns<=0||o.max_age_ns<=0||!good(o.gyro_full_scale_rad_s)||!good(o.accel_full_scale_m_s2)||
       !std::isfinite(o.saturation_fraction)||o.saturation_fraction<=0.||o.saturation_fraction>1.)
        throw std::invalid_argument("invalid IMU evidence options");
    return std::make_unique<Processor>(o);
}
SourceHealthPolicy imu_evidence_schema(Stamp age){
    if(age<=0)throw std::invalid_argument("invalid IMU evidence age");
    SourceHealthPolicy p;
    auto add=[&](const char* metric,const char* unit,EvidenceType type,EvidenceKind kind=EvidenceKind::quality,bool nonnegative=false){
        EvidenceSchema s;s.producer=producer;s.metric=metric;s.unit=unit;s.type=type;s.kind=kind;s.max_age_ns=age;
        if(nonnegative)s.minimum=0.;
        p.schemas.push_back(std::move(s));
    };
    add("imu.window_samples","1",EvidenceType::integer,EvidenceKind::quality,true);
    add("imu.sample_gap","1",EvidenceType::boolean);
    add("imu.gyro_saturated","1",EvidenceType::boolean);
    add("imu.accel_saturated","1",EvidenceType::boolean);
    add("imu.temperature","degC",EvidenceType::scalar,EvidenceKind::context);
    add("imu.gyro_variance","(rad/s)^2",EvidenceType::scalar,EvidenceKind::quality,true);
    add("imu.accel_variance","(m/s^2)^2",EvidenceType::scalar,EvidenceKind::quality,true);
    return p;
}
}

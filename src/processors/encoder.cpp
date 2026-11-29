#include "odom/processors/encoder.hpp"
#include <Eigen/Core>
#include <Eigen/Cholesky>
#include <cmath>
#include <algorithm>
#include <stdexcept>
namespace odom {
namespace {
constexpr double tau=6.2831853071795864769;
constexpr const char* producer="libodom.encoder";
bool positive(double v){return std::isfinite(v)&&v>0.;}
bool nonnegative(double v){return std::isfinite(v)&&v>=0.;}
class Processor final:public ISourceProcessor {
public:
    explicit Processor(EncoderOptions o):o_(o){}
    void reset()noexcept override{last_.reset();baseline_.reset();schema_.clear();}
    std::optional<ProcessedSample> process(const NumericSample& s)override{
        const bool ticks=s.schema==wheel_ticks_schema,angle=s.schema==wheel_angle_schema,rate=s.schema==wheel_rate_schema;
        const auto n=o_.wheels;
        if((!ticks&&!angle&&!rate)||s.start_stamp||s.value.size()!=n||s.covariance.size()!=n*n||
           s.source.id.empty()||s.source.id.size()>128||!s.source.generation)return std::nullopt;
        if(last_&&(s.source.id!=last_->source.id||s.source.generation!=last_->source.generation||
            s.stamp<=last_->stamp||s.sequence<=last_->sequence||s.schema!=schema_))return std::nullopt;
        using Row=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
        Eigen::MatrixXd cov=Eigen::Map<const Row>(s.covariance.data(),n,n);
        if(!cov.allFinite()||!cov.isApprox(cov.transpose(),1e-10)||Eigen::LLT<Eigen::MatrixXd>(cov).info()!=Eigen::Success)return std::nullopt;
        Eigen::VectorXd value=Eigen::Map<const Eigen::VectorXd>(s.value.data(),n);
        if(!value.allFinite())return std::nullopt;
        const double period=ticks?o_.tick_modulus:angle?o_.angle_period_rad:0.;
        for(std::size_t i=0;i<n;++i){
            if(ticks&&(std::abs(value(i))>9007199254740991.||std::floor(value(i))!=value(i)))return std::nullopt;
            if(period>0.&&(value(i)<0.||value(i)>=period))return std::nullopt;
        }
        ProcessedSample out;
        auto emit=[&](const char* metric,const char* unit,EvidenceValue value){
            QualityEvidence e;e.source=s.source;e.stamp=s.stamp;e.sequence=s.sequence;e.valid_for=o_.evidence_age_ns;
            e.producer=producer;e.metric=metric;e.unit=unit;e.value=std::move(value);out.evidence.push_back(std::move(e));
        };
        auto status=[&](const char* name){emit("wheel.status","1",std::string(name));};
        // Track only valid raw inputs; source lifecycle reset clears all history.
        last_=s;schema_=s.schema;
        if(!rate){
            if(!baseline_){baseline_=s;status("baseline");return out;}
            const auto previous=std::move(*baseline_);baseline_.reset(); // no shared endpoints between observations
            const long double ns=static_cast<long double>(s.stamp)-previous.stamp;
            const double dt=static_cast<double>(ns*1e-9L);
            emit("wheel.interval_s","s",dt);
            if(ns>o_.max_interval_ns){status("gap");return out;}
            Eigen::VectorXd delta=value-Eigen::Map<const Eigen::VectorXd>(previous.value.data(),n);
            Eigen::VectorXd scale(n);
            for(std::size_t i=0;i<n;++i){
                scale(i)=ticks?tau/o_.ticks_per_revolution[i]:1.;
                // Shortest-path unwrap is justified only when the configured maximum
                // possible physical change is strictly below half a counter period.
                if(period>0.){
                    if(o_.max_wheel_rad_s*dt>=.5*period*scale(i)){status("ambiguous_wrap");return out;}
                    delta(i)=std::remainder(delta(i),period);
                }
            }
            value=delta.cwiseProduct(scale)/dt;
            cov+=Eigen::Map<const Row>(previous.covariance.data(),n,n);
            const Eigen::MatrixXd D=(scale/dt).asDiagonal();
            cov=(D*cov*D).eval();
            if(o_.approximate_interval_rate)cov.diagonal().array()+=o_.interval_rate_variance;
        }
        if(!value.allFinite()||!cov.allFinite())return std::nullopt;
        const double peak=value.cwiseAbs().maxCoeff();
        emit("wheel.peak_rate","rad/s",peak);
        if(peak>o_.max_wheel_rad_s){status("implausible_rate");return out;}
        if(!rate&&!o_.approximate_interval_rate){status("interval_only");return out;}
        Eigen::MatrixXd J(n,n);
        if(n==1)J(0,0)=o_.radius_m[0];
        else J<<.5*o_.radius_m[0],.5*o_.radius_m[1],-o_.radius_m[0]/o_.track_m,o_.radius_m[1]/o_.track_m;
        const Eigen::VectorXd z=J*value;
        const Eigen::MatrixXd P=J*cov*J.transpose();
        if(!z.allFinite()||!P.allFinite()||Eigen::LLT<Eigen::MatrixXd>(P).info()!=Eigen::Success)return std::nullopt;
        Measurement m;m.source=s.source;m.stamp=s.stamp;m.sequence=s.sequence;m.arrival_stamp=s.arrival_stamp;
        m.value.assign(z.data(),z.data()+z.size());
        for(std::size_t i=0;i<n;++i)for(std::size_t j=0;j<n;++j)m.covariance.push_back(P(i,j));
        out.observation=std::move(m);status("valid");return out;
    }
private:
    EncoderOptions o_;
    std::optional<NumericSample> last_,baseline_;
    std::string schema_;
};
}
std::unique_ptr<ISourceProcessor> make_encoder_processor(EncoderOptions o){
    if((o.wheels!=1&&o.wheels!=2)||!positive(o.track_m)||!positive(o.max_wheel_rad_s)||
       !nonnegative(o.tick_modulus)||o.tick_modulus>9007199254740991.||std::floor(o.tick_modulus)!=o.tick_modulus||
       (o.tick_modulus>0.&&o.tick_modulus<2.)||!nonnegative(o.angle_period_rad)||o.max_interval_ns<=0||
       o.max_interval_ns>1000000000LL||o.evidence_age_ns<=0||!nonnegative(o.interval_rate_variance)||
       (o.approximate_interval_rate&&!positive(o.interval_rate_variance)))throw std::invalid_argument("invalid encoder options");
    for(std::size_t i=0;i<o.wheels;++i)if(!positive(o.radius_m[i])||!positive(o.ticks_per_revolution[i]))
        throw std::invalid_argument("invalid wheel geometry");
    return std::make_unique<Processor>(o);
}
SourceHealthPolicy encoder_evidence_schema(Stamp age){
    if(age<=0)throw std::invalid_argument("invalid encoder evidence age");
    SourceHealthPolicy p;EvidenceSchema s;s.producer=producer;s.metric="wheel.status";s.unit="1";s.type=EvidenceType::enumeration;
    s.enum_values={"baseline","gap","ambiguous_wrap","implausible_rate","interval_only","valid"};s.max_age_ns=age;p.schemas.push_back(s);
    for(const auto& m:std::array<std::pair<const char*,const char*>,2>{{{"wheel.interval_s","s"},{"wheel.peak_rate","rad/s"}}}){
        EvidenceSchema q;q.producer=producer;q.metric=m.first;q.unit=m.second;q.minimum=0.;q.max_age_ns=age;p.schemas.push_back(q);
    }
    return p;
}
}

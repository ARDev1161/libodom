#include "odom/processors/gnss.hpp"
#include <Eigen/Core>
#include <Eigen/Cholesky>
#include <cmath>
#include <stdexcept>
namespace odom {
namespace {
constexpr double radians=0.017453292519943295769;
constexpr double a=6378137.;
constexpr double e2=0.0066943799901413165;
constexpr const char* producer="libodom.gnss_fix";
bool valid_geodetic(double lat,double lon,double h){
    return std::isfinite(lat)&&std::abs(lat)<=90.&&std::isfinite(lon)&&std::abs(lon)<=180.&&
        std::isfinite(h)&&h>=-a*.5&&h<=a;
}
Eigen::Vector3d ecef(double lat,double lon,double height){
    lat*=radians;lon*=radians;
    const double s=std::sin(lat),c=std::cos(lat),N=a/std::sqrt(1.-e2*s*s);
    return {(N+height)*c*std::cos(lon),(N+height)*c*std::sin(lon),(N*(1.-e2)+height)*s};
}
Eigen::Matrix3d enu(double lat,double lon){
    lat*=radians;lon*=radians;
    const double s=std::sin(lat),c=std::cos(lat),sl=std::sin(lon),cl=std::cos(lon);
    Eigen::Matrix3d R;R<<-sl,cl,0.,-s*cl,-s*sl,c,c*cl,c*sl,s;return R;
}
class Processor final:public ISourceProcessor {
public:
    explicit Processor(GnssOptions o):o_(o),origin_(ecef(o.datum.latitude_deg,o.datum.longitude_deg,o.datum.ellipsoid_height_m)),
        rotation_(enu(o.datum.latitude_deg,o.datum.longitude_deg)){}
    void reset()noexcept override{}
    std::optional<ProcessedSample> process(const NumericSample& s)override{
        if(s.schema!=gnss_fix_schema||s.start_stamp||s.value.size()<4||s.value.size()>6||
           s.source.id.empty()||s.source.id.size()>128||!s.source.generation)return std::nullopt;
        const auto& v=s.value;
        if(v[3]!=-1.&&v[3]!=0.&&v[3]!=1.&&v[3]!=2.)return std::nullopt;
        ProcessedSample out;
        auto emit=[&](const char* metric,const char* unit,EvidenceValue value){
            QualityEvidence e;e.source=s.source;e.stamp=s.stamp;e.sequence=s.sequence;e.valid_for=o_.max_age_ns;
            e.producer=producer;e.metric=metric;e.unit=unit;e.value=std::move(value);out.evidence.push_back(std::move(e));
        };
        const char* status=v[3]==-1.?"no_fix":v[3]==0.?"fix":v[3]==1.?"sbas":"gbas";
        emit("gnss.status","1",std::string(status));
        if(v.size()>4&&!std::isnan(v[4])){
            if(!std::isfinite(v[4])||v[4]<0.||v[4]>256.||std::floor(v[4])!=v[4])return std::nullopt;
            emit("gnss.satellites","1",static_cast<std::int64_t>(v[4]));
        }
        if(v.size()>5&&!std::isnan(v[5])){
            if(!std::isfinite(v[5])||v[5]<=0.||v[5]>10000.)return std::nullopt;
            emit("gnss.hdop","1",v[5]);
        }
        if(v[3]==-1.)return out; // no observation, even if receiver supplied a stale coordinate
        if(!valid_geodetic(v[0],v[1],v[2]))return std::nullopt;
        const Eigen::Vector3d local=rotation_*(ecef(v[0],v[1],v[2])-origin_);
        if(!local.allFinite()||local.norm()>o_.max_distance_m)return std::nullopt;
        if(s.covariance.empty())return out; // unknown covariance must not become fabricated certainty
        if(s.covariance.size()!=9)return std::nullopt;
        using RowMatrix=Eigen::Matrix<double,3,3,Eigen::RowMajor>;
        const Eigen::Matrix3d C=Eigen::Map<const RowMatrix>(s.covariance.data());
        if(!C.allFinite()||!C.isApprox(C.transpose(),1e-10)||Eigen::LLT<Eigen::Matrix3d>(C).info()!=Eigen::Success)return std::nullopt;
        // Input covariance is local ENU at the fix; rotate into datum ENU.
        const Eigen::Matrix3d T=rotation_*enu(v[0],v[1]).transpose();
        const Eigen::Matrix3d P=T*C*T.transpose();
        const Eigen::Matrix2d xy=P.topLeftCorner<2,2>();
        if(!xy.allFinite()||Eigen::LLT<Eigen::Matrix2d>(xy).info()!=Eigen::Success)return std::nullopt;
        Measurement m;m.source=s.source;m.stamp=s.stamp;m.sequence=s.sequence;m.arrival_stamp=s.arrival_stamp;
        m.value={local.x(),local.y()};m.covariance={xy(0,0),xy(0,1),xy(1,0),xy(1,1)};
        out.observation=std::move(m);return out;
    }
private:
    GnssOptions o_;
    Eigen::Vector3d origin_;
    Eigen::Matrix3d rotation_;
};
}
std::unique_ptr<ISourceProcessor> make_gnss_processor(GnssOptions o){
    if(!valid_geodetic(o.datum.latitude_deg,o.datum.longitude_deg,o.datum.ellipsoid_height_m)||
       !std::isfinite(o.max_distance_m)||o.max_distance_m<=0.||o.max_distance_m>1000000.||o.max_age_ns<=0)
        throw std::invalid_argument("invalid GNSS datum/options");
    return std::make_unique<Processor>(o);
}
SourceHealthPolicy gnss_evidence_schema(Stamp age){
    if(age<=0)throw std::invalid_argument("invalid GNSS evidence age");
    SourceHealthPolicy p;
    EvidenceSchema status;status.producer=producer;status.metric="gnss.status";status.unit="1";
    status.type=EvidenceType::enumeration;status.enum_values={"no_fix","fix","sbas","gbas"};status.max_age_ns=age;
    p.schemas.push_back(status);
    EvidenceSchema count;count.producer=producer;count.metric="gnss.satellites";count.unit="1";
    count.type=EvidenceType::integer;count.minimum=0.;count.maximum=256.;count.max_age_ns=age;
    p.schemas.push_back(count);
    EvidenceSchema hdop;hdop.producer=producer;hdop.metric="gnss.hdop";hdop.unit="1";
    hdop.minimum=0.;hdop.maximum=10000.;hdop.max_age_ns=age;p.schemas.push_back(hdop);
    return p;
}
}

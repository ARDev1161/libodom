#include "odom/local_global.hpp"
#include <Eigen/Geometry>
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <utility>
namespace odom {
namespace {
std::optional<Eigen::Quaterniond> rotation(const Transform& t){
    for(double v:t.translation)if(!std::isfinite(v))return {};
    Eigen::Quaterniond q(t.rotation_xyzw[3],t.rotation_xyzw[0],t.rotation_xyzw[1],t.rotation_xyzw[2]);
    if(!q.coeffs().allFinite()||std::abs(q.norm()-1.)>1e-6)return {};
    return q.normalized();
}
std::optional<double> planar_yaw(const Transform& t){
    auto q=rotation(t);
    if(!q||std::abs(t.translation[2])>1e-6||std::abs(q->x())>1e-6||std::abs(q->y())>1e-6)return {};
    return std::atan2(2.*q->w()*q->z(),1.-2.*q->z()*q->z());
}
bool valid_covariance(const Eigen::Matrix3d& p){
    if(!p.allFinite()||!p.isApprox(p.transpose(),1e-10))return false;
    Eigen::LDLT<Eigen::Matrix3d> d(p);return d.info()==Eigen::Success&&d.isPositive();
}
}
Status LocalPoseHistory::configure(PoseHistoryOptions o){
    if(o.capacity>4096||o.max_age_ns<=0||o.max_age_ns>60000000000LL||
       o.max_interpolation_gap_ns<=0||o.max_interpolation_gap_ns>o.max_age_ns)return Status::invalid_configuration;
    options_=o;clear();return Status::ok;
}
Status LocalPoseHistory::append(LocalPoseSample s){
    if(!enabled())return Status::unsupported;
    if(s.odom_frame.empty()||s.base_frame.empty()||s.odom_frame==s.base_frame||s.interpolated||!rotation(s.odom_from_base))return Status::invalid_measurement;
    if(s.covariance)for(auto v:*s.covariance)if(!std::isfinite(v))return Status::invalid_measurement;
    if(!samples_.empty()){
        const auto& last=samples_.back();
        if(last.timeline_epoch!=s.timeline_epoch||last.odom_frame!=s.odom_frame||last.base_frame!=s.base_frame)return Status::invalid_configuration;
        if(s.stamp<last.stamp)return Status::out_of_order;
        if(s.stamp==last.stamp){samples_.back()=std::move(s);return Status::ok;}
    }
    samples_.push_back(std::move(s));
    while(samples_.size()>options_.capacity||static_cast<long double>(samples_.back().stamp)-samples_.front().stamp>options_.max_age_ns)
        samples_.pop_front();
    return Status::ok;
}
LocalPoseQuery LocalPoseHistory::at(Stamp t)const{
    if(!enabled())return {};
    if(samples_.empty()||t<samples_.front().stamp||t>samples_.back().stamp)return {Status::history_unavailable,{}};
    auto right=std::lower_bound(samples_.begin(),samples_.end(),t,[](const auto& s,Stamp stamp){return s.stamp<stamp;});
    if(right->stamp==t)return {Status::ok,*right};
    auto left=std::prev(right);
    const auto width=static_cast<long double>(right->stamp)-left->stamp;
    if(width>options_.max_interpolation_gap_ns||!left->local_valid||!right->local_valid||left->trajectory_gap||right->trajectory_gap)
        return {Status::history_unavailable,{}};
    const double w=static_cast<double>((static_cast<long double>(t)-left->stamp)/width);
    auto out=*left;out.stamp=t;out.interpolated=true;out.covariance.reset();
    for(int i=0;i<3;++i)out.odom_from_base.translation[i]=(1.-w)*left->odom_from_base.translation[i]+w*right->odom_from_base.translation[i];
    auto q=rotation(left->odom_from_base)->slerp(w,*rotation(right->odom_from_base)).normalized();
    out.odom_from_base.rotation_xyzw={q.x(),q.y(),q.z(),q.w()};
    return {Status::ok,std::move(out)};
}
GlobalPoseQuery compose_global_pose(const std::optional<GlobalAnchor>& anchor,const LocalPoseSample& local){
    if(!anchor)return {};
    const auto& a=*anchor;
    if(a.timeline_epoch!=local.timeline_epoch||a.stamp>local.stamp)return {Status::history_unavailable,{}};
    if(a.map_frame.empty()||a.odom_frame!=local.odom_frame||a.base_frame!=local.base_frame||
       a.map_frame==a.odom_frame||a.map_frame==a.base_frame)return {Status::invalid_configuration,{}};
    if(!a.map_from_odom||!std::all_of(a.observed_axes.begin(),a.observed_axes.end(),[](bool b){return b;}))return {Status::unsupported,{}};
    if(!local.local_valid||local.trajectory_gap)return {Status::history_unavailable,{}};
    auto yaw=planar_yaw(*a.map_from_odom),local_yaw=planar_yaw(local.odom_from_base);
    if(!yaw||!local_yaw)return {Status::invalid_measurement,{}};
    const Eigen::Matrix2d rot=Eigen::Rotation2Dd(*yaw).toRotationMatrix();
    const Eigen::Vector2d pos(local.odom_from_base.translation[0],local.odom_from_base.translation[1]);
    const auto mapped=(rot*pos).eval();
    GlobalPose out;out.stamp=local.stamp;out.anchor_stamp=a.stamp;out.timeline_epoch=local.timeline_epoch;
    out.map_frame=a.map_frame;out.base_frame=a.base_frame;
    out.map_from_base.translation={a.map_from_odom->translation[0]+mapped.x(),a.map_from_odom->translation[1]+mapped.y(),0.};
    const double angle=std::remainder(*yaw+*local_yaw,2.*std::acos(-1.));
    out.map_from_base.rotation_xyzw={0.,0.,std::sin(angle/2.),std::cos(angle/2.)};
    if(!rotation(out.map_from_base))return {Status::numerical_failure,{}};
    if(a.covariance&&local.covariance&&!local.interpolated){
        using RowMatrix=Eigen::Matrix<double,3,3,Eigen::RowMajor>;
        Eigen::Matrix3d pa=Eigen::Map<const RowMatrix>(a.covariance->data()),pl;
        constexpr int axes[]={0,1,5};
        for(int i=0;i<3;++i)for(int j=0;j<3;++j)pl(i,j)=(*local.covariance)[axes[i]*6+axes[j]];
        if(!valid_covariance(pa)||!valid_covariance(pl))return {Status::invalid_measurement,{}};
        Eigen::Matrix3d ja=Eigen::Matrix3d::Identity(),jl=Eigen::Matrix3d::Identity();
        ja(0,2)=-mapped.y();ja(1,2)=mapped.x();jl.topLeftCorner<2,2>()=rot;
        // 2*(A+B) bounds first-order covariance for arbitrary cross-correlation.
        Eigen::Matrix3d p=2.*(ja*pa*ja.transpose()+jl*pl*jl.transpose());
        if(!valid_covariance(p))return {Status::numerical_failure,{}};
        std::array<double,9> values{};
        for(int i=0;i<3;++i)for(int j=0;j<3;++j)values[i*3+j]=p(i,j);
        out.covariance=values;out.valid=true;
    }
    // Interpolated geometry or unknown covariance is never advertised as a
    // validated global estimate. Anchor freshness and relocalization are later policies.
    return {Status::ok,std::move(out)};
}
}

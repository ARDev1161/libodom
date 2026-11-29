#include "odom/local_global.hpp"
#include "odom/planar_estimator.hpp"
#include <stdexcept>
#include <limits>
#include <Eigen/Geometry>
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <utility>
#include <set>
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

namespace {
using Cov3=Eigen::Matrix<double,3,3,Eigen::RowMajor>;
Eigen::Matrix3d pose_covariance(const LocalPoseSample& local){
    Eigen::Matrix3d p;constexpr int axes[]={0,1,5};
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)p(i,j)=(*local.covariance)[axes[i]*6+axes[j]];
    return p;
}
std::array<double,9> array_covariance(const Eigen::Matrix3d& p){
    std::array<double,9> a{};for(int i=0;i<3;++i)for(int j=0;j<3;++j)a[i*3+j]=p(i,j);return a;
}
Transform planar_transform(const Eigen::Vector3d& x){
    return {{x(0),x(1),0.},{0.,0.,std::sin(x(2)/2.),std::cos(x(2)/2.)}};
}
Eigen::Vector3d planar_vector(const Transform& t){
    return {t.translation[0],t.translation[1],*planar_yaw(t)};
}
bool valid_stream(const EvidenceId& id){return !id.stream.empty()&&id.stream.size()<=128;}
}
GlobalSelectionQuery select_global_particle_pose(const GlobalPosterior& p,const GlobalSelectionOptions& o,const EvidenceId& id){
    constexpr double pi=3.14159265358979323846;
    const auto positive=[](double x){return std::isfinite(x)&&x>0;};
    Eigen::Matrix3d floor=Eigen::Map<const Cov3>(o.covariance_floor.data());
    if(!std::isfinite(o.minimum_mass)||o.minimum_mass<=.5||o.minimum_mass>1||
       !positive(o.position_radius_m)||!positive(o.yaw_radius_rad)||o.yaw_radius_rad>=pi/2||
       !positive(o.max_position_std_m)||!positive(o.max_yaw_std_rad)||o.max_yaw_std_rad>=pi/2||
       o.minimum_distinct_particles<2||o.minimum_distinct_particles>max_global_hypotheses||
       !positive(o.max_correction_translation_m)||!positive(o.max_correction_yaw_rad)||o.max_correction_yaw_rad>pi||
       !valid_covariance(floor)||Eigen::LLT<Eigen::Matrix3d>(floor).info()!=Eigen::Success||!valid_stream(id))
        return {Status::invalid_configuration,{},0};
    const auto status=validate_global_posterior({p.stamp,p.timeline_epoch,p.map_frame,p.base_frame,max_global_hypotheses},p);
    if(status!=Status::ok)return {status,{},0};
    if(p.kind!=GlobalPosteriorKind::weighted_particles)return {Status::unsupported,{},0};
    if(!std::all_of(p.observed_axes.begin(),p.observed_axes.end(),[](bool x){return x;}))
        return {Status::outlier,{},0};
    // Use full empirical support, not the maximum individual weight or a
    // covariance computed only after discarding a competing mode.
    Eigen::Vector3d mean=Eigen::Vector3d::Zero();
    double c=0,s=0,total=0;
    for(const auto& h:p.hypotheses){
        const double w=h.weight;total+=w;
        mean[0]+=w*h.map_pose[0];mean[1]+=w*h.map_pose[1];
        c+=w*std::cos(h.map_pose[2]);s+=w*std::sin(h.map_pose[2]);
    }
    if(std::hypot(c,s)<1e-12)return {Status::outlier,{},0};
    mean[0]/=total;mean[1]/=total;mean[2]=std::atan2(s,c);
    if(!mean.allFinite())return {Status::numerical_failure,{},0};
    Eigen::Matrix3d cov=floor;double mass=0;
    std::set<std::array<double,3>> distinct;
    for(const auto& h:p.hypotheses){
        if(h.weight==0)continue;
        Eigen::Vector3d d(h.map_pose[0]-mean[0],h.map_pose[1]-mean[1],std::remainder(h.map_pose[2]-mean[2],2*pi));
        const double w=h.weight/total;
        cov.noalias()+=w*d*d.transpose();
        if(std::hypot(d[0],d[1])<=o.position_radius_m&&std::abs(d[2])<=o.yaw_radius_rad){
            mass+=w;distinct.insert(h.map_pose);
        }
    }
    if(!valid_covariance(cov))return {Status::numerical_failure,{},mass};
    if(mass+1e-12<o.minimum_mass||distinct.size()<o.minimum_distinct_particles||
       std::sqrt(cov(0,0)+cov(1,1))>o.max_position_std_m||std::sqrt(cov(2,2))>o.max_yaw_std_rad)
        return {Status::outlier,{},mass};
    AbsolutePlanarPose z;
    z.stamp=p.stamp;z.timeline_epoch=p.timeline_epoch;z.map_frame=p.map_frame;z.sensor_frame=p.base_frame;
    z.map_from_sensor=planar_transform(mean);z.covariance=array_covariance(cov);z.evidence=id;
    return {Status::ok,std::move(z),mass};
}
AnchorQuery normalize_absolute_pose(const AbsolutePlanarPose& z,const LocalPoseSample& l){
    if(z.stamp!=l.stamp||z.timeline_epoch!=l.timeline_epoch||!l.local_valid||l.trajectory_gap||l.interpolated||!l.covariance)
        return {Status::history_unavailable,{}};
    if(z.map_frame.empty()||z.sensor_frame.empty()||l.odom_frame.empty()||l.base_frame.empty()||
       l.odom_frame==l.base_frame||z.map_frame==l.odom_frame||z.map_frame==l.base_frame||
       z.map_frame==z.sensor_frame||z.sensor_frame==l.odom_frame||!valid_stream(z.evidence))
        return {Status::invalid_configuration,{}};
    auto zy=planar_yaw(z.map_from_sensor),ly=planar_yaw(l.odom_from_base);
    // Mount height is irrelevant to SE(2); roll/pitch is not silently projected.
    auto mount=z.base_from_sensor;mount.translation[2]=0.;
    auto my=planar_yaw(mount);
    if(!zy||!ly||!my||!std::isfinite(z.base_from_sensor.translation[2]))return {Status::invalid_measurement,{}};
    Eigen::Matrix3d pz=Eigen::Map<const Cov3>(z.covariance.data()),pl=pose_covariance(l);
    if(!valid_covariance(pz)||!valid_covariance(pl)||Eigen::LLT<Eigen::Matrix3d>(pz).info()!=Eigen::Success)
        return {Status::invalid_measurement,{}};
    const double theta=std::remainder(*zy-*ly-*my,2.*std::acos(-1.));
    const Eigen::Matrix2d r=Eigen::Rotation2Dd(theta).toRotationMatrix();
    Eigen::Matrix2d j;j<<0.,-1.,1.,0.;
    const Eigen::Vector2d lp(l.odom_from_base.translation[0],l.odom_from_base.translation[1]);
    const Eigen::Vector2d mp(mount.translation[0],mount.translation[1]);
    const Eigen::Vector2d os=lp+Eigen::Rotation2Dd(*ly)*mp;
    const Eigen::Vector2d at=Eigen::Vector2d(z.map_from_sensor.translation[0],z.map_from_sensor.translation[1])-r*os;
    Eigen::Matrix3d jz=Eigen::Matrix3d::Identity(),jl=-Eigen::Matrix3d::Identity();
    jz.topRightCorner<2,1>()=-j*r*os;
    jl.topLeftCorner<2,2>()=-r;jl.topRightCorner<2,1>()=j*r*lp;
    // Unknown cross-correlation with the local trajectory: conservative
    // first-order covariance bound. This does not assume independent SLAM/VIO.
    Eigen::Matrix3d cov=2.*(jz*pz*jz.transpose()+jl*pl*jl.transpose());
    if(!at.allFinite()||!valid_covariance(cov)||Eigen::LLT<Eigen::Matrix3d>(cov).info()!=Eigen::Success)
        return {Status::numerical_failure,{}};
    GlobalAnchor a;a.stamp=z.stamp;a.timeline_epoch=z.timeline_epoch;a.map_frame=z.map_frame;
    a.odom_frame=l.odom_frame;a.base_frame=l.base_frame;a.observed_axes={true,true,true};
    a.map_from_odom=planar_transform({at.x(),at.y(),theta});a.covariance=array_covariance(cov);a.heading_stamp=z.stamp;
    return {Status::ok,std::move(a)};
}
GlobalAlignment::GlobalAlignment(std::unique_ptr<const IPlanarFilter> f,AlignmentOptions o):filter_(std::move(f)),options_(o){
    if(!filter_||!filter_->supports_dimension(3)||!filter_->supports_dimension(2)||o.max_anchor_age_ns<=0||o.max_anchor_age_ns>60000000000LL)
        throw std::invalid_argument("invalid global alignment options");
}
GlobalAlignment::~GlobalAlignment()=default;
Status GlobalAlignment::admit(const GlobalAnchor& candidate,const EvidenceId& id)const{
    if(!valid_stream(id))return Status::invalid_configuration;
    auto prior=watermarks_.find(id.stream);
    if(prior!=watermarks_.end()&&(id.epoch<prior->second.epoch||
       (id.epoch==prior->second.epoch&&id.sequence<=prior->second.sequence)))return Status::duplicate;
    if(prior==watermarks_.end()&&watermarks_.size()>=256)return Status::queue_overflow;
    if(anchor_){
        const auto& a=*anchor_;
        if(a.timeline_epoch!=candidate.timeline_epoch||a.map_frame!=candidate.map_frame||
           a.odom_frame!=candidate.odom_frame||a.base_frame!=candidate.base_frame)return Status::invalid_configuration;
        if(candidate.stamp<a.stamp)return Status::out_of_order;
    }
    return Status::ok;
}
Status GlobalAlignment::accept(GlobalAnchor candidate,const EvidenceId& id,GlobalCorrectionKind kind){
    watermarks_.insert_or_assign(id.stream,id);
    if(revision_!=std::numeric_limits<std::uint64_t>::max())++revision_;
    event_=GlobalCorrectionEvent{kind,revision_,candidate.timeline_epoch,candidate.stamp,
        anchor_?anchor_->map_from_odom:std::nullopt,candidate.map_from_odom};
    anchor_=std::move(candidate);return Status::ok;
}
Status GlobalAlignment::update(const GlobalPosterior& p,const LocalPoseSample& l,const GlobalSelectionOptions& o,
                               const EvidenceId& id,bool force){
    if(p.base_frame!=l.base_frame)return Status::invalid_configuration;
    if(p.stamp!=l.stamp||p.timeline_epoch!=l.timeline_epoch)return Status::history_unavailable;
    auto z=select_global_particle_pose(p,o,id);
    if(z.status!=Status::ok)return z.status;
    auto q=normalize_absolute_pose(*z.pose,l);
    if(q.status!=Status::ok)return q.status;
    if(!force&&anchor_&&anchor_->map_from_odom){
        const auto a=planar_vector(*anchor_->map_from_odom),b=planar_vector(*q.anchor->map_from_odom);
        if((a.head<2>()-b.head<2>()).norm()>o.max_correction_translation_m||
           std::abs(std::remainder(a[2]-b[2],2*std::acos(-1.)))>o.max_correction_yaw_rad)
            return Status::outlier;
    }
    return update_full(*z.pose,l,force);
}
Status GlobalAlignment::update(const AbsolutePlanarPose& z,const LocalPoseSample& l){return update_full(z,l,false);}
Status GlobalAlignment::relocalize(const AbsolutePlanarPose& z,const LocalPoseSample& l){return update_full(z,l,true);}
Status GlobalAlignment::update_full(const AbsolutePlanarPose& z,const LocalPoseSample& l,bool force){
    auto q=normalize_absolute_pose(z,l);if(q.status!=Status::ok)return q.status;
    auto candidate=std::move(*q.anchor);
    auto status=admit(candidate,z.evidence);if(status!=Status::ok)return status;
    bool filtered=false;
    if(!force&&anchor_&&anchor_->map_from_odom&&anchor_->covariance&&anchor_->heading_stamp&&
       static_cast<long double>(candidate.stamp)-*anchor_->heading_stamp<=options_.max_anchor_age_ns){
        const auto& a=*anchor_;
        filtered=true;
        // Fixed-weight covariance intersection in the local x/y/yaw chart:
        // inflate BOTH prior and candidate by 2, then delegate Gaussian
        // correction to the selected upstream filter. Identity observation
        // gives equal-weight CI, not an independence-assuming Kalman fusion.
        PlanarState x=PlanarState::Zero();x.head<3>()=planar_vector(*a.map_from_odom);
        PlanarCovariance p=PlanarCovariance::Identity();
        p.topLeftCorner<3,3>()=2.*Eigen::Map<const Cov3>(a.covariance->data());
        const Eigen::Vector3d value=planar_vector(*candidate.map_from_odom);
        Eigen::MatrixXd r=2.*Eigen::Map<const Cov3>(candidate.covariance->data());
        ObservationFunction observe=[value](const PlanarState& state)->std::optional<LinearizedObservation>{
            LinearizedObservation o;o.residual=value-state.head<3>();
            o.residual(2)=std::remainder(o.residual(2),2.*std::acos(-1.));
            o.jacobian=Eigen::MatrixXd::Zero(3,6);o.jacobian.leftCols(3).setIdentity();o.periodic_rows={2};return o;
        };
        auto status=filter_->correct(x,p,observe,r);if(status!=Status::ok)return status;
        Eigen::Matrix3d cov=p.topLeftCorner<3,3>();
        if(!x.allFinite()||!valid_covariance(cov)||Eigen::LLT<Eigen::Matrix3d>(cov).info()!=Eigen::Success)return Status::numerical_failure;
        x(2)=std::remainder(x(2),2.*std::acos(-1.));
        candidate.map_from_odom=planar_transform(x.head<3>());candidate.covariance=array_covariance(cov);
    }
    return accept(std::move(candidate),z.evidence,force?GlobalCorrectionKind::relocalized:
        filtered?GlobalCorrectionKind::filtered:GlobalCorrectionKind::initialized);
}
Status GlobalAlignment::update(const AbsolutePlanarPosition& z,const LocalPoseSample& l){
    if(z.stamp!=l.stamp||z.timeline_epoch!=l.timeline_epoch||!l.local_valid||l.trajectory_gap||l.interpolated||!l.covariance)
        return Status::history_unavailable;
    if(z.map_frame.empty()||z.sensor_frame.empty()||l.odom_frame.empty()||l.base_frame.empty()||
       l.odom_frame==l.base_frame||z.map_frame==l.odom_frame||z.map_frame==l.base_frame||
       z.map_frame==z.sensor_frame||z.sensor_frame==l.odom_frame)return Status::invalid_configuration;
    auto ly=planar_yaw(l.odom_from_base);
    if(!ly||!rotation(z.base_from_sensor))return Status::invalid_measurement;
    const Eigen::Vector2d zm(z.map_sensor_xy.data()),offset(z.base_from_sensor.translation.data());
    const Eigen::Matrix2d rz=Eigen::Map<const Eigen::Matrix<double,2,2,Eigen::RowMajor>>(z.covariance.data());
    const Eigen::Matrix3d pl=pose_covariance(l);
    if(!zm.allFinite()||!rz.allFinite()||!rz.isApprox(rz.transpose(),1e-10)||Eigen::LLT<Eigen::Matrix2d>(rz).info()!=Eigen::Success||!valid_covariance(pl))
        return Status::invalid_measurement;
    Eigen::Matrix2d j;j<<0.,-1.,1.,0.;
    const Eigen::Vector2d lever=Eigen::Rotation2Dd(*ly)*offset;
    const Eigen::Vector2d os=Eigen::Vector2d(l.odom_from_base.translation.data())+lever;
    Eigen::Matrix<double,2,3> g;g.leftCols(2).setIdentity();g.col(2)=j*lever;
    const Eigen::Matrix2d po=g*pl*g.transpose();
    if(!os.allFinite()||!po.allFinite())return Status::numerical_failure;
    GlobalPositionConstraint constraint;constraint.map_sensor_xy=z.map_sensor_xy;
    constraint.odom_sensor_xy={os.x(),os.y()};constraint.map_covariance=z.covariance;
    for(int i=0;i<2;++i)for(int k=0;k<2;++k)constraint.odom_covariance[i*2+k]=po(i,k);
    GlobalAnchor candidate;candidate.stamp=z.stamp;candidate.timeline_epoch=z.timeline_epoch;
    candidate.map_frame=z.map_frame;candidate.odom_frame=l.odom_frame;candidate.base_frame=l.base_frame;
    candidate.position_constraint=constraint;
    auto status=admit(candidate,z.evidence);if(status!=Status::ok)return status;
    if(anchor_&&anchor_->map_from_odom&&anchor_->covariance&&anchor_->heading_stamp&&
       static_cast<long double>(z.stamp)-*anchor_->heading_stamp<=options_.max_anchor_age_ns){
        // Conservative partial CI in the local linearization. Position alone
        // cannot refresh independent heading evidence; the yaw prior may grow.
        PlanarState x=PlanarState::Zero();x.head<3>()=planar_vector(*anchor_->map_from_odom);
        PlanarCovariance p=PlanarCovariance::Identity();
        p.topLeftCorner<3,3>()=2.*Eigen::Map<const Cov3>(anchor_->covariance->data());
        const Eigen::Matrix2d rot=Eigen::Rotation2Dd(x(2)).toRotationMatrix();
        Eigen::MatrixXd noise=4.*(rz+rot*po*rot.transpose()); // unknown local/fix correlation, then CI
        ObservationFunction observe=[zm,os,j](const PlanarState& state)->std::optional<LinearizedObservation>{
            const Eigen::Vector2d rotated=Eigen::Rotation2Dd(state(2))*os;
            LinearizedObservation o;o.residual=zm-state.head<2>()-rotated;
            o.jacobian=Eigen::MatrixXd::Zero(2,6);o.jacobian.leftCols(2).setIdentity();o.jacobian.col(2)=j*rotated;return o;
        };
        status=filter_->correct(x,p,observe,noise);if(status!=Status::ok)return status;
        Eigen::Matrix3d cov=p.topLeftCorner<3,3>();
        if(!x.allFinite()||!valid_covariance(cov)||Eigen::LLT<Eigen::Matrix3d>(cov).info()!=Eigen::Success)return Status::numerical_failure;
        candidate.map_from_odom=planar_transform(x.head<3>());candidate.covariance=array_covariance(cov);
        candidate.heading_stamp=anchor_->heading_stamp;candidate.observed_axes=anchor_->observed_axes;
    }
    return accept(std::move(candidate),z.evidence,GlobalCorrectionKind::position_only);
}
void GlobalAlignment::reset(Stamp stamp,std::uint64_t epoch,bool invalidated)noexcept{
    if(revision_!=std::numeric_limits<std::uint64_t>::max())++revision_;
    event_=GlobalCorrectionEvent{invalidated?GlobalCorrectionKind::local_history_invalidated:GlobalCorrectionKind::reset,
        revision_,epoch,stamp,anchor_?anchor_->map_from_odom:std::nullopt,{}};
    anchor_.reset(); // keep producer watermarks, even across clock reset
}
AnchorQuery GlobalAlignment::anchor_at(Stamp t,std::uint64_t epoch)const{
    if(!anchor_)return {};
    if(anchor_->timeline_epoch!=epoch||t<anchor_->stamp)return {Status::history_unavailable,{}};
    if(static_cast<long double>(t)-anchor_->stamp>options_.max_anchor_age_ns)return {Status::time_gap,{}};
    auto out=*anchor_;
    if(out.heading_stamp&&static_cast<long double>(t)-*out.heading_stamp>options_.max_anchor_age_ns){
        if(!out.position_constraint)return {Status::time_gap,{}};
        out.map_from_odom.reset();out.covariance.reset();out.observed_axes={};
    }
    return {Status::ok,std::move(out)};
}
GlobalPoseQuery GlobalAlignment::compose(const LocalPoseSample& l)const{
    auto a=anchor_at(l.stamp,l.timeline_epoch);if(a.status!=Status::ok)return {a.status,{}};
    return compose_global_pose(a.anchor,l);
}

}

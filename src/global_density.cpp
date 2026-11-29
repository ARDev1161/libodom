#include "odom/global_density.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <limits>

namespace odom {
namespace {
constexpr double pi=3.14159265358979323846;
using XY=std::array<double,2>;
using Row2=Eigen::Matrix<double,2,2,Eigen::RowMajor>;
bool finite_xy(const XY& x){return std::isfinite(x[0])&&std::isfinite(x[1]);}
Status grid_status(const PositionGridSpec& g){
    if(g.frame.empty()||g.subject_frame.empty()||g.frame==g.subject_frame||!g.width||!g.height||
       !finite_xy(g.origin)||!finite_xy(g.step)||g.step[0]<=0||g.step[1]<=0)return Status::invalid_configuration;
    if(g.width>max_position_grid_cells/g.height)return Status::queue_overflow;
    for(int i=0;i<2;++i){
        const auto n=i?g.height:g.width;
        const double end=g.origin[i]+double(n-1)*g.step[i];
        if(!std::isfinite(end)||(n>1&&end<=g.origin[i]))return Status::invalid_configuration;
    }
    return Status::ok;
}
bool same_grid(const PositionGridSpec& a,const PositionGridSpec& b){
    return a.stamp==b.stamp&&a.timeline_epoch==b.timeline_epoch&&a.frame==b.frame&&a.subject_frame==b.subject_frame&&
        a.origin==b.origin&&a.step==b.step&&a.width==b.width&&a.height==b.height;
}
Status matches(const PositionGridSpec& g,Stamp t,std::uint64_t e,const FrameId& frame,const FrameId& subject){
    if(auto s=grid_status(g);s!=Status::ok)return s;
    if(g.frame!=frame||g.subject_frame!=subject)return Status::invalid_configuration;
    return g.stamp==t&&g.timeline_epoch==e?Status::ok:Status::history_unavailable;
}
bool work_ok(const PositionGridSpec& g,std::size_t n){return n<=max_position_grid_work/(g.width*g.height);}
struct Kernel {
    Eigen::Vector2d mean;
    Eigen::Matrix2d lower;
    double amplitude{};
};
bool add_kernel(std::vector<Kernel>& out,double w,const XY& m,const std::array<double,4>& a){
    if(w==0)return true;
    const Eigen::Matrix2d p=Eigen::Map<const Row2>(a.data());
    if(!p.allFinite()||!p.isApprox(p.transpose(),1e-10))return false;
    Eigen::LLT<Eigen::Matrix2d> l(p);
    if(l.info()!=Eigen::Success)return false;
    const Eigen::Matrix2d lower=l.matrixL();
    const double denom=2*pi*lower(0,0)*lower(1,1);
    const double amplitude=w/denom;
    if(!std::isfinite(amplitude)||amplitude<=0)return false;
    out.push_back({Eigen::Vector2d(m[0],m[1]),lower,amplitude});return true;
}
PositionFieldQuery sample(PositionField f,const std::vector<Kernel>& k){
    const auto& g=f.grid;
    f.values.reserve(g.width*g.height);
    for(std::size_t y=0;y<g.height;++y)for(std::size_t x=0;x<g.width;++x){
        const Eigen::Vector2d p(g.origin[0]+x*g.step[0],g.origin[1]+y*g.step[1]);
        double v=0;
        for(const auto& a:k){
            const Eigen::Vector2d d=a.lower.triangularView<Eigen::Lower>().solve(p-a.mean);
            v+=a.amplitude*std::exp(-.5*d.squaredNorm());
        }
        if(!std::isfinite(v)||v<0)return {Status::numerical_failure,{}};
        f.values.push_back(v);
    }
    return {Status::ok,std::move(f)};
}
bool valid_kind(PositionFieldKind k){
    return k==PositionFieldKind::gaussian_posterior_density||k==PositionFieldKind::smoothed_particle_density||
        k==PositionFieldKind::source_belief_density||k==PositionFieldKind::radio_relative_likelihood||
        k==PositionFieldKind::reliability_support_score;
}
bool valid_values(const PositionField& f){
    return valid_kind(f.kind)&&f.values.size()==f.grid.width*f.grid.height&&
        std::all_of(f.values.begin(),f.values.end(),[](double v){return std::isfinite(v)&&v>=0;});
}
}
PositionFieldQuery sample_global_position_density(const GlobalPosterior& p,const PositionGridSpec& g,
                                                  std::optional<std::array<double,4>> bandwidth){
    if(auto s=matches(g,p.stamp,p.timeline_epoch,p.map_frame,p.base_frame);s!=Status::ok)return {s,{}};
    if(auto s=validate_global_posterior({p.stamp,p.timeline_epoch,p.map_frame,p.base_frame,max_global_hypotheses},p);s!=Status::ok)return {s,{}};
    if(!work_ok(g,p.hypotheses.size()))return {Status::queue_overflow,{}};
    const bool particles=p.kind==GlobalPosteriorKind::weighted_particles;
    if(particles!=bandwidth.has_value())return {Status::invalid_configuration,{}};
    std::vector<Kernel> k;k.reserve(p.hypotheses.size());
    for(const auto& h:p.hypotheses){
        std::array<double,4> cov{};
        if(particles)cov=*bandwidth;else{const auto& a=*h.covariance;cov={a[0],a[1],a[3],a[4]};}
        if(!add_kernel(k,h.weight,{h.map_pose[0],h.map_pose[1]},cov))return {Status::invalid_measurement,{}};
    }
    PositionField f;f.grid=g;f.kind=particles?PositionFieldKind::smoothed_particle_density:PositionFieldKind::gaussian_posterior_density;
    f.observed_xy={p.observed_axes[0],p.observed_axes[1]};f.kernel_covariance=bandwidth;
    return sample(std::move(f),k);
}
PositionFieldQuery sample_source_position_density(const SourceBelief& b,std::uint64_t e,const PositionGridSpec& g){
    if(auto s=matches(g,b.estimate_stamp,e,b.frame,b.subject_frame);s!=Status::ok)return {s,{}};
    if(!valid_source_belief(b))return {Status::invalid_measurement,{}};
    if(!work_ok(g,b.hypotheses.size()))return {Status::queue_overflow,{}};
    const auto ix=std::find(b.components.begin(),b.components.end(),ObservationComponent::position_x);
    const auto iy=std::find(b.components.begin(),b.components.end(),ObservationComponent::position_y);
    if(ix==b.components.end()||iy==b.components.end())return {Status::unsupported,{}};
    const std::size_t x=ix-b.components.begin(),y=iy-b.components.begin(),n=b.components.size();
    std::vector<Kernel> k;k.reserve(b.hypotheses.size());
    for(const auto& h:b.hypotheses){
        const auto& a=h.covariance;
        if(!add_kernel(k,h.weight,{h.mean[x],h.mean[y]},{a[x*n+x],a[x*n+y],a[y*n+x],a[y*n+y]}))
            return {Status::invalid_measurement,{}};
    }
    PositionField f;f.grid=g;f.kind=PositionFieldKind::source_belief_density;f.observed_xy={true,true};
    return sample(std::move(f),k);
}
PositionFieldQuery sample_radio_position_likelihood(const RadioFingerprintObservation& o,const PositionGridSpec& g,double yaw){
    if(auto s=matches(g,o.stamp,o.timeline_epoch,o.map_frame,o.base_frame);s!=Status::ok)return {s,{}};
    if(auto s=validate_radio_fingerprint(o);s!=Status::ok)return {s,{}};
    if(!std::isfinite(yaw)||yaw<-pi||yaw>=pi)return {Status::invalid_measurement,{}};
    if(!work_ok(g,o.regions.size()))return {Status::queue_overflow,{}};
    PositionField f;f.grid=g;f.kind=PositionFieldKind::radio_relative_likelihood;f.yaw_slice=yaw;
    f.values.reserve(g.width*g.height);
    for(std::size_t y=0;y<g.height;++y)for(std::size_t x=0;x<g.width;++x){
        auto q=evaluate_validated_radio_fingerprint(o,{g.origin[0]+x*g.step[0],g.origin[1]+y*g.step[1],yaw});
        if(q.status!=Status::ok||!q.log_likelihood)return {q.status,{}};
        f.values.push_back(std::exp(*q.log_likelihood));
    }
    return {Status::ok,std::move(f)};
}
PositionFieldQuery sample_position_support(const PositionGridSpec& g,const std::vector<PositionSupportInput>& inputs){
    if(auto s=grid_status(g);s!=Status::ok)return {s,{}};
    if(inputs.empty())return {Status::invalid_measurement,{}};
    if(inputs.size()>8)return {Status::queue_overflow,{}};
    PositionField f;f.grid=g;f.kind=PositionFieldKind::reliability_support_score;
    f.values.assign(g.width*g.height,0);
    for(const auto& i:inputs){
        if(!i.field||!std::isfinite(i.reliability)||i.reliability<0||i.reliability>1)return {Status::invalid_measurement,{}};
        const auto& a=*i.field;
        if(!same_grid(g,a.grid))return {Status::invalid_configuration,{}};
        if(!valid_values(a)||a.kind==PositionFieldKind::reliability_support_score)return {Status::invalid_measurement,{}};
        if(a.yaw_slice){
            if(f.yaw_slice&&*f.yaw_slice!=*a.yaw_slice)return {Status::invalid_configuration,{}};
            f.yaw_slice=a.yaw_slice;
        }
        const double peak=*std::max_element(a.values.begin(),a.values.end());
        if(i.reliability==0)continue;
        if(peak<=0)return {Status::numerical_failure,{}};
        for(std::size_t j=0;j<f.values.size();++j)f.values[j]+=i.reliability*(a.values[j]/peak);
    }
    return {Status::ok,std::move(f)};
}
PositionDiagnosticsQuery diagnose_position_field(const PositionField& f,std::size_t max_peaks){
    if(auto s=grid_status(f.grid);s!=Status::ok)return {s,{}};
    if(max_peaks>64)return {Status::queue_overflow,{}};
    if(!valid_values(f))return {Status::invalid_measurement,{}};
    const auto& g=f.grid;PositionFieldDiagnostics d;d.gradients.reserve(f.values.size());
    auto at=[&](std::size_t x,std::size_t y){return f.values[y*g.width+x];};
    for(std::size_t y=0;y<g.height;++y)for(std::size_t x=0;x<g.width;++x){
        const std::size_t l=x?x-1:x,r=std::min(x+1,g.width-1),b=y?y-1:y,t=std::min(y+1,g.height-1);
        XY v{r==l?0:(at(r,y)-at(l,y))/(double(r-l)*g.step[0]),
             t==b?0:(at(x,t)-at(x,b))/(double(t-b)*g.step[1])};
        if(!finite_xy(v))return {Status::numerical_failure,{}};
        d.gradients.push_back(v);
        const auto index=y*g.width+x;bool highest=true,strict=false;
        for(std::size_t yy=b;yy<=t;++yy)for(std::size_t xx=l;xx<=r;++xx){
            const auto other=yy*g.width+xx;if(other==index)continue;
            if(f.values[other]>f.values[index]||(f.values[other]==f.values[index]&&other<index))highest=false;
            if(f.values[other]<f.values[index])strict=true;
        }
        if(highest&&strict&&max_peaks)d.peak_indices.push_back(index);
    }
    std::sort(d.peak_indices.begin(),d.peak_indices.end(),[&](std::size_t a,std::size_t b){
        return f.values[a]==f.values[b]?a<b:f.values[a]>f.values[b];
    });
    if(d.peak_indices.size()>max_peaks)d.peak_indices.resize(max_peaks);
    return {Status::ok,std::move(d)};
}
}

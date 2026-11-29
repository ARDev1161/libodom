#include "odom/backends/mherb.hpp"
#include "odom/backends/mrpt.hpp"
#include "odom/backends/imm.hpp"
#include "odom/backends/linear.hpp"
#include "odom/backends/gtsam.hpp"
#include "odom/backends/ceres.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <iostream>
#include <random>
#include <stdexcept>
#ifdef __linux__
#include <sys/resource.h>
#include <sys/utsname.h>
#endif
using namespace odom;
using Clock=std::chrono::steady_clock;
struct TF final:ITransformProvider {
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}
};
void require(Status s){if(s!=Status::ok)throw std::runtime_error("comparison status "+std::to_string(static_cast<int>(s)));}
int main(int argc,char** argv){
    const bool dropout=argc==2&&std::string(argv[1])=="dropout";
    if(argc!=2||(!dropout&&std::string(argv[1])!="nominal"))return 2;
    BackendRegistry registry;PlanarOptions o;o.initial_pose_variance=.01;
    constexpr bool linear=ODOM_COMPARE_VARIANT==8;
#if ODOM_COMPARE_VARIANT==0
    require(register_mherb_ekf(registry,o));
#elif ODOM_COMPARE_VARIANT==1
    require(register_mherb_ukf(registry,o));
#elif ODOM_COMPARE_VARIANT==2
    require(register_mherb_sr_ekf(registry,o));
#elif ODOM_COMPARE_VARIANT==3
    require(register_mherb_sr_ukf(registry,o));
#elif ODOM_COMPARE_VARIANT==4
    require(register_cubature_ckf(registry,o));
#elif ODOM_COMPARE_VARIANT==5
    require(register_mrpt_ekf(registry,o));
#elif ODOM_COMPARE_VARIANT==6
    require(register_mrpt_iekf(registry,5,o));
#elif ODOM_COMPARE_VARIANT==7
    require(register_boxplus_imm(registry,{},o));
#elif ODOM_COMPARE_VARIANT==8
    require(register_linear_kf(registry,"base",o));
#elif ODOM_COMPARE_VARIANT==9
    GtsamWindowOptions w;w.lag_ns=200000000;require(register_gtsam_fixed_lag(registry,w,o));
#elif ODOM_COMPARE_VARIANT==10
    CeresWindowOptions w;w.lag_ns=200000000;require(register_ceres_fixed_lag(registry,w,o));
#else
#error Unrecognized comparison backend
#endif
    const auto backend=registry.available().at(0).id;
    Fusion f("base",registry.create(backend),std::make_shared<TF>());
    SourceConfig v{"velocity",linear?"reference_velocity_xy":"flow_xy","base","odom"},
        wcfg{"rate",linear?"reference_yaw_rate":"gyro_z","base","odom"},
        p{"position",linear?"reference_position_xy":"absolute_position_xy","base","odom"},
        h{"heading",linear?"reference_heading":"ahrs_yaw","base","odom"};
    require(f.configure_sources({v,wcfg,p,h}));
    const auto vh=*f.source("velocity"),wh=*f.source("rate"),ph=*f.source("position"),hh=*f.source("heading");
    constexpr unsigned warmup=20,count=200;
    constexpr double dt=.05,vx=.4,vy=.1;
    constexpr double pi=3.14159265358979323846;
    std::mt19937 rng(1729);std::normal_distribution<double> normal;
    std::vector<double> latencies;latencies.reserve(count);
    double pos_sq=0.,yaw_sq=0.,vel_sq=0.,rate_sq=0.,nees=0.;unsigned valid=0;
    std::clock_t cpu_start{};Clock::time_point wall_start;
    for(unsigned i=0;i<warmup+count;++i){
        if(i==warmup){cpu_start=std::clock();wall_start=Clock::now();}
        const auto begin=Clock::now();const Stamp stamp=i*50000000LL;
        const double x=vx*dt*i,y=vy*dt*i;
        // Draw all measurements even during dropout so nominal and dropout
        // have identical noise realizations. Reference and body truth coincide
        // only because this scenario deliberately has zero true heading.
        std::vector<double> vz{vx+.02*normal(rng),vy+.02*normal(rng)};
        const double wz=.01*normal(rng);
        std::vector<double> pz{x+.05*normal(rng),y+.05*normal(rng)};
        const double hz=.025*normal(rng);
        if(!(dropout&&i>=warmup&&(i-warmup)%20<3)){
            require(f.submit({vh,stamp,{},i,vz,{.0004,0.,0.,.0004}}));
            require(f.submit({wh,stamp,{},i,{wz},{.0001}}));
        }
        require(f.submit({ph,stamp,{},i,pz,{.0025,0.,0.,.0025}}));
        require(f.submit({hh,stamp,{},i,{hz},{.000625}}));
        auto e=f.snapshot();
        if(i<warmup)continue;
        latencies.push_back(std::chrono::duration<double,std::micro>(Clock::now()-begin).count());
        if(e.stamp!=stamp||!e.pose_covariance||!e.twist_covariance||e.trajectory_gap)
            throw std::runtime_error("missing expected continuous posterior");
        if(e.local_valid)++valid;
        const auto& q=e.odom_from_base.rotation_xyzw;
        const double yaw=std::remainder(2.*std::atan2(q[2],q[3]),2.*pi);
        Eigen::Vector3d error(e.odom_from_base.translation[0]-x,e.odom_from_base.translation[1]-y,yaw);
        pos_sq+=error.head<2>().squaredNorm();yaw_sq+=yaw*yaw;
        vel_sq+=std::pow(e.body_twist[0]-vx,2)+std::pow(e.body_twist[1]-vy,2);
        rate_sq+=std::pow(e.body_twist[5],2);
        Eigen::Matrix3d cov;const int axes[]={0,1,5};
        for(int a=0;a<3;++a)for(int b=0;b<3;++b)cov(a,b)=(*e.pose_covariance)[6*axes[a]+axes[b]];
        Eigen::LLT<Eigen::Matrix3d> root(cov);
        if(!error.allFinite()||!cov.allFinite()||!cov.isApprox(cov.transpose(),1e-9)||root.info()!=Eigen::Success)
            throw std::runtime_error("invalid pose marginal");
        nees+=error.dot(root.solve(error));
    }
    const auto cpu_end=std::clock();
    const double cpu=cpu_start==std::clock_t(-1)||cpu_end==std::clock_t(-1)?-1.:double(cpu_end-cpu_start)/CLOCKS_PER_SEC;
    const double wall=std::chrono::duration<double>(Clock::now()-wall_start).count();
    std::sort(latencies.begin(),latencies.end());
    auto percentile=[&](double p){return latencies[static_cast<std::size_t>(std::ceil(p*count))-1];};
    long rss=-1;
#ifdef __linux__
    rusage usage{};if(getrusage(RUSAGE_SELF,&usage)==0)rss=usage.ru_maxrss;
    utsname machine{};if(uname(&machine)==0)std::cout<<"machine="<<machine.machine<<" ";
#endif
    if(!std::isfinite(pos_sq+yaw_sq+vel_sq+rate_sq+nees)||valid!=count)
        throw std::runtime_error("invalid comparison result or lost motion validity");
    std::cout<<"ODOM_COMPARE backend="<<backend<<" profile="<<(dropout?"dropout":"nominal")
        <<" layout="<<(linear?"reference":"body")<<" groups="<<count<<" hz=20 seed=1729"
        <<" position_rmse_m="<<std::sqrt(pos_sq/count)<<" yaw_rmse_rad="<<std::sqrt(yaw_sq/count)
        <<" velocity_rmse_mps="<<std::sqrt(vel_sq/count)<<" yaw_rate_rmse_radps="<<std::sqrt(rate_sq/count)
        <<" mean_pose_nees_3d="<<nees/count<<" valid_fraction="<<double(valid)/count
        <<" cpu_ms_per_sim_s="<<(cpu<0.?-1.:1000.*cpu/(count*dt))<<" wall_s="<<wall
        <<" p95_group_us="<<percentile(.95)<<" p99_group_us="<<percentile(.99)<<" peak_rss_kib="<<rss<<"\n";
}

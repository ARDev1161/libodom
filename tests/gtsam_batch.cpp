#include "odom/backends/gtsam.hpp"
#include "odom/metric_motion.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace odom;
void checked(bool b,int line){if(!b)throw std::runtime_error("batch line "+std::to_string(line));}
#define check(x) checked((x),__LINE__)
int main(){
    GtsamBatchInput in;in.initial_covariance=PlanarCovariance::Identity()*.001;
    in.initial_state(3)=.6;
    SourceConfig vel{"v","wheel_planar_twist","base","odom"},pos{"p","absolute_position_xy","base","odom"},
        rel{"r",relative_pose_model,"base","odom"};
    for(unsigned i=0;i<=30;++i){
        Stamp t=i*20000000LL;
        in.observations.push_back({{{"v",1},t,{},i,{.6,0.,0.},{.001,0.,0.,0.,.001,0.,0.,0.,.001}},vel,{}});
    }
    in.observations.push_back({{{"p",1},600000000,{},0,{.36,0.},{.00001,0.,0.,.00001}},pos,{}});
    in.observations.push_back({{{"r",1},600000000,0,0,{.36,0.,0.},{.0001,0.,0.,0.,.0001,0.,0.,0.,.0001}},rel,{},Transform{}});
    auto ref=optimize_gtsam_batch(in);
    check(ref.status==Status::ok&&ref.states.size()==31&&ref.final_error<1e-8);
    check(ref.states.front().stamp==0&&ref.states.back().stamp==600000000);
    for(const auto& s:ref.states)check(s.covariance&&std::abs(s.state(0)-.6*double(s.stamp)*1e-9)<1e-7);
    // Offset the last position and require a retrospective change at the start,
    // lower uncertainty and lower objective than the initial seed.
    in.observations[in.observations.size()-2].measurement.value[0]=.4;
    auto result=optimize_gtsam_batch(in);
    check(result.status==Status::ok&&result.final_error<result.initial_error&&result.states.size()==31);
    check(result.states.back().state(0)>.36&&result.states.front().state(0)>1e-5);
    check(result.states.back().covariance->operator()(0,0)<.000011);
    std::reverse(in.observations.begin(),in.observations.end());
    auto reordered=optimize_gtsam_batch(in);
    check(reordered.status==Status::ok);
    for(std::size_t i=0;i<result.states.size();++i)check((result.states[i].state-reordered.states[i].state).norm()<1e-10);
    GtsamBatchOptions o;o.marginal_covariances=false;
    auto no_cov=optimize_gtsam_batch(in,o);
    check(no_cov.status==Status::ok&&!no_cov.states.back().covariance);
    auto bad=in;bad.observations.push_back(bad.observations.front());
    check(optimize_gtsam_batch(bad).status==Status::duplicate);
    o.max_nodes=5;auto capped=optimize_gtsam_batch(in,o);
    check(capped.status==Status::queue_overflow&&capped.states.empty());
    std::cout<<"GTSAM_BATCH full trajectory, retrospective correction, covariance, ordering and bounds passed\n";
}

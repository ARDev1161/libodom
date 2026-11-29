#include "odom/fusion.hpp"
#include <stdexcept>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("temporal scenario failure");}
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}
};
struct Backend final:IEstimatorBackend{
    Estimate e;
    bool supports(const SourceConfig&)const override{return true;}
    Status update(const ResolvedMeasurement& m)override{e.stamp=m.measurement.stamp;e.body_twist[0]=m.measurement.value[0];return Status::ok;}
    Status advance(Stamp t)override{e.stamp=t;return Status::ok;}
    Estimate snapshot()const override{return e;}
};
// Admission-only fixture: native late dispatch and identity ordering, not
// a graph optimizer. No rewind/checkpoint methods are implemented.
struct Native final:IEstimatorBackend{
    Estimate e;unsigned late_count{};
    bool supports(const SourceConfig&)const override{return true;}
    TemporalCapabilities temporal_capabilities()const noexcept override{return {false,true,false};}
    Status update(const ResolvedMeasurement& m)override{e.stamp=m.measurement.stamp;return Status::ok;}
    UpdateReport update_late_report(const ResolvedMeasurement& m)override{
        if(m.measurement.value[0]<0.)return {Status::invalid_measurement,{}};
        ++late_count;e.body_twist[0]=late_count;return {Status::ok,{}};
    }
    Status advance(Stamp t)override{e.stamp=t;return Status::ok;}
    Estimate snapshot()const override{return e;}
};
void native_late(){
    Fusion f("base",std::make_unique<Native>(),std::make_shared<TF>());
    SourceConfig c{"a","test","base","odom"};
    check(f.add_source(c)==Status::ok);
    check(f.configure_temporal({TemporalPolicy::fixed_lag,4,0,30})==Status::ok);
    auto send=[&](Stamp t,unsigned n,double value=1.){return f.submit({*f.source("a"),t,{},n,{value},{.1}});};
    check(send(10,0)==Status::ok&&send(30,2)==Status::ok);
    check(send(20,1)==Status::ok&&f.snapshot().stamp==30&&f.snapshot().body_twist[0]==1.);
    check(send(21,1)==Status::duplicate);
    check(send(19,3)==Status::out_of_order);
    check(send(40,4)==Status::ok);
    check(send(35,3,-1.)==Status::invalid_measurement&&f.snapshot().body_twist[0]==1.);
    check(send(35,3)==Status::ok&&f.snapshot().stamp==40&&f.snapshot().body_twist[0]==2.);
    check(f.replay_history_size()<=4);
    check(f.advance(80)==Status::ok&&f.replay_history_size()==0);
    check(send(35,3)==Status::history_unavailable);
    check(f.reset_source("a")==Status::ok);
    check(send(75,0)==Status::history_unavailable);
    check(send(81,0)==Status::ok);
}
int main(){
    native_late();
    Fusion f("base",std::make_unique<Backend>(),std::make_shared<TF>());
    SourceConfig a{"a","test","base","odom"},b{"b","test","base","odom"};
    a.freshness_timeout_ns=10;
    check(f.configure_sources({a,b})==Status::ok);
    auto ha=*f.source("a"),hb=*f.source("b");
    check(f.configure_temporal({TemporalPolicy::rewind_and_replay,4,10})==Status::unsupported);
    check(f.configure_temporal({TemporalPolicy::fixed_lag,4,10})==Status::unsupported);
    check(f.configure_temporal({TemporalPolicy::reorder,4,10})==Status::ok);
    check(f.ingest({hb,20,{},1,{2.},{.1},21})==Status::queued);
    check(f.ingest({ha,20,{},1,{1.},{.1},22})==Status::queued);
    check(f.ingest({ha,10,{},0,{0.},{.1},23})==Status::queued);
    check(f.ingest({ha,12,{},0,{0.},{.1},24})==Status::duplicate);
    check(f.ingest({hb,30,{},2,{3.},{.1},25})==Status::queued);
    check(f.ingest({hb,31,{},3,{4.},{.1},26})==Status::queue_overflow);
    check(f.reset_timeline(ResetMode::preserve_local_pose)==Status::unsupported&&f.pending_measurements()==4&&f.timeline_epoch()==0);
    check(f.advance(40)==Status::pending_measurements);
    check(f.submit({ha,40,{},2,{4.},{.1}})==Status::pending_measurements);
    auto d=f.flush_ready();check(d.outcomes.size()==3);
    check(d.outcomes[0].stamp==10&&d.outcomes[1].source.id=="a"&&d.outcomes[2].source.id=="b");
    for(auto& x:d.outcomes)check(x.status==Status::ok);
    check(f.snapshot().stamp==20&&f.pending_measurements()==1);
    check(f.ingest({ha,20,{},2,{1.},{.1},25})==Status::out_of_order);
    auto diag=f.diagnostics_at(25);
    check(diag[0].freshness==Freshness::fresh&&diag[0].last_received_stamp==20&&diag[0].last_arrival_stamp==25);
    check(diag[1].acquisition_after_arrival==2);
    check(f.diagnostics_at(31)[0].freshness==Freshness::stale);
    check(f.diagnostics_at(19)[0].freshness==Freshness::future_stamp);
    check(f.ingest({ha,29,{},2,{4.},{.1},24})==Status::queued);
    check(f.diagnostics_at(30)[0].arrival_clock_regressions==1);
    check(f.reset_source("a")==Status::ok&&f.pending_measurements()==1);
    check(f.diagnostics_at(30)[0].queued_discarded==1);
    check(f.diagnostics_at(30)[0].freshness==Freshness::unknown);
    d=f.flush_until(30);check(d.outcomes.size()==1&&d.outcomes[0].status==Status::ok);
    check(f.snapshot().stamp==30&&f.pending_measurements()==0);
    check(f.configure_temporal({TemporalPolicy::reject_late,4,10})==Status::ok);
    check(f.ingest({*f.source("a"),29,{},0,{1.},{.1},31})==Status::out_of_order);
    check(f.ingest({*f.source("a"),31,{},0,{1.},{.1},32})==Status::ok);
}

#include "odom/processors/lidar_evidence.hpp"
#include "odom/fusion.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("LiDAR numerical evidence regression");}
double metric(const ProcessedSample& p,const std::string& id){
    for(const auto& e:p.evidence)if(e.metric==id)return std::get<double>(e.value);
    throw std::runtime_error("missing metric");
}
struct TF final:ITransformProvider{std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}};
struct Backend final:IEstimatorBackend{
    Estimate e;bool supports(const SourceConfig&)const override{return true;}
    Status update(const ResolvedMeasurement& m)override{e.stamp=m.measurement.stamp;return Status::ok;}
    Status advance(Stamp t)override{e.stamp=t;return Status::ok;}
    Estimate snapshot()const override{return e;}
};
struct Source final:IDataSource{
    SourceSink sink;Status start(SourceHandle,SourceSink cb)override{sink=std::move(cb);return Status::ok;}
    void stop()noexcept override{}
};
int main(){
    const double pi=std::acos(-1.),inf=std::numeric_limits<double>::infinity(),nan=std::numeric_limits<double>::quiet_NaN();
    auto p=make_lidar_evidence_processor({8,100});
    NumericSample s{{"lidar",1},10,{},3,lidar_scan_schema,{0.,pi/4.,.1,10.,inf,1.,2.,nan,12.,3.,4.,.01},{}};
    auto out=p->process(s);check(out&&!out->observation&&out->evidence.size()==5);
    check(metric(*out,"lidar.finite_fraction")==.75&&metric(*out,"lidar.valid_fraction")==.5);
    check(std::abs(metric(*out,"lidar.valid_angular_coverage")-pi)<1e-10);
    check(std::abs(metric(*out,"lidar.max_invalid_run")-pi/2.)<1e-10);
    auto schema=lidar_evidence_schema(100);check(valid_health_policy(schema));
    for(std::size_t i=0;i<out->evidence.size();++i)check(matches_schema(out->evidence[i],schema.schemas[i]));
    auto bad=s;bad.value[1]=0.;check(!p->process(bad));bad=s;bad.value.push_back(1.);check(!p->process(bad));
    bad=s;bad.value[1]=1.;check(!p->process(bad));bad=s;bad.value[3]=nan;check(!p->process(bad));
    bad=s;for(std::size_t i=4;i<bad.value.size();++i)bad.value[i]=inf;
    auto zero=p->process(bad);check(zero&&metric(*zero,"lidar.valid_fraction")==0.&&metric(*zero,"lidar.max_invalid_run")>6.28);
    Fusion f("base",std::make_unique<Backend>(),std::make_shared<TF>());
    SourceConfig c{"lidar","lidar_twist_se2","scan","odom"};c.health_policy=std::make_shared<SourceHealthPolicy>(schema);
    check(f.add_source(c)==Status::ok);
    auto src=std::make_unique<Source>();auto* live=src.get();
    check(f.attach_source("lidar",std::move(src),8,std::move(p))==Status::ok);
    s.source=*f.source("lidar");check(live->sink(s)==Status::ok);
    check(live->sink(Measurement{s.source,s.stamp,{},s.sequence,{.1,.2,0.},{.1,0.,0.,0.,.1,0.,0.,0.,.1}})==Status::ok);
    auto d=f.drain_source("lidar");check(d.events.size()==2&&d.events[0].evidence_status.size()==5&&!d.events[0].observation);
    for(auto status:d.events[0].evidence_status)check(status==Status::ok);
    check(d.events[1].status==Status::ok&&f.diagnostics()[0].evidence_accepted==5&&f.diagnostics()[0].accepted==1);
    for(auto e:f.evidence_at("lidar",10))check(e.state==EvidenceState::valid);
}

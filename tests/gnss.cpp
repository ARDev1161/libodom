#include "odom/processors/gnss.hpp"
#include "odom/fusion.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("GNSS fix processor regression");}
struct TF final:ITransformProvider{std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}};
struct Backend final:IEstimatorBackend{
    Estimate e;bool supports(const SourceConfig&)const override{return true;}
    Status update(const ResolvedMeasurement& m)override{
        e.stamp=m.measurement.stamp;e.odom_from_base.translation[0]=m.measurement.value[0];return Status::ok;
    }
    Status advance(Stamp t)override{e.stamp=t;return Status::ok;}
    Estimate snapshot()const override{return e;}
};
struct Source final:IDataSource{
    SourceSink sink;Status start(SourceHandle,SourceSink cb)override{sink=std::move(cb);return Status::ok;}
    void stop()noexcept override{}
};
int main(){
    auto p=make_gnss_processor({{0.,0.,0.}});
    NumericSample s{{"gps",1},10,{},3,gnss_fix_schema,{0.,.001,0.,0.,12.,.9},{4.,.5,0.,.5,9.,0.,0.,0.,16.},12};
    auto fix=p->process(s);check(fix&&fix->observation&&fix->evidence.size()==3);
    const auto& m=*fix->observation;check(std::abs(m.value[0]-111.319490787)<1e-5&&std::abs(m.value[1])<1e-10);
    check(std::abs(m.covariance[0]-4.)<1e-7&&std::abs(m.covariance[1]-.5)<1e-7&&std::abs(m.covariance[3]-9.)<1e-7);
    check(m.source.id==s.source.id&&m.sequence==s.sequence&&m.arrival_stamp==s.arrival_stamp);
    auto schema=gnss_evidence_schema();check(valid_health_policy(schema));
    for(std::size_t i=0;i<fix->evidence.size();++i)check(matches_schema(fix->evidence[i],schema.schemas[i]));
    const double nan=std::numeric_limits<double>::quiet_NaN();
    auto bad=s;bad.value={nan,nan,nan,-1.,nan,nan};bad.covariance.clear();
    auto lost=p->process(bad);check(lost&&!lost->observation&&lost->evidence.size()==1);
    check(std::get<std::string>(lost->evidence[0].value)=="no_fix");
    bad=s;bad.covariance.clear();auto unknown=p->process(bad);check(unknown&&!unknown->observation);
    bad=s;bad.covariance[0]=-1.;check(!p->process(bad));
    bad=s;bad.value[0]=91.;check(!p->process(bad));
    bad=s;bad.value[1]=20.;check(!p->process(bad));
    bad=s;bad.value[4]=2.5;check(!p->process(bad));
    bad=s;bad.start_stamp=0;check(!p->process(bad));
    auto wrap=make_gnss_processor({{0.,179.999,0.}});
    bad=s;bad.value[1]=-179.999;
    auto crossing=wrap->process(bad);check(crossing&&crossing->observation&&std::abs(crossing->observation->value[0]-222.63898154)<1e-5);
    auto north=make_gnss_processor({{0.,0.,0.}});
    bad=s;bad.value[0]=.001;bad.value[1]=0.;
    auto n=north->process(bad);check(n&&n->observation&&std::abs(n->observation->value[1]-110.57427582)<1e-5);
    Fusion f("base",std::make_unique<Backend>(),std::make_shared<TF>());
    SourceConfig c{"gps","absolute_position_xy","antenna","odom"};c.health_policy=std::make_shared<SourceHealthPolicy>(schema);
    check(f.add_source(c)==Status::ok);auto src=std::make_unique<Source>();auto* live=src.get();
    check(f.attach_source("gps",std::move(src),8,std::move(p))==Status::ok);
    s.source=*f.source("gps");check(live->sink(s)==Status::ok);
    auto d=f.drain_source("gps");check(d.events.size()==1&&d.events[0].status==Status::ok&&d.events[0].observation&&d.events[0].evidence_status.size()==3);
    for(auto status:d.events[0].evidence_status)check(status==Status::ok);
    check(f.diagnostics()[0].accepted==1&&std::abs(f.snapshot().odom_from_base.translation[0]-111.319490787)<1e-5);
    s.sequence++;s.stamp++;s.value={nan,nan,nan,-1.};s.covariance.clear();check(live->sink(s)==Status::ok);
    d=f.drain_source("gps");check(d.events.size()==1&&!d.events[0].observation&&f.diagnostics()[0].accepted==1);
}

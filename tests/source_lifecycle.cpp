#include "odom/fusion.hpp"
#include <stdexcept>
#include <thread>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("source lifecycle regression");}
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}
};
struct Backend final:IEstimatorBackend{
    Estimate e;
    bool supports(const SourceConfig& c)const override{return c.model=="test";}
    Status update(const ResolvedMeasurement& m)override{e.stamp=m.measurement.stamp;e.body_twist[0]=m.measurement.value.at(0);return Status::ok;}
    Status advance(Stamp t)override{e.stamp=t;return Status::ok;}
    Estimate snapshot()const override{return e;}
};
struct State{SourceHandle h;SourceSink sink;int stops{};};
struct MemorySource final:IDataSource{
    std::shared_ptr<State> state;bool fail;
    MemorySource(std::shared_ptr<State> s,bool f=false):state(std::move(s)),fail(f){}
    Status start(SourceHandle h,SourceSink cb)override{state->h=h;state->sink=std::move(cb);return fail?Status::unsupported:Status::ok;}
    void stop()noexcept override{++state->stops;}
};
struct Scale final:ISourceProcessor{
    std::optional<ProcessedSample> process(const NumericSample& n)override{
        if(n.schema!="test.rate"||n.value.size()!=1||n.covariance.size()!=1)return std::nullopt;
        ProcessedSample p;
        p.observation=Measurement{n.source,n.stamp,n.start_stamp,n.sequence,{n.value[0]*2},{n.covariance[0]*4}};
        QualityEvidence q;q.source=n.source;q.stamp=n.stamp;q.sequence=n.sequence;q.producer="scale";q.metric="test.valid";q.unit="1";q.value=true;p.evidence.push_back(q);
        return p;
    }
    void reset()noexcept override{}
};
int main(){
    Fusion f("base",std::make_unique<Backend>(),std::make_shared<TF>());
    SourceConfig c{"s","test","base","odom"};check(f.add_source(c)==Status::ok);
    auto failed=std::make_shared<State>();
    check(f.attach_source("s",std::make_unique<MemorySource>(failed,true),2)==Status::unsupported);
    check(failed->stops==1&&failed->sink(Measurement{failed->h,1,{},0,{1.},{.1}})==Status::stale_generation);
    auto a=std::make_shared<State>();check(f.attach_source("s",std::make_unique<MemorySource>(a),2,std::make_unique<Scale>())==Status::ok);
    std::thread producer([&]{
        check(a->sink(NumericSample{a->h,10,{},0,"test.rate",{.5},{.01}})==Status::ok);
        QualityEvidence q;q.source=a->h;q.stamp=10;q.metric="test.context";q.producer="memory";q.unit="1";q.value=2.;
        check(a->sink(q)==Status::ok);
        check(a->sink(Measurement{a->h,11,{},1,{2.},{.1}})==Status::queue_overflow);
    });producer.join();
    check(f.snapshot().stamp==0);
    auto batch=f.drain_source("s",1);
    check(batch.status==Status::ok&&batch.events.size()==1&&batch.events[0].status==Status::ok&&batch.events[0].evidence.size()==1);
    check(f.snapshot().stamp==10&&f.snapshot().body_twist[0]==1.);
    batch=f.drain_source("s",1);check(batch.events.size()==1&&batch.events[0].evidence.size()==1&&!batch.events[0].observation);
    check(a->sink(Measurement{a->h,12,{},1,{3.},{.1}})==Status::ok);
    auto invalid=c;invalid.noise_scale=0.;check(f.configure_sources({invalid})==Status::invalid_configuration&&a->stops==0);
    check(f.configure_sources({c})==Status::ok&&a->stops==0);
    check(f.reset_source("s")==Status::ok&&a->stops==1);
    check(f.drain_source("s").status==Status::disabled);
    check(a->sink(Measurement{a->h,13,{},2,{4.},{.1}})==Status::stale_generation);
    check(f.snapshot().stamp==10);
    auto b=std::make_shared<State>();check(f.attach_source("s",std::make_unique<MemorySource>(b))==Status::ok);
    check(b->h.generation!=a->h.generation);
    check(b->sink(Measurement{a->h,13,{},0,{4.},{.1}})==Status::stale_generation);
    check(b->sink(Measurement{b->h,13,{},0,{4.},{.1}})==Status::ok);
    batch=f.drain_source("s");check(batch.events.size()==1&&batch.events[0].status==Status::ok&&f.snapshot().stamp==13);
    check(f.set_enabled("s",false)==Status::ok&&b->stops==1);
    check(b->sink(Measurement{b->h,14,{},1,{5.},{.1}})==Status::stale_generation);
}

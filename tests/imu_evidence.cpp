#include "odom/processors/imu_evidence.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("IMU evidence regression");}
const QualityEvidence* find(const ProcessedSample& p,const char* id){for(const auto& e:p.evidence)if(e.metric==id)return &e;return nullptr;}
struct Source final:IDataSource{
    SourceSink sink;Status start(SourceHandle,SourceSink cb)override{sink=std::move(cb);return Status::ok;}
    void stop()noexcept override{}
};
int main(){
    ImuEvidenceOptions o;o.window_samples=4;o.min_samples=4;o.gyro_full_scale_rad_s=2.;o.accel_full_scale_m_s2=20.;
    auto p=make_imu_evidence_processor(o);NumericSample s{{"imu",1},0,{},0,imu_sample_schema,{0.,0.,0.,0.,0.,9.81,30.},{}};
    auto z=p->process(s);check(z&&!z->observation&&!find(*z,"imu.gyro_variance"));
    check(!p->process(s));for(int i=1;i<4;++i){s.stamp+=10000000;s.sequence++;z=p->process(s);check(bool(z));}
    check(std::get<double>(find(*z,"imu.gyro_variance")->value)==0.);
    check(std::get<double>(find(*z,"imu.accel_variance")->value)==0.);
    s.stamp+=10000000;s.sequence++;s.value[0]=2.;s.value[3]=4.;z=p->process(s);
    check(std::get<bool>(find(*z,"imu.gyro_saturated")->value));
    check(std::abs(std::get<double>(find(*z,"imu.gyro_variance")->value)-1.)<1e-12);
    check(std::abs(std::get<double>(find(*z,"imu.accel_variance")->value)-4.)<1e-12);
    auto schema=imu_evidence_schema();check(valid_health_policy(schema));
    for(const auto& e:z->evidence){bool found=false;for(const auto& m:schema.schemas)found|=matches_schema(e,m);check(found);}
    s.stamp+=200000000;s.sequence++;z=p->process(s);
    check(z&&std::get<bool>(find(*z,"imu.sample_gap")->value)&&!find(*z,"imu.accel_variance"));
    p->reset();s.source.generation=2;s.stamp=0;s.sequence=0;z=p->process(s);check(bool(z));
    p=make_imu_evidence_processor();s.value[6]=std::numeric_limits<double>::quiet_NaN();
    z=p->process(s);check(z&&!find(*z,"imu.temperature")&&!find(*z,"imu.gyro_saturated"));
    auto source=std::make_unique<Source>();auto* live=source.get();
    SensorInstance instance(s.source,std::move(source),4,make_imu_evidence_processor(o));
    check(instance.start()==Status::ok&&live->sink(s)==Status::ok);
    auto batch=instance.drain(4);check(batch.events.size()==1&&batch.events[0].status==Status::ok&&!batch.events[0].observation);
    check(batch.events[0].evidence.size()==4);instance.stop();
}

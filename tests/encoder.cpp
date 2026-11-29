#include "odom/processors/encoder.hpp"
#include "odom/planar_estimator.hpp"
#include <cmath>
#include <stdexcept>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("encoder processor regression");}
std::string status(const ProcessedSample& p){for(const auto& e:p.evidence)if(e.metric=="wheel.status")return std::get<std::string>(e.value);throw std::runtime_error("missing status");}
int main(){
    EncoderOptions o;o.radius_m={.1,.2};o.track_m=.5;
    auto p=make_encoder_processor(o);
    NumericSample s{{"w",1},100,{},0,wheel_rate_schema,{2.,3.},{1.,.2,.2,2.}};
    auto z=p->process(s);check(z&&z->observation&&status(*z)=="valid");
    check(std::abs(z->observation->value[0]-.4)<1e-12&&std::abs(z->observation->value[1]-.8)<1e-12);
    check(std::abs(z->observation->covariance[0]-.0245)<1e-12);
    check(!p->process(s));s.stamp++;s.sequence++;s.value[0]=100.;z=p->process(s);check(z&&!z->observation&&status(*z)=="implausible_rate");
    p->reset();o.radius_m={.1,.1};o.tick_modulus=4096;o.ticks_per_revolution={4096,4096};
    o.approximate_interval_rate=true;o.interval_rate_variance=.001;p=make_encoder_processor(o);
    s={{"w",1},0,{},0,wheel_ticks_schema,{4090.,10.},{1.,0.,0.,1.}};
    z=p->process(s);check(z&&!z->observation&&status(*z)=="baseline");
    s.stamp=10000000;s.sequence++;s.value={2.,18.};z=p->process(s);
    check(z&&z->observation&&std::abs(z->observation->value[0]-.1*8.*2.*std::acos(-1.)/4096./.01)<1e-12);
    check(std::abs(z->observation->value[1])<1e-12);
    s.stamp+=10000000;s.sequence++;z=p->process(s);check(z&&!z->observation&&status(*z)=="baseline");
    s.stamp+=200000000;s.sequence++;z=p->process(s);check(z&&!z->observation&&status(*z)=="gap");
    p->reset();s.source.generation=2;s.schema=wheel_angle_schema;s.stamp=0;s.sequence=0;s.value={0.,0.};
    z=p->process(s);check(z&&!z->observation);
    s.stamp=10000000;s.sequence++;s.value={.1,.2};z=p->process(s);
    check(z&&z->observation&&std::abs(z->observation->value[0]-1.5)<1e-12);
    auto schema=encoder_evidence_schema();check(valid_health_policy(schema));
    for(const auto& e:z->evidence){bool found=false;for(const auto& m:schema.schemas)found|=matches_schema(e,m);check(found);}
    o.wheels=1;o.approximate_interval_rate=false;p=make_encoder_processor(o);
    s={{"one",1},0,{},0,wheel_rate_schema,{5.},{.04}};z=p->process(s);
    check(z&&z->observation&&z->observation->value.size()==1&&std::abs(z->observation->value[0]-.5)<1e-12);
    auto models=default_planar_models();auto model=models.at("wheel_linear_speed");
    ResolvedMeasurement m{*z->observation,{"one","wheel_linear_speed","wheel","odom"},{}};
    m.base_from_sensor.translation={0.,.2,0.};PlanarState x=PlanarState::Zero();x(3)=.6;x(5)=.5;
    auto lin=linearize_observation(model,m,x);check(lin&&std::abs(lin->residual(0))<1e-12);
    check(std::abs(lin->jacobian(0,5)+.2)<1e-12);
    p->reset();s.schema=wheel_angle_schema;z=p->process(s);check(z&&!z->observation);
    s.stamp=10000000;s.sequence++;s.value={5.1};z=p->process(s);check(z&&!z->observation&&status(*z)=="interval_only");
    o.approximate_interval_rate=true;o.interval_rate_variance=.01;o.angle_period_rad=1.;p=make_encoder_processor(o);
    s.value={.1};z=p->process(s);check(z&&!z->observation);
    s.stamp+=20000000;s.sequence++;s.value={.2};z=p->process(s);check(z&&!z->observation&&status(*z)=="ambiguous_wrap");
}

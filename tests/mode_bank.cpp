#include "odom/planar_estimator.hpp"
#include <cmath>
#include <stdexcept>
using namespace odom;
void checked(bool b,int line){if(!b)throw std::runtime_error("mode bank contract line "+std::to_string(line));}
#define check(x) checked((x),__LINE__)
struct State final:IPlanarFilterState{
    int steps;bool measured,malformed;
    State(int n,bool m,bool bad=false):steps(n),measured(m),malformed(bad){}
};
class Fixture final:public IPlanarFilter{
public:
    const char* name()const noexcept override{return "test_fixture";}
    bool supports_dimension(std::size_t n)const noexcept override{return n==1;}
    bool supports_mode_bank()const noexcept override{return true;}
    Status predict(PlanarState&,PlanarCovariance&,const MotionFunction&,const PlanarCovariance&)const override{return Status::unsupported;}
    Status correct(PlanarState&,PlanarCovariance&,const ObservationFunction&,const Eigen::MatrixXd&)const override{return Status::unsupported;}
    Status predict_with_state(PlanarState&,PlanarCovariance&,const MotionFunction&,const PlanarCovariance&,double dt,PlanarFilterState& bank)const override{
        if(dt<=0.)return Status::invalid_configuration;
        bank=std::make_shared<State>(steps(bank)+1,false);return Status::ok;
    }
    Status correct_with_state(PlanarState& x,PlanarCovariance&,const ObservationFunction& fn,const Eigen::MatrixXd&,PlanarFilterState& bank)const override{
        auto o=fn(x);if(!o)return Status::invalid_measurement;
        // Deliberately malformed fixture verifies that a rejected speculative
        // state cannot alter the estimator's previously committed bank.
        bank=std::make_shared<State>(steps(bank)+2,true,o->residual(0)>2.);
        return Status::ok;
    }
    std::optional<MotionModeDistribution> motion_modes(const PlanarFilterState& bank)const override{
        auto state=dynamic_cast<const State*>(bank.get());if(!state)return {};
        double p=state->steps*.01;
        return MotionModeDistribution{{{"a",p},{"b",state->malformed?2.:1.-p}},state->measured};
    }
private:
    static int steps(const PlanarFilterState& bank){auto s=dynamic_cast<const State*>(bank.get());return s?s->steps:0;}
};
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}
};
double probability(const Estimate& e){check(e.motion_modes.has_value());return e.motion_modes->modes[0].probability;}
int main(){
    PlanarEstimator est(std::make_unique<Fixture>());
    check(!est.snapshot().motion_modes);
    BackendRequirements req;req.outputs={BackendOutput::motion_modes};
    check(supports_backend_requirements(*est.capabilities(),req));
    SourceConfig c{"g","gyro_z","base","odom"};
    ResolvedMeasurement m{{{"g",1},0,{},0,{.2},{.01}},c,{}};
    check(est.update(m)==Status::ok);
    auto initial=est.snapshot();auto cp=est.checkpoint();check(initial.motion_modes->measurement_updated);
    check(std::abs(probability(initial)-.02)<1e-12);
    auto forecast=est.predict_at(100000000);
    check(forecast.status==Status::ok&&forecast.estimate&&!forecast.estimate->motion_modes->measurement_updated);
    check(std::abs(probability(*forecast.estimate)-.04)<1e-12&&probability(est.snapshot())==probability(initial));
    auto path=est.predict_trajectory(100000000,50000000);
    check(path.status==Status::ok&&probability(path.estimates.back())==probability(*forecast.estimate));
    check(est.advance(100000000)==Status::ok&&probability(est.snapshot())==probability(*forecast.estimate));
    m.measurement.stamp=150000000;m.measurement.value={5.};
    check(est.update(m)==Status::numerical_failure&&est.snapshot().stamp==100000000&&probability(est.snapshot())==.04);
    check(est.restore(*cp)==Status::ok&&probability(est.snapshot())==.02);
    check(est.advance(2000000000)==Status::ok&&est.snapshot().trajectory_gap&&!est.snapshot().motion_modes);
    m.measurement.stamp=2000000000;m.measurement.value={.1};
    check(est.update(m)==Status::ok&&probability(est.snapshot())==.02);
    check(est.reset(ResetMode::preserve_local_pose)==Status::ok&&!est.snapshot().motion_modes);
    check(est.restore(*cp)==Status::invalid_configuration);
    Fusion ordered("base",std::make_unique<PlanarEstimator>(std::make_unique<Fixture>()),std::make_shared<TF>()),
        late("base",std::make_unique<PlanarEstimator>(std::make_unique<Fixture>()),std::make_shared<TF>());
    for(auto* f:{&ordered,&late}){
        check(f->configure_sources({c})==Status::ok);
        check(f->configure_temporal({TemporalPolicy::rewind_and_replay,16,0,1000000000})==Status::ok);
    }
    auto send=[](Fusion& f,Stamp t,unsigned seq){return f.submit({*f.source("g"),t,{},seq,{.1},{.01}});};
    check(send(ordered,0,0)==Status::ok&&send(ordered,50000000,1)==Status::ok&&send(ordered,100000000,2)==Status::ok);
    check(send(late,0,0)==Status::ok&&send(late,100000000,2)==Status::ok&&send(late,50000000,1)==Status::ok);
    check(probability(ordered.snapshot())==probability(late.snapshot()));
}

#include "odom/backend_registry.hpp"
#include <stdexcept>
using namespace odom;
void check(bool v){if(!v)throw std::runtime_error("backend capability regression");}
struct Fixture final:IEstimatorBackend{
    BackendCapabilities caps;
    explicit Fixture(BackendCapabilities c):caps(std::move(c)){}
    std::optional<BackendCapabilities> capabilities()const override{return caps;}
    bool supports(const SourceConfig&)const override{return true;}
    std::optional<MeasurementDescriptor> descriptor(const SourceConfig& c)const override{
        MeasurementDescriptor d;d.payload_dimension=d.residual_dimension=1;d.components={ObservationComponent::angular_z};
        d.state_layout=c.model=="bad_layout"?"different":caps.state_layout;return d;
    }
    Status update(const ResolvedMeasurement&)override{return Status::ok;}
    Status advance(Stamp)override{return Status::ok;}
    Estimate snapshot()const override{return {};}
};
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}
};
int main(){
    BackendCapabilities c;c.state_layout="fixture";c.measurement_models={"gyro_z","gyro_xyz","wheel_twist","bad_layout"};
    c.required_model_groups={{"gyro_z","gyro_xyz"}};c.outputs={BackendOutput::local_pose};
    check(valid_backend_capabilities(c));auto invalid=c;invalid.required_model_groups={{"missing"}};check(!valid_backend_capabilities(invalid));
    BackendRegistry r;
    auto factory=[c]{return std::make_unique<Fixture>(c);};
    check(r.add({"fixture",BackendFamily::external,"fixture",true,false,false,c},factory)==Status::ok);
    auto mismatch=c;mismatch.outputs.push_back(BackendOutput::forecast);
    check(r.add({"misdeclared",BackendFamily::external,"fixture",true,false,false,mismatch},factory)==Status::ok);
    check(!r.create("misdeclared"));
    BackendRequirements req;req.state_layout="fixture";req.measurement_models={"wheel_twist"};req.outputs={BackendOutput::local_pose};
    check(bool(r.create("fixture",req)));req.outputs.push_back(BackendOutput::forecast);check(!r.create("fixture",req));req.outputs.pop_back();
    req.state_layout="wrong";check(!r.create("fixture",req));req.state_layout="fixture";
    req.temporal=TemporalPolicy::rewind_and_replay;check(!r.create("fixture",req));req.temporal=TemporalPolicy::reject_late;
    req.joint_intervals=true;check(!r.create("fixture",req));req.joint_intervals=false;
    Fusion f("base",r.create("fixture",req),std::make_shared<TF>());
    check(f.check_backend_requirements(req)==Status::ok);
    SourceConfig g{"g","gyro_z","base","odom"},w{"w","wheel_twist","base","odom"};
    check(f.configure_sources({w})==Status::unsupported&&!f.source("w"));
    check(f.configure_sources({g,w})==Status::ok);
    auto gen=f.source("g")->generation;auto rev=f.config_revision();
    check(f.set_enabled("g",false)==Status::unsupported&&f.source("g")->generation==gen&&f.config_revision()==rev);
    check(f.remove_source("g")==Status::unsupported&&f.source("g"));
    auto bad=w;bad.model="bad_layout";check(f.configure_sources({g,bad})==Status::unsupported&&f.config_revision()==rev);
    bad=w;bad.report_innovation=true;check(f.configure_sources({g,bad})==Status::unsupported);
    auto alternative=g;alternative.model="gyro_xyz";check(f.configure_sources({alternative,w})==Status::ok);
    check(f.source("g")->generation!=gen);
    check(f.configure_temporal({TemporalPolicy::fixed_lag})==Status::unsupported);
}

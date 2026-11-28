#include "odom/fusion.hpp"
#include <stdexcept>
#include <cmath>
#include <iostream>
using namespace odom;
void require(bool b) { if(!b) throw std::runtime_error("fusion smoke failure"); }
struct Transforms final : ITransformProvider {
    std::optional<Transform> lookup(const FrameId& parent,const FrameId& child,Stamp) const override {
        if(parent!="base" || (child!="left" && child!="right")) return std::nullopt;
        Transform t; t.translation[1]=child=="left"?0.2:-0.2; return t;
    }
};
// Deliberately a fixture, not a production estimator.
struct FixtureBackend final : IEstimatorBackend {
    Estimate estimate;
    bool supports(const SourceConfig& c) const override {return c.model=="flow_x" && c.target==Target::local;}
    Status update(const ResolvedMeasurement& m) override {
        if(m.measurement.value.size()!=1) return Status::unsupported;
        estimate.stamp=m.measurement.stamp;
        estimate.body_twist[0]=m.measurement.value[0]+m.base_from_sensor.translation[1];
        estimate.local_valid=true; return Status::ok;
    }
    Status advance(Stamp s) override {estimate.stamp=s; return Status::ok;}
    Estimate snapshot() const override {return estimate;}
};
int main() {
    Fusion fusion("base",std::make_unique<FixtureBackend>(),std::make_shared<Transforms>());
    require(!fusion.snapshot().local_valid);
    require(fusion.add_source({"l","flow_x","left","base"})==Status::ok);
    require(fusion.add_source({"r","flow_x","right","base"})==Status::ok);
    require(fusion.add_source({"l","flow_x","left","base"})==Status::invalid_configuration);
    auto left=*fusion.source("l"),right=*fusion.source("r");
    require(fusion.submit({left,10,std::nullopt,1,{0.3},{0.01}})==Status::ok);
    require(std::abs(fusion.snapshot().body_twist[0]-0.5)<1e-9);
    require(fusion.submit({right,11,std::nullopt,1,{0.7},{0.01}})==Status::ok);
    require(std::abs(fusion.snapshot().body_twist[0]-0.5)<1e-9);
    require(fusion.submit({right,11,std::nullopt,1,{0.7},{0.01}})==Status::duplicate);
    require(fusion.submit({right,12,std::nullopt,2,{0.7},{-1.0}})==Status::invalid_measurement);
    require(fusion.set_enabled("l",false)==Status::ok);
    require(fusion.submit({left,12,std::nullopt,2,{0.3},{0.01}})==Status::stale_generation);
    require(fusion.submit({*fusion.source("l"),12,std::nullopt,2,{0.3},{0.01}})==Status::disabled);
    require(fusion.set_enabled("l",true)==Status::ok);
    require(fusion.submit({*fusion.source("l"),12,std::nullopt,1,{0.3},{0.01}})==Status::ok);
    require(fusion.advance(20)==Status::ok);
    require(fusion.submit({right,19,std::nullopt,2,{0.7},{0.01}})==Status::out_of_order);
    require(fusion.remove_source("r")==Status::ok);
    require(fusion.add_source({"r","flow_x","missing","base"})==Status::ok);
    require(fusion.submit({right,21,std::nullopt,2,{0.7},{0.01}})==Status::stale_generation);
    require(fusion.submit({*fusion.source("r"),21,std::nullopt,1,{0.7},{0.01}})==Status::missing_transform);
    require(!fusion.snapshot().global_valid);
    std::cout<<"facade scenario passed (fixture backend)\n";
}

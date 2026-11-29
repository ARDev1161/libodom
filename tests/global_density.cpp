#include "odom/global_density.hpp"
#include <cmath>
#include <stdexcept>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("global density contract");}
int main(){
    PositionGridSpec g{10,2,"map","base",{-5,0},{1,1},11,1};
    GlobalPosterior p{10,2,"map","base",GlobalPosteriorKind::weighted_particles,{true,true,false},
        {{.5,{-5,0,0},{}},{.5,{5,0,0},{}}}};
    check(sample_global_position_density(p,g).status==Status::invalid_configuration);
    const std::array<double,4> kernel{.2,0,0,.2};
    auto q=sample_global_position_density(p,g,kernel);
    check(q.status==Status::ok&&q.field->kind==PositionFieldKind::smoothed_particle_density);
    check(q.field->values[0]>.3&&q.field->values[10]>.3&&q.field->values[5]<1e-10);
    auto peaks=diagnose_position_field(*q.field,2);check(peaks.status==Status::ok&&peaks.diagnostics->peak_indices.size()==2);
    check(peaks.diagnostics->gradients[5][1]==0);
    p.kind=GlobalPosteriorKind::gaussian_mixture;
    for(auto& h:p.hypotheses)h.covariance=std::array<double,9>{.2,0,0,0,.2,0,0,0,.1};
    auto gauss=sample_global_position_density(p,g);check(gauss.status==Status::ok&&gauss.field->values==q.field->values);
    RadioFingerprintObservation radio{10,2,"map","base",{"scan",1,1},RadioTechnology::ble,"survey",{0,0},.01,
        {{{-6,-1},{-4,1},.9},{{4,-1},{6,1},.9}}};
    auto l=sample_radio_position_likelihood(radio,g,0);check(l.status==Status::ok&&l.field->yaw_slice==0);
    check(l.field->values[0]>.8&&l.field->values[5]<.02);
    auto s=sample_position_support(g,{{&*gauss.field,.5},{&*l.field,.25}});
    check(s.status==Status::ok&&s.field->kind==PositionFieldKind::reliability_support_score);
    check(std::abs(s.field->values[0]-.75)<1e-12&&s.field->values[5]<.01);
    auto wrong=g;wrong.stamp=11;check(sample_global_position_density(p,wrong).status==Status::history_unavailable);
    wrong=g;wrong.width=16385;check(sample_global_position_density(p,wrong).status==Status::queue_overflow);
    wrong=g;wrong.width=4096;wrong.height=4;
    p.hypotheses.resize(128,p.hypotheses.front());for(auto& h:p.hypotheses)h.weight=1./128;
    check(sample_global_position_density(p,wrong).status==Status::queue_overflow);
    SourceBelief b;b.source={"source",1};b.acquisition_stamp=b.estimate_stamp=10;b.frame="map";b.subject_frame="base";
    b.components={ObservationComponent::position_y,ObservationComponent::position_x};
    b.hypotheses={{1.,{0,5},{.2,0,0,.2}}};
    auto source=sample_source_position_density(b,2,g);
    check(source.status==Status::ok&&source.field->values[10]>source.field->values[0]);
    b.components[0]=ObservationComponent::heading;
    check(sample_source_position_density(b,2,g).status==Status::unsupported);
}

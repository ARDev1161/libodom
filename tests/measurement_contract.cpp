#include "odom/planar_estimator.hpp"
#include <cmath>
#include <stdexcept>
using namespace odom;
void require(bool b){if(!b)throw std::runtime_error("measurement contract regression");}
int main(){
    auto models=default_planar_models();
    auto &flow=models.at("flow_xy");
    require(valid_planar_model(flow)&&flow.descriptor.payload_dimension==2&&flow.descriptor.residual_dimension==2);
    ResolvedMeasurement m{{{"f",1},0,{},0,{.2,.4},{.1,0.,0.,.1}},{"f","flow_xy","camera","odom"},{},{}};
    m.base_from_sensor.translation={.2,.3,0.};
    m.base_from_sensor.rotation_xyzw={0.,0.,std::sin(.25),std::cos(.25)};
    PlanarState x=PlanarState::Zero();x(3)=.4;x(4)=.2;x(5)=.3;
    auto o=linearize_observation(flow,m,x);require(bool(o));
    for(int i=0;i<6;++i){
        auto plus=x,minus=x;plus(i)+=1e-6;minus(i)-=1e-6;
        auto a=flow.predict(m,plus),b=flow.predict(m,minus);
        require(a&&b&&((a->value-b->value)/(2e-6)-o->jacobian.col(i)).norm()<1e-8);
    }
    // Nonlinear embedded payload (cos/sin), one-dimensional angle tangent.
    PlanarModel angle;
    angle.descriptor={2,1,{0},ObservationFrame::aligned_reference,ObservationTime::instantaneous,{ObservationComponent::heading},planar_state_layout};
    angle.predict=[](const ResolvedMeasurement&,const PlanarState& s){
        ObservationPrediction p;p.value=Eigen::Vector2d(std::cos(s(2)),std::sin(s(2)));p.jacobian=Eigen::MatrixXd::Zero(1,6);p.jacobian(0,2)=1.;
        return std::optional<ObservationPrediction>(p);
    };
    angle.residual=[](const Measurement& z,const Eigen::VectorXd& p){
        return std::optional<Eigen::VectorXd>(Eigen::VectorXd::Constant(1,std::atan2(z.value[1],z.value[0])-std::atan2(p(1),p(0))));
    };
    x(2)=3.13;m.measurement.value={std::cos(-3.13),std::sin(-3.13)};m.measurement.covariance={.01};
    auto a=linearize_observation(angle,m,x);require(a&&std::abs(a->residual(0)-.023185307179586)<1e-9);
    auto plus=x,minus=x;plus(2)+=1e-6;minus(2)-=1e-6;
    auto ap=linearize_observation(angle,m,plus),am=linearize_observation(angle,m,minus);
    require(ap&&am&&std::abs((am->residual(0)-ap->residual(0))/2e-6-a->jacobian(0,2))<1e-8);
    m.measurement.covariance={1.,0.,0.,1.};require(!linearize_observation(angle,m,x));
    angle.descriptor.periodic_rows={1};require(!valid_planar_model(angle));
    require(models.at("nonholonomic_lateral").descriptor.pseudo_observation);
    require(!models.at("wheel_twist").descriptor.pseudo_observation);
}

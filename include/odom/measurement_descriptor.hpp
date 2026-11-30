#pragma once
#include "odom/types.hpp"
#include <algorithm>
#include <cmath>
namespace odom {
enum class ObservationComponent { position_x, position_y, heading, velocity_x, velocity_y, velocity_z, angular_x, angular_y, angular_z, relative_x, relative_y, relative_yaw, range, bearing, landmark_x, landmark_y, landmark_yaw, position_z, rotation_x, rotation_y, rotation_z, specific_force_x, specific_force_y, specific_force_z };
enum class ObservationFrame { sensor, aligned_reference, start_sensor };
enum class ObservationTime { instantaneous, interval, process_interval };
struct MeasurementDescriptor {
    std::size_t payload_dimension{};
    std::size_t residual_dimension{};
    std::vector<std::size_t> periodic_rows;
    ObservationFrame frame{ObservationFrame::sensor};
    ObservationTime time{ObservationTime::instantaneous};
    std::vector<ObservationComponent> components; // residual-row semantics, not a claim of base-state observability
    std::string state_layout;
    bool pseudo_observation{false}; // configured model constraint, not independent sensor evidence
    bool direct_component_payload{false}; // raw values in stated component order and frame; opt in for cross-source comparison
    bool requires_mount_twist{false}; // explicit non-rigid instantaneous mount kinematics
};
inline bool valid_descriptor(const MeasurementDescriptor& d) {
    if(d.requires_mount_twist&&(d.time!=ObservationTime::instantaneous||d.frame!=ObservationFrame::sensor))return false;
    if(d.frame==ObservationFrame::start_sensor&&d.time!=ObservationTime::interval)return false;
    if(d.time==ObservationTime::process_interval&&(d.frame!=ObservationFrame::sensor||d.pseudo_observation||d.direct_component_payload||!d.periodic_rows.empty()))return false;
    if(!d.payload_dimension||d.payload_dimension>64||!d.residual_dimension||d.residual_dimension>64||
       d.components.size()!=d.residual_dimension||d.state_layout.empty())return false;
    for(std::size_t i=0;i<d.periodic_rows.size();++i){
        const auto row=d.periodic_rows[i];
        if(row>=d.residual_dimension||std::find(d.periodic_rows.begin(),d.periodic_rows.begin()+i,row)!=d.periodic_rows.begin()+i)return false;
    }
    return true;
}
inline bool matches_descriptor(const Measurement& m,const MeasurementDescriptor& d){
    return !m.ambiguous&&valid_descriptor(d)&&m.value.size()==d.payload_dimension&&
        std::all_of(m.value.begin(),m.value.end(),[](double v){return std::isfinite(v);})&&
        m.covariance.size()==d.residual_dimension*d.residual_dimension&&
        (d.time!=ObservationTime::instantaneous?bool(m.start_stamp)&&*m.start_stamp<m.stamp:!m.start_stamp);
}
}

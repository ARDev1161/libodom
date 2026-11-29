#include "odom/radio_fingerprint.hpp"
#include <cmath>
#include <stdexcept>
using namespace odom;
void check(bool v){if(!v)throw std::runtime_error("radio fingerprint contract");}
int main(){
    RadioFingerprintObservation o{10,1,"map","base",{"scan",1,1},RadioTechnology::wifi,"survey-v1",{0,0},.01,
        {{{-6,-1},{-4,1},.9},{{4,-1},{6,1},.9}}};
    auto l=[&](std::array<double,3> p){auto q=radio_fingerprint_log_likelihood(o,p);check(q.status==Status::ok&&q.log_likelihood);return *q.log_likelihood;};
    check(l({-5,0,0})==l({5,0,0})&&l({0,0,0})<l({5,0,0}));
    check(l({6,0,0})==l({0,0,0})); // half-open
    check(l({5,0,1})==l({5,0,0})); // receiver at base, no invented yaw
    o.base_receiver_xy={1,0};
    check(l({3.5,0,0})>l({3.5,0,3.0}));
    auto bad=o;bad.regions[1].min_xy={-5,-1};
    check(validate_radio_fingerprint(bad)==Status::invalid_measurement);
    bad=o;bad.outside_likelihood=0;check(validate_radio_fingerprint(bad)==Status::invalid_measurement);
    bad=o;bad.calibration_revision.clear();check(validate_radio_fingerprint(bad)==Status::invalid_configuration);
    bad=o;bad.regions.resize(65);check(validate_radio_fingerprint(bad)==Status::queue_overflow);
    bad=o;bad.evidence.stream.clear();check(validate_radio_fingerprint(bad)==Status::invalid_measurement);
}

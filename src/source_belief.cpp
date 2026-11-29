#include "odom/source_belief.hpp"
#include <Eigen/Cholesky>
#include <cmath>
#include <set>
namespace odom {
bool valid_source_belief(const SourceBelief& b){
    const auto n=b.components.size();
    if(b.source.id.empty()||b.frame.empty()||b.subject_frame.empty()||
       b.frame.size()>128||b.subject_frame.size()>128||
       b.acquisition_stamp>b.estimate_stamp||n==0||n>9||
       b.hypotheses.empty()||b.hypotheses.size()>16||
       std::set<ObservationComponent>(b.components.begin(),b.components.end()).size()!=n||
       !valid_evidence_ids(b.evidence_ids))return false;
    SourceConfig c;c.id=b.source.id;c.provenance=std::make_shared<SourceProvenance>(b.provenance);
    if(!valid_provenance(c))return false;
    double total=0.;
    using Row=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
    for(const auto& h:b.hypotheses){
        if(!std::isfinite(h.weight)||h.weight<=0.||h.weight>1.||
           h.mean.size()!=n||h.covariance.size()!=n*n)return false;
        for(double v:h.mean)if(!std::isfinite(v))return false;
        Eigen::MatrixXd p=Eigen::Map<const Row>(h.covariance.data(),n,n);
        if(!p.allFinite()||!p.isApprox(p.transpose(),1e-10)||
           Eigen::LLT<Eigen::MatrixXd>(p).info()!=Eigen::Success)return false;
        total+=h.weight;
    }
    return std::isfinite(total)&&std::abs(total-1.)<=1e-9;
}
}

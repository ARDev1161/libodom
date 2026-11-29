#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <Eigen/Cholesky>
#include <cmath>
#include <iostream>
#include <stdexcept>
void check(bool v){if(!v)throw std::runtime_error("GTSAM dependency smoke");}
int main(){
    using namespace gtsam;
    ISAM2Params params;params.findUnusedFactorSlots=true;params.relinearizeSkip=1;
    IncrementalFixedLagSmoother smoother(2.,params);
    auto noise=noiseModel::Isotropic::Sigma(2,.1);
    for(Key k=0;k<=8;++k){
        NonlinearFactorGraph graph;Values values;
        if(k==0)graph.addPrior(k,Point2(0.,0.),noise);
        else graph.emplace_shared<BetweenFactor<Point2>>(k-1,k,Point2(1.,.5),noise);
        values.insert(k,Point2(double(k)+.1,.5*double(k)-.1));
        auto result=smoother.update(graph,values,{{k,double(k)}});
        auto mean=smoother.calculateEstimate<Point2>(k);
        check((mean-Point2(double(k),.5*double(k))).norm()<1e-8);
        Matrix covariance=smoother.marginalCovariance(k);
        check(covariance.allFinite()&&Eigen::LLT<Matrix>(covariance).info()==Eigen::Success);
        check((covariance-Matrix::Identity(2,2)*(.01*double(k+1))).norm()<1e-8);
        check(smoother.timestamps().size()<=3);
        if(k>=3)check(result.keysOfDeletedNodes.exists(k-3)&&!smoother.timestamps().count(k-3));
    }
    NonlinearFactorGraph late;late.addPrior(7,Point2(7.2,3.5),noise);
    auto before=smoother.calculateEstimate<Point2>(8);
    smoother.update(late);
    check(smoother.calculateEstimate<Point2>(8).x()>before.x());
    std::cout<<"GTSAM_4_3 dependency actual fixed-lag marginalization and late factor passed\n";
}

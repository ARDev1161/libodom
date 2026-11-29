#include "marginal.hpp"
#include <ceres/ceres.h>
#include <ceres/covariance.h>
#include <Eigen/Cholesky>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace odom;
using namespace odom::ceres_graph;
void checked(bool b,int line){if(!b)throw std::runtime_error("Ceres dependency line "+std::to_string(line));}
#define check(x) checked((x),__LINE__)
class Linear final:public ceres::CostFunction{
public:
    Linear(Eigen::MatrixXd a,Eigen::VectorXd b):a_(std::move(a)),b_(std::move(b)){
        set_num_residuals(a_.rows());mutable_parameter_block_sizes()->assign(a_.cols(),1);
    }
    bool Evaluate(double const* const* x,double* residual,double** jacobians)const override{
        Eigen::Map<Eigen::VectorXd> out(residual,a_.rows());out=b_;
        for(Eigen::Index i=0;i<a_.cols();++i){
            out.noalias()+=a_.col(i)*x[i][0];
            if(jacobians&&jacobians[i])Eigen::Map<Eigen::VectorXd>(jacobians[i],a_.rows())=a_.col(i);
        }
        return out.allFinite();
    }
private:Eigen::MatrixXd a_;Eigen::VectorXd b_;
};
void solve(ceres::Problem& p){
    ceres::Solver::Options o;o.linear_solver_type=ceres::DENSE_QR;o.max_num_iterations=30;
    o.function_tolerance=1e-12;o.gradient_tolerance=1e-12;o.parameter_tolerance=1e-12;
    ceres::Solver::Summary s;ceres::Solve(o,&p,&s);check(s.IsSolutionUsable());
}
Eigen::Matrix2d covariance(ceres::Problem& p,double* y,double* z){
    ceres::Covariance::Options o;o.algorithm_type=ceres::DENSE_SVD;o.null_space_rank=0;
    ceres::Covariance c(o);
    std::vector<std::pair<const double*,const double*>> pairs{{y,y},{y,z},{z,z}};check(c.Compute(pairs,&p));
    Eigen::Matrix2d out;
    check(c.GetCovarianceBlock(y,y,&out(0,0))&&c.GetCovarianceBlock(y,z,&out(0,1))&&c.GetCovarianceBlock(z,z,&out(1,1)));
    out(1,0)=out(0,1);return out;
}
int main(){
    // Correlated blanket: eliminate x with real observations touching y and z.
    Eigen::Matrix<double,4,3> A;A<<2.,0.,0.,-3.,3.,0.,-4.,0.,4.,0.,1.,-1.;
    Eigen::Vector4d b;b<<-2.,-3.,-8.,.2;
    double x=0.,y=0.,z=0.;
    ceres::Problem full;full.AddResidualBlock(new Linear(A,b),nullptr,&x,&y,&z);solve(full);
    auto full_cov=covariance(full,&y,&z);
    const Eigen::Vector3d expected=-(A.transpose()*A).llt().solve(A.transpose()*b);
    check((Eigen::Vector3d(x,y,z)-expected).norm()<1e-7);
    ceres::Problem::EvaluateOptions opts;opts.parameter_blocks={&x,&y,&z};
    ceres::CRSMatrix crs;std::vector<double> residual;double cost{};
    check(full.Evaluate(opts,&cost,&residual,nullptr,&crs));
    Eigen::MatrixXd J=Eigen::MatrixXd::Zero(crs.num_rows,crs.num_cols);
    for(int i=0;i<crs.num_rows;++i)for(int k=crs.rows[i];k<crs.rows[i+1];++k)J(i,crs.cols[k])=crs.values[k];
    check((J-A).norm()<1e-12);
    auto q=marginalize(J,Eigen::Map<const Eigen::VectorXd>(residual.data(),residual.size()),1);
    check(q.status==Status::ok&&q.prior);
    const auto& prior=*q.prior;
    const Eigen::Matrix3d info=A.transpose()*A;
    const Eigen::Matrix2d expected_info=info.bottomRightCorner<2,2>()-info.bottomLeftCorner<2,1>()*info.topRightCorner<1,2>()/info(0,0);
    check((prior.jacobian.transpose()*prior.jacobian-expected_info).norm()<1e-10);
    check(std::abs(full_cov(0,1))>1e-3);
    // New independent problem: only the upstream compressed prior remains.
    double yy=-3.,zz=10.;
    ceres::Problem reduced;
    reduced.AddResidualBlock(new Linear(prior.jacobian,prior.residual-prior.jacobian*Eigen::Vector2d(y,z)),nullptr,&yy,&zz);
    solve(reduced);
    check((Eigen::Vector2d(yy,zz)-Eigen::Vector2d(y,z)).norm()<1e-7);
    check((covariance(reduced,&yy,&zz)-full_cov).norm()<1e-10);
    Eigen::MatrixXd bad=J;bad.col(2)=bad.col(1);
    check(marginalize(bad,Eigen::Vector4d::Zero(),1).status==Status::numerical_failure);
    check(marginalize(J,Eigen::Vector3d::Zero(),1).status==Status::invalid_measurement);
    check(marginalize(J,Eigen::Vector4d::Zero(),3).status==Status::invalid_measurement);
    std::cout<<"CERES_BASALT actual solver, QR prior, correlated covariance and rejection passed\n";
}

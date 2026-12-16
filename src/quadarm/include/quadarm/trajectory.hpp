#pragma once
#include <Eigen/Core>
#include <cmath>
#include <stdexcept>
#include <vector>
namespace quadarm {
struct JointSample { double t; Eigen::VectorXd q; };
inline std::vector<JointSample> quintic(const Eigen::VectorXd& q0,const Eigen::VectorXd& q1,
                                        double vmax,double amax,double dt=0.01) {
  if(q0.size()!=q1.size()||vmax<=0||amax<=0||dt<=0) throw std::invalid_argument("invalid trajectory input");
  const auto d=(q1-q0).cwiseAbs();
  double T=1.875*d.maxCoeff()/vmax;
  T=std::max(T,std::sqrt(5.78*d.maxCoeff()/amax)); T=std::max(T,dt);
  std::vector<JointSample> out;
  for(double t=0;t<T;t+=dt){double u=t/T,s=10*u*u*u-15*u*u*u*u+6*u*u*u*u*u;out.push_back({t,q0+(q1-q0)*s});}
  out.push_back({T,q1}); return out;
}
}

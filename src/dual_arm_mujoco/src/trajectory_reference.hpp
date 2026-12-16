#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

struct ReferenceSample { std::vector<double> q, dq, ddq; };

// Position-only ROS waypoints -> C2 quintic Hermite reference. Endpoint velocity
// and acceleration are zero; internal monotone slopes prevent gratuitous flips.
class TrajectoryReference {
 public:
  TrajectoryReference() = default;
  TrajectoryReference(std::vector<double> time, std::vector<std::vector<double>> q)
      : t_(std::move(time)), q_(std::move(q)) {
    if(t_.size()<2 || t_.size()!=q_.size())throw std::invalid_argument("Invalid reference size");
    const size_t n=t_.size(),dim=q_[0].size();
    v_.assign(n,std::vector<double>(dim));a_=v_;
    for(size_t i=0;i<n;++i){
      if(q_[i].size()!=dim || !std::isfinite(t_[i]) || (i && t_[i]<=t_[i-1]))
        throw std::invalid_argument("Invalid trajectory time or width");
      for(double x:q_[i])if(!std::isfinite(x))throw std::invalid_argument("Non-finite waypoint");
    }
    for(size_t i=1;i+1<n;++i)for(size_t j=0;j<dim;++j){
      const double hl=t_[i]-t_[i-1],hr=t_[i+1]-t_[i];
      const double dl=(q_[i][j]-q_[i-1][j])/hl,dr=(q_[i+1][j]-q_[i][j])/hr;
      if(dl*dr>0){
        const double w1=2*hr+hl,w2=hr+2*hl;
        v_[i][j]=(w1+w2)/(w1/dl+w2/dr);
      }
      a_[i][j]=2*(dr-dl)/(hl+hr);
    }
  }
  ReferenceSample sample(double time) const {
    if(t_.empty())throw std::runtime_error("Empty reference");
    const size_t dim=q_[0].size();ReferenceSample out{std::vector<double>(dim),std::vector<double>(dim),std::vector<double>(dim)};
    if(time<=t_.front()){out.q=q_.front();return out;}
    if(time>=t_.back()){out.q=q_.back();return out;}
    const size_t i=static_cast<size_t>(std::upper_bound(t_.begin(),t_.end(),time)-t_.begin()-1);
    const double h=t_[i+1]-t_[i],u=(time-t_[i])/h;
    for(size_t j=0;j<dim;++j){
      const double c0=q_[i][j],c1=h*v_[i][j],c2=.5*h*h*a_[i][j];
      const double D=q_[i+1][j]-c0-c1-c2,V=h*v_[i+1][j]-c1-2*c2,A=h*h*a_[i+1][j]-2*c2;
      const double c3=10*D-4*V+.5*A,c4=-15*D+7*V-A,c5=6*D-3*V+.5*A;
      out.q[j]=c0+u*(c1+u*(c2+u*(c3+u*(c4+u*c5))));
      out.dq[j]=(c1+u*(2*c2+u*(3*c3+u*(4*c4+u*5*c5))))/h;
      out.ddq[j]=(2*c2+u*(6*c3+u*(12*c4+u*20*c5)))/(h*h);
    }
    return out;
  }
 private:
  std::vector<double> t_;
  std::vector<std::vector<double>> q_,v_,a_;
};

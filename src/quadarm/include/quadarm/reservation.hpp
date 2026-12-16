#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <mutex>
#include <vector>

namespace quadarm {
struct TimedPoint { double t; Eigen::Vector3d p; double radius; };
struct Reservation { char arm; std::vector<TimedPoint> path; };

// Time-indexed swept-sphere reservations. Paths are compared at common absolute
// times, with interpolation between samples and a configurable safety margin.
class Reservations {
 public:
  explicit Reservations(double margin = 0.06) : margin_(margin) {}
  bool conflict(const Reservation& candidate) const {
    std::lock_guard<std::mutex> guard(mutex_);
    for (const auto& existing : paths_) if (existing.arm != candidate.arm && collides(candidate, existing)) return true;
    return false;
  }
  bool commit(const Reservation& candidate) {
    std::lock_guard<std::mutex> guard(mutex_);
    for (const auto& existing : paths_) if (existing.arm != candidate.arm && collides(candidate, existing)) return false;
    paths_.erase(std::remove_if(paths_.begin(), paths_.end(), [&](const auto& p){ return p.arm == candidate.arm; }), paths_.end());
    paths_.push_back(candidate); return true;
  }
  void release(char arm) {
    std::lock_guard<std::mutex> guard(mutex_);
    paths_.erase(std::remove_if(paths_.begin(), paths_.end(), [&](const auto& p){ return p.arm == arm; }), paths_.end());
  }
 private:
  static Eigen::Vector3d at(const Reservation& r, double t, double& radius) {
    if (t <= r.path.front().t) { radius=r.path.front().radius; return r.path.front().p; }
    if (t >= r.path.back().t) { radius=r.path.back().radius; return r.path.back().p; }
    auto hi=std::upper_bound(r.path.begin(),r.path.end(),t,[](double x,const TimedPoint& p){return x<p.t;});
    auto lo=hi-1; double u=(t-lo->t)/(hi->t-lo->t); radius=std::max(lo->radius,hi->radius);
    return lo->p+(hi->p-lo->p)*u;
  }
  bool collides(const Reservation& a,const Reservation& b) const {
    if(a.path.empty()||b.path.empty()) return false;
    const double lo=std::max(a.path.front().t,b.path.front().t), hi=std::min(a.path.back().t,b.path.back().t);
    if(hi<lo) return false;
    const double dt=0.01;
    for(double t=lo;t<=hi+dt/2;t+=dt){double ra,rb; auto pa=at(a,t,ra),pb=at(b,t,rb); if((pa-pb).norm()<ra+rb+margin_) return true;}
    return false;
  }
  double margin_; mutable std::mutex mutex_; std::vector<Reservation> paths_;
};
}

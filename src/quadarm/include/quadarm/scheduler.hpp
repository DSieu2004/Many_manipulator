#pragma once
#include <array>
#include <string>
namespace quadarm {
struct Job { std::string item, colour; double x, y, belt_speed, deadline; };
struct Arm { char id; double xmin,xmax; std::array<const char*,2> preferred; };
inline double assignment_cost(const Arm& a,const Job& j,double completion,double load) {
  if(j.x<a.xmin||j.x>a.xmax) return 1e9;
  bool preferred=j.colour==a.preferred[0]||j.colour==a.preferred[1];
  double slack=j.deadline-completion;
  return completion+load*0.25+(preferred?0.0:0.8)+(slack<0?100.0+100.0*-slack:0.0);
}
}

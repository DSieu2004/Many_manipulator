#include "smc_controller.hpp"
#include "trajectory_reference.hpp"
#include <iostream>
#include <sstream>
#include <string>
#include <limits>

void check(bool c,const char *msg){if(!c)throw std::runtime_error(msg);}
int main(){try{
  TrajectoryReference ref({0,.5,1.4,2.},{{0,.2},{.1,.15},{.18,.1},{.2,0}});
  auto start=ref.sample(0),end=ref.sample(2.1);
  check(start.q[0]==0 && end.q[0]==.2 && end.dq[0]==0 && end.ddq[0]==0,"Reference endpoints");
  for(double t:{.5,1.4}){
    auto l=ref.sample(t-1e-8),r=ref.sample(t+1e-8);
    for(int j=0;j<2;++j){check(std::abs(l.q[j]-r.q[j])<1e-7,"Position continuity");
      check(std::abs(l.dq[j]-r.dq[j])<1e-6,"Velocity continuity");check(std::abs(l.ddq[j]-r.ddq[j])<1e-5,"Acceleration continuity");}
  }
  std::ostringstream xml;xml<<"<mujoco><option timestep='.002' gravity='0 0 0' integrator='implicitfast'/><worldbody>";
  for(int j=0;j<12;++j)xml<<"<body name='b"<<j<<"' pos='"<<j*.2<<" 0 0'><joint name='j"<<j<<"' axis='0 0 1' armature='.1'/><geom type='sphere' size='.05' mass='1' contype='0' conaffinity='0'/></body>";
  xml<<"</worldbody><actuator>";
  for(int j=0;j<12;++j)xml<<"<position joint='j"<<j<<"' kp='100' kv='10' forcelimited='true' forcerange='-5 5'/>";
  xml<<"</actuator></mujoco>";
  char error[1024];mjSpec *spec=mj_parseXMLString(xml.str().c_str(),nullptr,error,sizeof(error));
  if(!spec)throw std::runtime_error(error);
  mjModel *m=mj_compile(spec,nullptr);mj_deleteSpec(spec);
  if(!m)throw std::runtime_error(error);
    mjData *d=mj_makeData(m);
  std::vector<int> joints,acts;for(int j=0;j<12;++j){joints.push_back(j);acts.push_back(j);}
  SmcController smc(m,d,joints,acts);
  check(m->actuator_biastype[0]==mjBIAS_NONE && m->actuator_gainprm[0]==1,"Hidden PD must be disabled");
  for(int j=0;j<12;++j)smc.reference(j,.15);
  smc.update();check(smc.state(0).tau_command>0,"Correct reaching direction");
  for(int step=0;step<2200;++step){
    const double time=step*.002;
    d->xfrc_applied[6+5]=(time>1. && time<2.)?.10:0.;
    smc.update();mj_step(m,d);
    for(int j=0;j<12;++j){check(std::isfinite(d->qpos[j]),"Finite state");check(std::abs(d->ctrl[j])<=5.,"Torque bound");check(d->qfrc_applied[j]==0,"No duplicate bias injection");}
    if(step==900)check(std::abs(d->qpos[0]-.15)<.001,"Bounded tracking under disturbance");
  }
  check(std::abs(d->qpos[0]-.15)<1e-5,"Recovery after disturbance");
  smc.reference(0,10);smc.update();check(smc.state(0).saturated && std::abs(d->ctrl[0]-5)<1e-9,"Saturation flag and clamp");
  check(!d->warning[mjWARN_BADQACC].number,"No instability warning");
  mj_deleteData(d);mj_deleteModel(m);
  std::cout<<"SMC math, C2 reference, torque conversion, disturbance recovery and limits: PASS\n";
  return 0;
}catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}}

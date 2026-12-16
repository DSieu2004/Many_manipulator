#include "smc_controller.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>
int main(int argc,char **argv){try{
  if(argc!=3)throw std::runtime_error("Usage: smc_benchmark SCENE OUTPUT_DIR");
  std::filesystem::create_directories(argv[2]);
  for(const std::string mode:{"pd","smc"}){
    char error[2048];mjModel *m=mj_loadXML(argv[1],nullptr,error,sizeof(error));
    if(!m)throw std::runtime_error(error);
    mjData *d=mj_makeData(m);
    const double home[]={0,-2,2.6,-2.17079632679,-1.57079632679,0};
    const double amplitude[]={.18,.10,.12,.12,.08,.15};
    std::vector<int> joints,acts,bodies;
    for(const std::string side:{"left","right"}){
      bodies.push_back(mj_name2id(m,mjOBJ_BODY,(side+"_shoulder_link").c_str()));
      int i=0;
      for(const std::string suffix:{"shoulder_pan","shoulder_lift","elbow","wrist_1","wrist_2","wrist_3"}){
        auto name=side+"_"+suffix;int j=mj_name2id(m,mjOBJ_JOINT,(name+"_joint").c_str());
        joints.push_back(j);acts.push_back(mj_name2id(m,mjOBJ_ACTUATOR,name.c_str()));
        d->qpos[m->jnt_qposadr[j]]=home[i++]+.02;
      }
    }
    mj_forward(m,d);SmcController control(m,d,joints,acts);
    if(mode=="pd")for(int i=0;i<12;++i){
      const int a=acts[i];m->actuator_biastype[a]=mjBIAS_AFFINE;
      m->actuator_gainprm[mjNGAIN*a]=5000;
      m->actuator_biasprm[mjNBIAS*a+1]=-5000;m->actuator_biasprm[mjNBIAS*a+2]=-500;
      m->actuator_ctrlrange[2*a]=m->jnt_range[2*joints[i]];
      m->actuator_ctrlrange[2*a+1]=m->jnt_range[2*joints[i]+1];
    }
    std::ofstream out(std::filesystem::path(argv[2])/(mode+"_tracking.csv"));out<<std::setprecision(12)<<"time_s,disturbance_Nm";
    for(int i=0;i<12;++i)for(const char *field:{"q_ref","dq_ref","ddq_ref","q","dq","tau","s"})out<<",j"<<i+1<<'_'<<field;
    out<<'\n';
    const double T=8,omega=2*M_PI/T;
    for(int step=0;step<=5000;++step){
      const double t=step*m->opt.timestep,u=std::min(t,T),z=omega*u;
      const double f=std::pow(std::sin(z),3),df=3*omega*std::sin(z)*std::sin(z)*std::cos(z);
      const double ddf=3*omega*omega*(2*std::sin(z)*std::cos(z)*std::cos(z)-std::pow(std::sin(z),3));
      const double pulse=t>=2.5 && t<3.5?2.:0.;
      d->xfrc_applied[6*bodies[0]+5]=pulse;d->xfrc_applied[6*bodies[1]+5]=-pulse;
      for(int i=0;i<12;++i)control.reference(i,home[i%6]+amplitude[i%6]*f,
          t<T?amplitude[i%6]*df:0,t<T?amplitude[i%6]*ddf:0);
      if(mode=="smc")control.update();
      else {
        mj_fwdPosition(m,d);mj_fwdVelocity(m,d);
        // Preserve the native PD actuator and its implicit velocity derivative.
        // Explicitly coding -500*dq as a motor torque would introduce a
        // numerical instability absent from the actual baseline controller.
        for(int i=0;i<12;++i)d->ctrl[acts[i]]=control.state(i).q_ref;
        mj_fwdActuation(m,d);
        for(int i=0;i<12;++i){const int dof=m->jnt_dofadr[joints[i]],a=acts[i];
          const double pd=d->qfrc_actuator[dof],total=pd+d->qfrc_bias[dof];
          d->qfrc_applied[dof]=std::clamp(total,m->actuator_forcerange[2*a],m->actuator_forcerange[2*a+1])-pd;}
      }
      mj_fwdActuation(m,d);
      out<<t<<','<<pulse;
      for(int i=0;i<12;++i){const auto &r=control.state(i);const int dof=m->jnt_dofadr[joints[i]];
        const double position=d->qpos[m->jnt_qposadr[joints[i]]];
        const double surface=d->qvel[dof]-r.dq_ref+16*(position-r.q_ref);
        out<<','<<r.q_ref<<','<<r.dq_ref<<','<<r.ddq_ref<<','<<position<<','<<d->qvel[dof]<<','<<d->qfrc_actuator[dof]+d->qfrc_applied[dof]<<','<<surface;}
      out<<'\n';if(step<5000)mj_step(m,d);
      if(d->warning[mjWARN_BADQACC].number || d->warning[mjWARN_BADQPOS].number)throw std::runtime_error("Unstable benchmark");
    }
    mj_deleteData(d);mj_deleteModel(m);
    std::cout<<mode<<" benchmark: saved 5001 real physics samples\n";
  }
}catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}}

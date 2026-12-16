#pragma once
#include <std_srvs/srv/trigger.hpp>
#include <std_msgs/msg/string.hpp>
#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <cmath>
#include <functional>
#include <sstream>
#include <vector>
#include "arm_layout.hpp"

// Thread carriage capture, never a gripper weld. Per-arm services let an
// installer run independently while other arms move or open their grippers.
// Fasteners are discovered from "<bolt>_engage" weld constraints; a bolt named
// "bolt_<prefix>_<i>" belongs to that arm. Only arms with "<prefix>_spindle_joint"
// can drive threads (both arms in the two-arm assembly cells).
class AssemblyControl {
 public:
  using Trigger=std_srvs::srv::Trigger;
  AssemblyControl(rclcpp::Node &node,mjModel *m,mjData *d,std::function<bool(int)> busy)
      :node_(node),m_(m),d_(d),busy_(std::move(busy)),prefixes_(arm_prefixes(m)) {
    speed_scale_=node_.get_parameter("motion_speed_scale").as_double();
    const size_t n=prefixes_.size();
    spindle_.assign(n,-1);motor_.assign(n,-1);current_.assign(n,-1);
    initial_.assign(n,0.);started_.assign(n,0.);active_.assign(n,false);
    for(size_t s=0;s<n;++s){
      const int joint=mj_name2id(m_,mjOBJ_JOINT,(prefixes_[s]+"_spindle_joint").c_str());
      if(joint<0)continue;
      spindle_[s]=joint;motor_[s]=id(mjOBJ_ACTUATOR,prefixes_[s]+"_spindle_motor");spindle_arms_.push_back(static_cast<int>(s));
    }
    if(spindle_arms_.empty())throw std::runtime_error("Assembly requires at least one spindle arm");
    static const std::string tail="_engage";
    for(int e=0;e<m_->neq;++e){
      const char *raw=mj_id2name(m_,mjOBJ_EQUALITY,e);if(!raw)continue;
      const std::string eq(raw);
      if(eq.size()<=tail.size() || eq.compare(eq.size()-tail.size(),tail.size(),tail)!=0)continue;
      Fastener f;f.name=eq.substr(0,eq.size()-tail.size());f.side=-1;
      for(size_t s=0;s<n;++s)if(f.name.rfind("bolt_"+prefixes_[s]+"_",0)==0)f.side=static_cast<int>(s);
      f.body=id(mjOBJ_BODY,f.name);f.guide=id(mjOBJ_BODY,f.name+"_guide");f.weld=e;
      f.depth=id(mjOBJ_JOINT,f.name+"_depth");f.rotation=id(mjOBJ_JOINT,f.name+"_rotation");fasteners_.push_back(f);
    }
    const int tip=mj_name2id(m_,mjOBJ_NUMERIC,"bolt_tip_offset_m");
    if(tip>=0)tip_offset_=m_->numeric_data[m_->numeric_adr[tip]];
    status_=node_.create_publisher<std_msgs::msg::String>("assembly/status",10);
    for(int s=-1;s<static_cast<int>(n);++s){
      if(s>=0 && spindle_[s]<0)continue;
      for(int op=0;op<3;++op){
      const std::string prefix=s<0?"assembly/":"assembly/"+prefixes_[s]+"/";
      const std::string action=op==0?"engage":op==1?"start":"stop";
      services_.push_back(node_.create_service<Trigger>(prefix+action,
        [this,s,op](const std::shared_ptr<Trigger::Request>,std::shared_ptr<Trigger::Response> out){
          const std::vector<int> sides=s<0?spindle_arms_:std::vector<int>{s};
          if(op==0){
            std::vector<int> selected(prefixes_.size(),-1);
            for(int side:sides){
              if(active_[side] || busy_(side)){out->message="Arm must be settled before thread engagement";return;}
              selected[side]=candidate(side,s<0,out->message);if(selected[side]<0)return;
            }
            for(int side:sides)capture(side,selected[side]);
            out->success=true;out->message=s<0?(spindle_arms_.size()==2?"Both aligned fasteners engaged with analytic helical thread guides":"All aligned fasteners engaged with analytic helical thread guides"):"Installer fastener engaged";
          }else if(op==1){
            for(int side:sides)if(active_[side] || current_[side]<0){out->message=s<0?(spindle_arms_.size()==2?"Engage two fasteners first":"Engage all installer fasteners first"):"Engage installer fastener first";return;}
            for(int side:sides){const auto &f=fasteners_[current_[side]];
              if(d_->qpos[m_->jnt_qposadr[f.depth]]>.001){out->message="Thread already inserted; engage a new fastener";return;}}
            for(int side:sides){initial_[side]=d_->qpos[m_->jnt_qposadr[spindle_[side]]];started_[side]=d_->time;active_[side]=true;}
            out->success=true;out->message="Spindle started: 5 turns, 4 mm pitch, 20 mm insertion";
          }else{
            for(int side:sides)stop(side);
            out->success=true;out->message="Requested spindles holding current angles";
          }
        }));
      }
    }
  }
  void update(){for(int s:spindle_arms_)if(active_[s]){
    const double u=std::clamp((d_->time-started_[s])/(duration()/speed_scale_),0.,1.);
    d_->ctrl[motor_[s]]=initial_[s]+10*M_PI*u*u*(3-2*u);
  }}
  bool active()const{return std::any_of(active_.begin(),active_.end(),[](bool a){return a;});}
  static double duration(){return 32.;}
  void publish(){
    std::ostringstream o;o<<"{\"active\":"<<(active()?"true":"false");
    for(int s:spindle_arms_)o<<",\""<<prefixes_[s]<<"_active\":"<<(active_[s]?"true":"false");
    o<<",\"time_s\":"<<d_->time<<",\"fasteners\":[";
    bool comma=false;for(const auto &f:fasteners_){if(comma)o<<',';comma=true;
      o<<"{\"name\":\""<<f.name<<"\",\"engaged\":"<<(d_->eq_active[f.weld]?"true":"false")
        <<",\"depth_m\":"<<d_->qpos[m_->jnt_qposadr[f.depth]]<<",\"rotation_rad\":"<<d_->qpos[m_->jnt_qposadr[f.rotation]]<<'}';}
    o<<"]}";std_msgs::msg::String msg;msg.data=o.str();status_->publish(msg);
  }
 private:
  int candidate(int side,bool paired,std::string &error){
    int selected=-1;double best=1e6;
    for(size_t i=0;i<fasteners_.size();++i){const auto &f=fasteners_[i];
      if(d_->eq_active[f.weld] || (paired && f.side!=side))continue;
      double e=0;for(int k=0;k<3;++k)e+=std::pow(d_->xpos[3*f.body+k]-d_->xpos[3*f.guide+k],2);
      if(e<best){best=e;selected=static_cast<int>(i);}
    }
    if(selected<0 || best>.005*.005){error="Fastener must be within 5 mm of its thread entry";return -1;}
    const auto &f=fasteners_[selected];
    if(d_->xmat[9*f.body+8]<std::cos(.10)){error="Fastener axis is tilted more than 0.10 rad";return -1;}
    double tip_error=0;for(int k=0;k<2;++k){
      const double delta=d_->xpos[3*f.body+k]-tip_offset_*d_->xmat[9*f.body+3*k+2]-d_->xpos[3*f.guide+k];tip_error+=delta*delta;}
    if(tip_error>.0015*.0015){error="Shaft tip must be centered within 1.5 mm of the bore axis";return -1;}
    bool left=false,right=false;const std::string prefix=prefixes_[side]+"_gripper_";
    for(int c=0;c<d_->ncon;++c){const auto &con=d_->contact[c];const int a=m_->geom_bodyid[con.geom1],b=m_->geom_bodyid[con.geom2];
      if(a!=f.body && b!=f.body)continue;
      const char *name=mj_id2name(m_,mjOBJ_BODY,a==f.body?b:a);if(!name)continue;
      const std::string n(name);left|=n.find(prefix+"left_pad")!=std::string::npos;right|=n.find(prefix+"right_pad")!=std::string::npos;}
    if(!left || !right){error="Thread capture requires physical contact with both gripper pads";return -1;}
    return selected;
  }
  void capture(int side,int index){const auto &f=fasteners_[index];mjtNum ip[3],iq[4],p[3],q[4];
    mju_negPose(ip,iq,d_->xpos+3*f.guide,d_->xquat+4*f.guide);mju_mulPose(p,q,ip,iq,d_->xpos+3*f.body,d_->xquat+4*f.body);
    mju_copy(m_->eq_data+mjNEQDATA*f.weld+3,p,3);mju_copy(m_->eq_data+mjNEQDATA*f.weld+6,q,4);
    d_->eq_active[f.weld]=1;current_[side]=index;
  }
  void stop(int s){d_->ctrl[motor_[s]]=d_->qpos[m_->jnt_qposadr[spindle_[s]]];active_[s]=false;}
  int id(int type,const std::string &name){const int i=mj_name2id(m_,type,name.c_str());if(i<0)throw std::runtime_error("Missing assembly object: "+name);return i;}
  struct Fastener{std::string name;int side,body,guide,weld,depth,rotation;};
  rclcpp::Node &node_;mjModel *m_;mjData *d_;std::function<bool(int)> busy_;
  std::vector<std::string> prefixes_;std::vector<int> spindle_arms_;
  std::vector<Fastener> fasteners_;std::vector<int> spindle_,motor_,current_;
  std::vector<double> initial_,started_;std::vector<bool> active_;double speed_scale_=1.,tip_offset_=.045;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  std::vector<rclcpp::Service<Trigger>::SharedPtr> services_;
};

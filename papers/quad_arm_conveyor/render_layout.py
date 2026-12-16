#!/usr/bin/env python3
"""Annotated layout figure: MUJOCO_GL=egl .venv/bin/python papers/quad_arm_conveyor/render_layout.py [vi|en]"""
import json, sys, os, numpy as np, mujoco as mj, matplotlib
from pathlib import Path
os.chdir(Path(__file__).resolve().parents[2])
EN = (sys.argv[1] if len(sys.argv) > 1 else 'vi') == 'en'
matplotlib.use('Agg'); import matplotlib.pyplot as plt
m=mj.MjModel.from_xml_path('install/dual_arm_mujoco/share/dual_arm_mujoco/models/conveyor_scene.xml'); d=mj.MjData(m)
L=json.load(open('src/dual_arm_mujoco/models/conveyor_layout.json'))
HOME=(0.0,-2.0,2.6,-2.17079632679,-1.57079632679,0.0); S=("shoulder_pan","shoulder_lift","elbow","wrist_1","wrist_2","wrist_3")
for p in 'abcd':
  for s,v in zip(S,HOME): d.qpos[m.jnt_qposadr[m.joint(f'{p}_{s}_joint').id]]=v
mj.mj_forward(m,d)
W,H=1400,1000
m.vis.global_.offwidth=W; m.vis.global_.offheight=H
r=mj.Renderer(m,H,W)
opt=mj.MjvOption(); opt.geomgroup[3]=0
def view(az,el,dist,look):
  c=mj.MjvCamera(); c.lookat[:]=look; c.distance=dist; c.azimuth=az; c.elevation=el
  r.update_scene(d,c,opt); img=r.render(); cm=r.scene.camera[0]
  pos=(np.array(cm.pos)); fwd=np.array(cm.forward); up=np.array(cm.up); right=np.cross(fwd,up)
  f=(H/2)/np.tan(np.deg2rad(m.vis.global_.fovy)/2)
  def proj(p):
    v=np.asarray(p)-pos; z=v@fwd; return W/2+f*(v@right)/z, H/2-f*(v@up)/z
  return img,proj
top,P=view(90,-89.9,3.6,[0.1,0,0.8])
persp,_=view(-125,-30,3.8,[0,0,0.85])
fig,ax=plt.subplots(1,2,figsize=(20,7.4))
ax[0].imshow(top); ax[0].set_title(('Top view — the belt runs left to right' if EN else 'Nhìn từ trên xuống — băng tải chạy từ trái sang phải'),fontsize=13)
for p,info in L['arms'].items():
  u,v=P(info['base_xyz']); off=-110 if info['side']=='back' else 110; du=-150 if info['base_xyz'][0]<0 else 150
  ax[0].annotate(f"{'Arm' if EN else 'Tay'} {p.upper()}\n({info['base_xyz'][0]:+.2f}, {info['base_xyz'][1]:+.2f}) m",(u,v),xytext=(u+du,v+off),ha='center',va='center',fontsize=12,fontweight='bold',color='white',
    bbox=dict(boxstyle='round',fc='#1f4e79',ec='none'),arrowprops=dict(arrowstyle='->',color='#1f4e79',lw=2))
for pos,txt,dv in [([-1.6,0,0.8],('Infeed' if EN else 'Đầu vào'),-70),([1.6,0,0.8],('Outfeed' if EN else 'Đầu ra'),-70),([1.8,0,0.62],('Reject bin' if EN else 'Thùng loại'),80)]:
  u,v=P(pos); ax[0].annotate(txt,(u,v),xytext=(u,v+dv),ha='center',fontsize=11,bbox=dict(boxstyle='round',fc='white',ec='gray'),arrowprops=dict(arrowstyle='->',color='gray'))
u0,v0=P([-1.25,0,0.8]); u1,v1=P([-0.85,0,0.8]); ax[0].annotate('',(u1,v1),(u0,v0),arrowprops=dict(arrowstyle='-|>',color='orange',lw=4))
for y in (0.62,-0.62):
  u,v=P([0,y,0.86]); ax[0].text(u,v+(-85 if y>0 else 85),('4 bins: red · blue · green · yellow' if EN else '4 thùng: đỏ · xanh dương · xanh lá · vàng'),ha='center',fontsize=10,bbox=dict(boxstyle='round',fc='white',ec='gray',alpha=.9))
ax[1].imshow(persp); ax[1].set_title(('Perspective view (all four arms at home)' if EN else 'Góc nhìn phối cảnh (4 tay ở tư thế home)'),fontsize=13)
for a in ax: a.axis('off')
plt.tight_layout(); plt.savefig('results/quad_arm_conveyor/layout' + ('_en' if EN else '') + '.png',dpi=100,facecolor='white'); print('saved')

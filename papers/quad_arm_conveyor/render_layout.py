#!/usr/bin/env python3
"""Annotated layout figure: MUJOCO_GL=egl .venv/bin/python papers/quad_arm_conveyor/render_layout.py [vi|en]"""
import json, sys, os, numpy as np, mujoco as mj, matplotlib
from pathlib import Path
os.chdir(Path(__file__).resolve().parents[2])
EN = (sys.argv[1] if len(sys.argv) > 1 else 'en') == 'en'
matplotlib.use('Agg'); import matplotlib.pyplot as plt
m=mj.MjModel.from_xml_path(os.path.abspath('install/dual_arm_mujoco/share/dual_arm_mujoco/models/conveyor_scene_bins.xml')); d=mj.MjData(m)   # nested include: needs a full path
L=json.load(open('src/dual_arm_mujoco/models/conveyor_layout.json'))
HOME=(0.0,-2.0,2.6,-2.17079632679,-1.57079632679,0.0); S=("shoulder_pan","shoulder_lift","elbow","wrist_1","wrist_2","wrist_3")
for p in 'abcd':
  for s,v in zip(S,HOME): d.qpos[m.jnt_qposadr[m.joint(f'{p}_{s}_joint').id]]=v
# Some items on the belt and in the bins; a bin holds at most three in the paper's runs.
items=[m.body(i).name for i in range(m.nbody) if m.body(i).name.startswith('item_')]
def place(shape_color,xyz):
  name=next(n for n in items if n.endswith(shape_color)); items.remove(name)
  a=m.jnt_qposadr[m.joint(name+'_free').id]; d.qpos[a:a+3]=xyz
for name,x,y in (('red_box',-1.15,.05),('blue_cylinder',-.62,-.07),('green_sphere',-.12,.06),('yellow_box',.34,-.04),('red_cylinder',.86,.07),('blue_box',1.28,-.05)):
  place(name,(x,y,.831))
for color,x in (('red',-.255),('blue',-.085),('green',.085),('yellow',.255)):
  for side in (-.62,.62):
    place(color+'_box',(x-.02,side-.04,.749)); place(color+'_cylinder',(x+.02,side+.045,.751))
mj.mj_forward(m,d)
W,H=1400,1000
m.vis.global_.offwidth=W; m.vis.global_.offheight=H
r=mj.Renderer(m,H,W,max_geom=4000)
opt=mj.MjvOption(); opt.geomgroup[3]=0
def view(az,el,dist,look):
  c=mj.MjvCamera(); c.lookat[:]=look; c.distance=dist; c.azimuth=az; c.elevation=el
  r.update_scene(d,c,opt); img=r.render(); cm=r.scene.camera[0]
  pos=(np.array(cm.pos)); fwd=np.array(cm.forward); up=np.array(cm.up); right=np.cross(fwd,up)
  f=(H/2)/np.tan(np.deg2rad(m.vis.global_.fovy)/2)
  def proj(p):
    v=np.asarray(p)-pos; z=v@fwd; return W/2+f*(v@right)/z, H/2-f*(v@up)/z
  return img,proj
top,P=view(90,-89.9,4.75,[0,0,0.8])
persp,_=view(125,-31,4.7,[0,0,0.75])
fig,ax=plt.subplots(1,2,figsize=(7.16,2.75))
ax[0].imshow(top); ax[0].set_title(('(a) Top view' if EN else 'Nhìn từ trên xuống — băng tải chạy từ trái sang phải'),fontsize=8)
label=dict(ha='center',va='center',fontsize=7.5,color='#191919',bbox=dict(boxstyle='round,pad=.25',fc='white',ec='none',alpha=.92))
def tag(xyz,dx,dy,text):
  u,v=P(xyz); ax[0].text(u+dx,v+dy,text,**label)
for p,info in L['arms'].items():
  tag(info['base_xyz'],-150 if info['base_xyz'][0]<0 else 150,0,f"{'Arm' if EN else 'Tay'} {p.upper()}")
for y in (0.62,-0.62): tag([0,y,0.86],0,-95 if y>0 else 95,'Bins' if EN else 'Thùng')
tag([1.75,0,0.62],60,125,'Reject bin' if EN else 'Thùng loại'); tag([-2.3,0,0.45],0,-175,'Item store' if EN else 'Kho vật')
tag([-1.78,0,1.8],30,215,'Camera frame' if EN else 'Khung camera'); tag([2.25,1.85,0.16],0,0,'Fence' if EN else 'Rào'); tag([0,-1.3,0.7],0,0,'Slide rails' if EN else 'Ray trượt')
u0,v0=P([-0.25,0,0.8]); u1,v1=P([0.3,0,0.8]); ax[0].annotate('',(u1,v1),(u0,v0),arrowprops=dict(arrowstyle='-|>',color='#d62728',lw=2))
ax[1].imshow(persp); ax[1].set_title(('(b) Perspective view' if EN else 'Góc nhìn phối cảnh (4 tay ở tư thế home)'),fontsize=8)
for a in ax: a.axis('off')
fig.subplots_adjust(left=.004,right=.996,bottom=.01,top=.92,wspace=.02); plt.savefig('results/quad_arm_conveyor/layout' + ('_en' if EN else '') + '.png',dpi=400,facecolor='white'); print('saved')

#!/usr/bin/env python3
"""Generate an assembly fixture with actual bores and reduced helical constraints."""
from pathlib import Path
import json
import math
import xml.etree.ElementTree as E

ROOT = Path(__file__).resolve().parents[2]
MODELS = ROOT / 'src/dual_arm_mujoco/models'
PITCH = 0.004
DEPTH = 0.020
TOP = 0.88
HEAD_Z = TOP + 0.045

def element(parent, tag, **attrs):
    return E.SubElement(parent, tag, {k: str(v) for k, v in attrs.items()})

def collar(parent, x, y, z, inner, outer, half, color):
    # Tangential boxes leave a real circular bore; collision is enabled.
    n = 16
    radial = (outer-inner)/2
    radius = (inner+outer)/2
    for j in range(n):
        a = 2*math.pi*j/n
        element(parent, 'geom', type='box', pos=f'{x+radius*math.cos(a)} {y+radius*math.sin(a)} {z}',
                size=f'{radial} {inner*math.tan(math.pi/n)+0.0002} {half}', euler=f'0 0 {a}', rgba=color)

root = E.parse(MODELS/'scene.xml').getroot()
root.set('model', 'Dual UR10e fastener assembly — reduced helical threads')
root.find('asset/model').set('file','ur10e_with_spindle.xml')
root.find("asset/material[@name='table_mat']").set('rgba','0.18 0.21 0.24 1')
root.find('visual/global').set('azimuth','100')
root.find('visual/global').set('elevation','-40')
world = root.find('worldbody')
for child in list(world):
    if child.tag=='site' or (child.tag=='body' and child.find('freejoint') is not None):
        world.remove(child)
asset = root.find('asset')
verts=[]
for z in (-.025,.025):
    for j in range(6):
        a=j*math.pi/3
        verts.extend((.034641*math.cos(a),.034641*math.sin(a),z))
element(asset,'mesh',name='hex_head',vertex=' '.join(map(str,verts)))
# Central white fixture: strips surround six real through holes.
fixture=element(world,'body',name='fixture')
# Plate spans x ±0.40 and y [-.43,.37], top at .88, bottom at .82.
# Two longitudinal lanes with an 11 mm bore, split into tiles around every hole.
xs=(-.23,.23); ys=(.22,-.03,-.28); r=.012
for xa,xb in [(-.40,-.23-r),(-.23+r,.23-r),(.23+r,.40)]:
    element(fixture,'geom',type='box',pos=f'{(xa+xb)/2} -.03 .85',size=f'{(xb-xa)/2} .40 .03',rgba='.83 .86 .89 1')
for x in xs:
    bounds=[-.43]+sorted([v for y in ys for v in (y-r,y+r)])+[.37]
    for k in range(0,len(bounds)-1,2):
        a,b=bounds[k:k+2]
        element(fixture,'geom',type='box',pos=f'{x} {(a+b)/2} .85',size=f'{r} {(b-a)/2} .03',rgba='.83 .86 .89 1')
for x in xs:
    for y in ys:
        collar(fixture,x,y,.85,.0105,.012,.03,'.60 .64 .68 1')
# Rear supply tray. Screws rest on their tips, stabilized by shallow guide bores.
supply=element(world,'body',name='supply_rack')
element(supply,'geom',type='box',pos='0 .60 .84',size='.62 .09 .04',rgba='.28 .31 .35 1')
equality=element(root,'equality')
tasks=[]
for i,y in enumerate(ys,1):
    for side,sign in [('left',-1),('right',1)]:
        name=f'bolt_{side}_{i}'; x=sign*(.1+.2*(i-1)); destx=sign*.23
        collar(supply,x,.6,.886,.009,.016,.006,'.55 .58 .63 1')
        bolt=element(world,'body',name=name,pos=f'{x} .6 .925')
        element(bolt,'freejoint',name=name+'_free')
        element(bolt,'geom',name=name+'_head',type='mesh',mesh='hex_head',mass='.08',
                rgba=('.85 .49 .10 1' if side=='left' else '.50 .63 .75 1'),friction='1.2 .015 .002',condim='6')
        element(bolt,'geom',name=name+'_shaft',type='cylinder',pos='0 0 -.035',size='.008 .010',mass='.012',rgba='.5 .53 .58 1')
        # A visible stripe makes rotation apparent; decorative only.
        element(bolt,'geom',type='box',pos='.014 0 .0255',size='.013 .002 .0005',rgba='.08 .08 .08 1',contype='0',conaffinity='0',mass='0')
        for j in range(80):
            a=j*2*math.pi/16; b=(j+1)*2*math.pi/16
            z1=-.045+j*.004/16; z2=-.045+(j+1)*.004/16
            element(bolt,'geom',type='capsule',fromto=f'{.008*math.cos(a)} {.008*math.sin(a)} {z1} {.008*math.cos(b)} {.008*math.sin(b)} {z2}',size='.00045',rgba='.7 .72 .75 1',contype='0',conaffinity='0',mass='0')
        guide=element(world,'body',name=name+'_guide',pos=f'{destx} {y} {HEAD_Z}',gravcomp='1')
        element(guide,'joint',name=name+'_depth',type='slide',axis='0 0 -1',range=f'0 {DEPTH}',damping='.1',armature='.001')
        element(guide,'joint',name=name+'_rotation',type='hinge',axis='0 0 -1',limited='false',frictionloss='.015',damping='.001',armature='.0001')
        element(guide,'inertial',pos='0 0 0',mass='.01',diaginertia='.00001 .00001 .00001')
        element(equality,'joint',name=name+'_helix',joint1=name+'_depth',joint2=name+'_rotation',polycoef=f'0 {PITCH/(2*math.pi)} 0 0 0',solref='.004 1',solimp='.9999 .9999 .001')
        element(equality,'weld',name=name+'_engage',body1=name+'_guide',body2=name,active='false',relpose='0 0 0 1 0 0 0',solref='.008 1',torquescale='1')
        element(world,'site',name=name+'_target',pos=f'{destx} {y} {HEAD_Z-.032}',type='sphere',size='.003',rgba='.15 .75 .30 .6')
        tasks.append({'arm':side,'object':name,'target_site':name+'_target'})
element(root,'custom')
for name,value in [('thread_pitch_m',PITCH),('thread_depth_m',DEPTH)]:
    element(root.find('custom'),'numeric',name=name,data=value)
E.indent(root)
E.ElementTree(root).write(MODELS/'assembly_scene.xml',encoding='unicode',xml_declaration=True)
(MODELS/'assembly_tasks.json').write_text(json.dumps({'thread_model':'reduced helical constraint; not resolved thread contact','pitch_m':PITCH,'depth_m':DEPTH,'tasks':tasks},indent=2)+'\n')
print('Generated six-fastener assembly scene')

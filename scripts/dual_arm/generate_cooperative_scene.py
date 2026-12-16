#!/usr/bin/env python3
"""Dedicated feeder tray and physical one-part handoff nest; original scene is preserved."""
from pathlib import Path
import json,math
import xml.etree.ElementTree as E
ROOT=Path(__file__).resolve().parents[2];MODELS=ROOT/'src/dual_arm_mujoco/models'
root=E.parse(MODELS/'assembly_scene.xml').getroot();root.set('model','Cooperative UR10e feeder + installer')
world=root.find('worldbody');supply=world.find("body[@name='supply_rack']")
for g in list(supply):supply.remove(g)
E.SubElement(supply,'geom',type='box',pos='0 .63 .84',size='.66 .15 .04',rgba='.28 .31 .35 1')
def collar(x,y,color):
 for i in range(16):
  a=i*math.pi/8;r=.0125
  E.SubElement(supply,'geom',type='box',pos=f'{x+r*math.cos(a)} {y+r*math.sin(a)} .886',
    size=f'.0035 {.009*math.tan(math.pi/16)+.0002} .006',euler=f'0 0 {a}',rgba=color)
tasks=json.loads((MODELS/'assembly_tasks.json').read_text())
for i,task in enumerate(tasks['tasks']):
 x=(-.62,-.46,-.30)[i%3];y=(.52,.74)[i//3]
 world.find(f"body[@name='{task['object']}']").set('pos',f'{x} {y} .925')
 collar(x,y,'.55 .58 .63 1');task.update(feeder='left',installer='right')
collar(-.18,.74,'.10 .65 .35 1')
E.SubElement(world,'site',name='handoff_bolt_center',pos='-.18 .74 .925',size='.006',rgba='.1 .8 .3 .5')
E.SubElement(world,'geom',type='box',pos='-.18 .74 .8805',size='.055 .055 .0005',rgba='.1 .65 .35 .45',contype='0',conaffinity='0')
tasks.update(workflow='feeder_installer',handoff_site='handoff_bolt_center',buffer_capacity=1)
E.indent(root);E.ElementTree(root).write(MODELS/'cooperative_scene.xml',encoding='unicode',xml_declaration=True)
(MODELS/'cooperative_tasks.json').write_text(json.dumps(tasks,indent=2)+'\n')
print('Generated feeder tray and one-slot physical handoff nest')

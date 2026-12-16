"""Dedicated supply/handoff scene must preserve real free-body manipulation."""
import json,unittest
from pathlib import Path
import mujoco as mj
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
MODELS=ROOT/'install/dual_arm_mujoco/share/dual_arm_mujoco/models'

class CooperativeScene(unittest.TestCase):
    def test_six_free_bolts_feed_one_supported_handoff_nest(self):
        m=mj.MjModel.from_xml_path(str(MODELS/'cooperative_scene.xml'));d=mj.MjData(m);mj.mj_forward(m,d)
        tasks=json.loads((MODELS/'cooperative_tasks.json').read_text())
        self.assertEqual(tasks['buffer_capacity'],1);self.assertEqual(len(tasks['tasks']),6)
        handoff=d.site_xpos[m.site(tasks['handoff_site']).id]
        rack=m.body('supply_rack').id
        base=next(g for g in range(m.body_geomadr[rack],m.body_geomadr[rack]+m.body_geomnum[rack]) if m.geom_size[g,0]>.5)
        self.assertLess(abs(handoff[0]-d.geom_xpos[base,0]),m.geom_size[base,0]-.03)
        self.assertLess(abs(handoff[1]-d.geom_xpos[base,1]),m.geom_size[base,1]-.01)
        targets=set()
        for task in tasks['tasks']:
            name=task['object'];b=m.body(name).id;j=m.body_jntadr[b];point=d.xpos[b]
            self.assertEqual(int(m.jnt_type[j]),int(mj.mjtJoint.mjJNT_FREE))
            self.assertFalse(d.eq_active[m.equality(name+'_engage').id])
            self.assertEqual(task['feeder'],'left');self.assertEqual(task['installer'],'right')
            self.assertLess(point[0],handoff[0]);self.assertGreater(np.linalg.norm(point[:2]-handoff[:2]),.09)
            targets.add(task['target_site'])
        self.assertEqual(len(targets),6)

if __name__=='__main__':unittest.main()

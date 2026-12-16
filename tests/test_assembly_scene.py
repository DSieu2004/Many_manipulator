"""Physics regressions for the assembly-specific thread and fixture geometry."""
from pathlib import Path
import sys
import unittest
import mujoco as mj
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/dual_arm_mujoco/planner'))
from scene_model import HOME,arm_names

SCENE=ROOT/'install/dual_arm_mujoco/share/dual_arm_mujoco/models/assembly_scene.xml'

class AssemblyPhysics(unittest.TestCase):
    def setUp(self):
        self.m=mj.MjModel.from_xml_path(str(SCENE))
        self.d=mj.MjData(self.m)
        for side in ('left','right'):
            for name,q in zip(arm_names(side),HOME):
                j=self.m.joint(name).id
                self.d.qpos[self.m.jnt_qposadr[j]]=q
                self.d.ctrl[self.m.actuator(name.removesuffix('_joint')).id]=q
        mj.mj_forward(self.m,self.d)

    def test_free_fasteners_and_real_bores(self):
        m,d=self.m,self.d
        self.assertEqual(m.nu,16)
        for side in ('left','right'):
            self.assertFalse(m.jnt_limited[m.joint(side+'_spindle_joint').id])
            for i in range(1,4):
                name=f'bolt_{side}_{i}'
                self.assertFalse(d.eq_active[m.equality(name+'_engage').id])
                self.assertEqual(int(m.jnt_type[m.joint(name+'_free').id]),int(mj.mjtJoint.mjJNT_FREE))
                # Set up a seated bolt to check that the actual shaft fits the bore.
                body=m.body(name).id;guide=m.body(name+'_guide').id
                address=m.jnt_qposadr[m.body_jntadr[body]]
                d.qpos[address:address+3]=d.xpos[guide]-[0,0,.02]
        mj.mj_forward(m,d)
        for con in d.contact:
            bodies=[m.body(int(m.geom_bodyid[g])).name for g in (con.geom1,con.geom2)]
            if 'fixture' in bodies and any(b.startswith('bolt_') for b in bodies):
                self.assertGreater(con.dist,-.0002,bodies)

    def test_thread_rotation_produces_feed(self):
        m,d=self.m,self.d
        name='bolt_left_1';body=m.body(name).id;guide=m.body(name+'_guide').id
        addr=m.jnt_qposadr[m.body_jntadr[body]]
        d.qpos[addr:addr+3]=d.xpos[guide]
        # A unit-test initial condition, not a manipulation operation.
        d.eq_active[m.equality(name+'_engage').id]=1
        arm_dofs=[m.jnt_dofadr[m.joint(n).id] for s in ('left','right') for n in arm_names(s)]
        for _ in range(1000):
            mj.mj_forward(m,d)
            d.qfrc_applied[arm_dofs]=d.qfrc_bias[arm_dofs]
            d.xfrc_applied[body,5]=-.03
            mj.mj_step(m,d)
        depth=d.qpos[m.jnt_qposadr[m.joint(name+'_depth').id]]
        angle=d.qpos[m.jnt_qposadr[m.joint(name+'_rotation').id]]
        self.assertGreater(angle,1.)
        self.assertGreater(depth,.001)
        self.assertLess(abs(depth-.004*angle/(2*np.pi)),.0001)
        self.assertFalse(d.warning.number.any())

if __name__=='__main__':unittest.main()

class GeometryFastPath(unittest.TestCase):
    def test_collision_only_matches_full_forward_for_bore_contacts(self):
        m=mj.MjModel.from_xml_path(str(SCENE))
        fast,full=mj.MjData(m),mj.MjData(m)
        for side in ('left','right'):
            for name,q in zip(arm_names(side),HOME):
                j=m.joint(name).id
                full.qpos[m.jnt_qposadr[j]]=q
        bolt=m.body('bolt_right_1').id;adr=m.jnt_qposadr[m.body_jntadr[bolt]]
        full.qpos[adr:adr+7]=[.233,.22,.918,1,0,0,0]
        fast.qpos[:]=full.qpos
        mj.mj_forward(m,full)
        mj.mj_kinematics(m,fast);mj.mj_collision(m,fast)
        def contacts(d):return sorted((c.geom1,c.geom2,round(c.dist,9)) for c in d.contact)
        self.assertEqual(contacts(fast),contacts(full))
        self.assertTrue(any(m.geom_bodyid[c.geom1]==bolt or m.geom_bodyid[c.geom2]==bolt for c in full.contact))

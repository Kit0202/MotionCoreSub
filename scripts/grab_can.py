"""Standing tabletop pickup with the supplied articulated G1 hand.

Run with --headless for repeatable physics validation, or without it for a viewer.
The can is a free body. No weld, attachment, root pinning or support force is used.
"""
from pathlib import Path
from types import SimpleNamespace
import argparse
import copy
from collections import deque
import json
import sys
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from backend.standing import StandingController
from backend.can_catalog import CAN_TYPES, FONT


class CanPickup:
    TABLE_TOP = .85
    CAN_CENTER = np.array([.40, -.18, TABLE_TOP+.059])
    GRIP_OFFSET = np.array([.13, .04, 0.])

    # Spaced tabletop pairs on either side of the robot.
    CAN_POSITIONS = {'cola':(.40,-.23), 'tuna':(.40,-.07),
                     '100plus':(.35,.10), 'pepsi':(.40,.23)}

    DELIVERY_OFFSET = -.72

    def __init__(self, can_type='cola', *, multi_cans=False, conveyor=False):
        self.multi_cans = multi_cans
        if can_type not in CAN_TYPES:
            raise ValueError('Unknown can type: '+str(can_type))
        self.spec = CAN_TYPES[can_type]
        self.can_type = can_type
        self.CAN_CENTER = np.array([.40, -.18, self.TABLE_TOP+self.spec.half_height+.0015])
        self.GRIP_OFFSET = np.array(self.spec.grip_offset)
        root = ET.parse(ROOT/'models/unitree_g1/g1_with_hands.xml').getroot()
        root.find('compiler').set('meshdir', str(ROOT/'models/unitree_g1/assets'))
        root.find('option').set('timestep', '.002')
        root.find('option').set('iterations', '100')
        key = root.find('keyframe')
        if key is not None:
            root.remove(key)
        for index, actuator in enumerate(root.find('actuator')):
            if index < 12:
                actuator.tag = 'motor'
                actuator.attrib.clear()
                names = [s+'_'+j+'_joint' for s in ('left','right') for j in
                         ('hip_pitch','hip_roll','hip_yaw','knee','ankle_pitch','ankle_roll')]
                actuator.set('name', names[index]); actuator.set('joint', names[index])
            else:
                actuator.set('kp', '8' if 'hand_' in actuator.get('name', '') else '80')
                actuator.set('dampratio', '1')
        for joint in root.iter('joint'):
            if 'hand_' in joint.get('name', ''):
                joint.set('armature', '.0001'); joint.set('frictionloss', '.01')
                joint.set('damping', '.02')
        for body in root.iter('body'):
            if 'hand_' in body.get('name', ''):
                for geom in body.findall('geom'):
                    if geom.get('class') == 'collision':
                        geom.set('friction', '1.2 .02 .001'); geom.set('condim', '4')
        visual = ET.SubElement(root, 'visual')
        ET.SubElement(visual, 'headlight', ambient='.25 .25 .25', diffuse='.7 .7 .7')
        ET.SubElement(root.find('asset'), 'texture', type='skybox', builtin='gradient',
                      rgb1='.3 .5 .7', rgb2='.05 .08 .12', width='512', height='3072')
        # Head-mounted RGB-D camera: render RGB and metric depth from one pose.
        direction = np.array([.27, -.03 if multi_cans else -.18, -.37])
        direction /= np.linalg.norm(direction)
        right = np.cross(direction, [0., 0., 1.])
        right /= np.linalg.norm(right)
        up = np.cross(right, direction)
        torso = next(body for body in root.iter('body') if body.get('name') == 'torso_link')
        ET.SubElement(torso, 'camera', name='can_camera', pos='.13 0 .43',
                      xyaxes=' '.join(map(str, np.r_[right,up])), fovy='75' if multi_cans else '60')
        world = root.find('worldbody')
        ET.SubElement(world, 'geom', name='floor', type='plane', size='0 0 .1', rgba='.18 .23 .28 1')
        self._add_table(world, 'table', 0.)
        if conveyor:
            self._add_table(world, 'delivery_table', self.DELIVERY_OFFSET, half_width=.29)
            self.SORT_XY = {kind: (x, y+self.DELIVERY_OFFSET) for kind, (x, y) in self.SORT_XY.items()}
        self.support_geom_name = 'table'
        can = ET.SubElement(world, 'body', name='cola_can', pos=' '.join(map(str,self.CAN_CENTER)))
        ET.SubElement(can, 'freejoint', name='can_free')
        ET.SubElement(can, 'geom', name='can', type='cylinder', size=f'{self.spec.radius} {self.spec.half_height}', mass=str(self.spec.mass),
                      rgba=' '.join(map(str,self.spec.rgba)), friction='1.2 .02 .001', condim='4', solref='.008 1')
        for index, z in enumerate([-self.spec.half_height,self.spec.half_height]):
            ET.SubElement(can, 'geom', name=f'can_rim_{index}', type='cylinder', size=f'{self.spec.radius} .001', pos=f'0 0 {z}',
                          rgba='.8 .8 .82 1', contype='0', conaffinity='0', mass='.001')
        for index in range(7*3*5):
            ET.SubElement(can, 'geom', name=f'can_label_{index}', type='box',
                          size='.0004 .001 .001', rgba='1 1 1 0',
                          contype='0', conaffinity='0', density='0')
        if multi_cans:
            for kind in CAN_TYPES:
                if kind == 'cola':
                    continue
                other = copy.deepcopy(can)
                for element in other.iter():
                    if 'name' in element.attrib:
                        element.set('name',kind+'_'+element.get('name'))
                world.append(other)
        self.model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
        self.data = mujoco.MjData(self.model)
        m,d = self.model,self.data
        self.ctrl = np.zeros(m.nu)
        for side, sign in [('left',1),('right',-1)]:
            for joint, angle in [('shoulder_pitch',.1),('shoulder_roll',.12*sign),('elbow',1.05)]:
                aid = m.actuator(side+'_'+joint+'_joint').id
                self.ctrl[aid] = angle
                d.qpos[m.jnt_qposadr[m.actuator_trnid[aid,0]]] = angle
        self.rest_arms={side:np.array([self.ctrl[m.actuator(side+'_'+j+'_joint').id] for j in
            ('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow','wrist_roll','wrist_pitch','wrist_yaw')]) for side in ('left','right')}
        d.ctrl[:] = self.ctrl
        mujoco.mj_forward(m,d)
        self.standing = StandingController(SimpleNamespace(model=m,data=d))
        self.k = mujoco.MjData(m)
        self.arm_names = ['right_'+j+'_joint' for j in
                         ('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow','wrist_roll','wrist_pitch','wrist_yaw')]
        self.arm_a = np.array([m.actuator(n).id for n in self.arm_names])
        self.arm_j = m.actuator_trnid[self.arm_a,0]
        self.arm_q,self.arm_v = m.jnt_qposadr[self.arm_j],m.jnt_dofadr[self.arm_j]
        self.arm_side = 'right'
        self.hand = m.body('right_wrist_yaw_link').id
        self.can_body,self.can_geom = m.body('cola_can').id,m.geom('can').id
        self.jp,self.jr = np.zeros((3,m.nv)),np.zeros((3,m.nv))
        self.raise_hand = np.array([.10, -.30, 1.02])
        self.pre = self.CAN_CENTER-self.GRIP_OFFSET+np.array([0,-.10,.03])
        self.reach = self.CAN_CENTER-self.GRIP_OFFSET
        self.lift = self.reach+np.array([0,0,.13])
        self.initial_hand = d.xpos[self.hand].copy()
        self.max_height = self.CAN_CENTER[2]
        self.state = 'SETTLE'
        self.success = False
        self.samples = []
        self._hold_ticks = 0
        self.close_contacts = deque(maxlen=100)
        self.failure = None
        self.wrist_target = None
        if multi_cans:
            for kind in CAN_TYPES:
                self.configure_can(kind)
            self.select_target(can_type)
        else:
            self.configure_can(can_type)

    def _add_table(self, world, name, y, *, half_width=.34):
        ET.SubElement(world, 'geom', name=name, type='box',
                      pos=f'.58 {y} {self.TABLE_TOP-.025}', size=f'.28 {half_width} .025',
                      rgba='.45 .28 .12 1', friction='1 .01 .001')
        leg_height = (self.TABLE_TOP-.05)/2
        for x in (.34, .82):
            for leg_y in (y-half_width+.05, y+half_width-.05):
                ET.SubElement(world, 'geom', type='box', pos=f'{x} {leg_y} {leg_height}',
                              size=f'.025 .025 {leg_height}', rgba='.25 .25 .25 1')

    def can_name(self, name):
        return self.can_type+'_'+name if self.multi_cans and self.can_type != 'cola' else name

    def select_target(self, can_type):
        """Bind contact verification to the requested object without moving any object."""
        if can_type not in CAN_TYPES:
            raise ValueError('Unknown can type')
        self.can_type = can_type
        self.spec = CAN_TYPES[can_type]
        self.can_body = self.model.body(self.can_name('cola_can')).id
        self.can_geom = self.model.geom(self.can_name('can')).id
        xy = self.CAN_POSITIONS[can_type] if self.multi_cans else (.40,-.18)
        self.CAN_CENTER = np.array([*xy,self.TABLE_TOP+self.spec.half_height+.0015])
        self.set_vision_target(can_type,self.CAN_CENTER)
        self.max_height = self.CAN_CENTER[2]

    def configure_can(self, can_type):
        """Reconfigure at a scene reset; retain the model and viewer data objects."""
        if can_type not in CAN_TYPES:
            raise ValueError('Unknown can type: '+str(can_type))
        spec = CAN_TYPES[can_type]
        m,d = self.model,self.data
        self.select_target(can_type)
        self.grasp_spec = spec
        self.GRIP_OFFSET = np.asarray(spec.grip_offset)
        self.pre = self.CAN_CENTER-self.GRIP_OFFSET+np.array([0,-.10,.03])
        self.reach = self.CAN_CENTER-self.GRIP_OFFSET
        self.lift = self.reach+np.array([0,0,.13])
        m.geom_size[self.can_geom,:2] = [spec.radius,spec.half_height]
        for index,z in enumerate([-spec.half_height,spec.half_height]):
            geom = m.geom(self.can_name(f'can_rim_{index}')).id
            m.geom_size[geom,:2] = [spec.radius,.001]
            m.geom_pos[geom,:] = [0,0,z]
        radius,h = spec.radius,spec.half_height*2
        lateral = spec.mass*(3*radius*radius+h*h)/12+2*.001*(radius*radius/4+.002**2/12+spec.half_height**2)
        axial = (spec.mass+.002)*radius*radius/2
        m.body_mass[self.can_body] = spec.mass+.002
        m.body_inertia[self.can_body] = [lateral,lateral,axial]
        m.body_iquat[self.can_body] = [1,0,0,0]
        m.geom_rgba[self.can_geom] = spec.rgba
        can_q = m.joint(self.can_name('can_free')).qposadr[0]
        m.qpos0[can_q:can_q+3] = self.CAN_CENTER
        for index in range(7*3*5):
            m.geom_rgba[m.geom(self.can_name(f'can_label_{index}')).id,3] = 0
        pixel = min(.0028, spec.radius*1.25/(len(spec.text)*4))
        label_color = [.02,.15,.45,1.] if can_type in {'100plus','tuna'} else [1.,1.,1.,1.]
        for letter,char in enumerate(spec.text):
            for row,line in enumerate(FONT[char].split('/')):
                for col,value in enumerate(line):
                    geom = m.geom(self.can_name(f'can_label_{letter*15+row*3+col}')).id
                    y = -((len(spec.text)*4-2)/2-letter*4-col)*pixel
                    m.geom_pos[geom] = [(radius*radius-y*y)**.5+.0004,y,(2-row)*pixel]
                    m.geom_size[geom] = [.0004,pixel*.43,pixel*.43]
                    m.geom_rgba[geom] = label_color if value=='1' else [0,0,0,0]
        mujoco.mj_setConst(m,self.k)
        d.qpos[can_q:can_q+3] = self.CAN_CENTER
        mujoco.mj_forward(m,d)
        self.standing = StandingController(self)
        self.max_height = self.CAN_CENTER[2]

    def set_vision_target(self, can_type, position):
        """Plan the wrist and fingers from camera estimates, independently of scene selection."""
        self.grasp_spec = CAN_TYPES[can_type]
        center = np.asarray(position, dtype=float)
        self.pick_position = center.copy()
        side = 'left' if self.multi_cans and center[1] > 0 else 'right'
        changed = side != self.arm_side
        self.arm_side = side
        m = self.model
        self.arm_names = [side+'_'+j+'_joint' for j in
            ('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow','wrist_roll','wrist_pitch','wrist_yaw')]
        self.arm_a = np.array([m.actuator(n).id for n in self.arm_names])
        self.arm_j = m.actuator_trnid[self.arm_a,0]
        self.arm_q,self.arm_v = m.jnt_qposadr[self.arm_j],m.jnt_dofadr[self.arm_j]
        self.hand = m.body(side+'_wrist_yaw_link').id
        sign = -1 if side == 'left' else 1
        angle = -.2*sign if self.multi_cans and can_type=='tuna' else 0.
        c,s = np.cos(angle),np.sin(angle)
        self.hand_rotation = np.array([[1,0,0],[0,c,-s],[0,s,c]])
        offset = np.asarray(self.grasp_spec.grip_offset)*[1,sign,1]
        self.reach = center-offset
        self.raise_hand = np.array([.10,-.30*sign,1.02])
        self.pre = self.reach+np.array([0,0,.15] if self.multi_cans else [0,-.10*sign,.03])
        self.lift = self.reach+np.array([0,0,.13])
        self.wrist_target = None
        self.place_phase = None
        self.approach_poses=[]
        self.initial_arm=self.data.qpos[self.arm_q].copy()
        # The left wrist solve near the hip can enter an inverted IK branch.
        # Lift that empty arm through an elbow-down joint posture first.
        self.raise_pose=np.array([-.4,-.3,-.9,-.7,-.3,1.1,1.1])*[1,sign,sign,1,sign,1,sign]
        if changed:
            self.initial_hand = self.data.xpos[self.hand].copy()

    def ik(self, target, *, bounded=False):
        m,k,d = self.model,self.k,self.data
        k.qpos[:] = d.qpos
        if bounded:
            from scipy.optimize import lsq_linear
            k.qpos[self.arm_q]=np.clip(k.qpos[self.arm_q],m.jnt_range[self.arm_j,0]+.001,m.jnt_range[self.arm_j,1]-.001)
        for _ in range(12):
            mujoco.mj_kinematics(m,k);mujoco.mj_comPos(m,k)
            mujoco.mj_jacBody(m,k,self.jp,self.jr,self.hand)
            R = k.xmat[self.hand].reshape(3,3)
            orientation = .5*sum((np.cross(R[:,i],self.hand_rotation[:,i]) for i in range(3)),np.zeros(3))
            if bounded:
                qa,qb,qi,qe=np.zeros(4),np.zeros(4),np.zeros(4),np.zeros(4)
                mujoco.mju_mat2Quat(qa,self.hand_rotation.ravel())
                mujoco.mju_mat2Quat(qb,R.ravel())
                mujoco.mju_negQuat(qi,qb)
                mujoco.mju_mulQuat(qe,qa,qi)
                orientation=np.zeros(3)
                mujoco.mju_quat2Vel(orientation,qe,1.)
                orientation/=max(1.,np.linalg.norm(orientation))

            error = np.r_[target-k.xpos[self.hand], .3*orientation]
            J = np.vstack([self.jp[:,self.arm_v],.3*self.jr[:,self.arm_v]])
            if bounded:
                if np.linalg.norm(error)<1e-5:break
                q=k.qpos[self.arm_q]
                lower=np.maximum(-.12,m.jnt_range[self.arm_j,0]+.001-q)
                upper=np.minimum(.12,m.jnt_range[self.arm_j,1]-.001-q)
                # Solve with active joint bounds instead of clipping an
                # unconstrained step, which stalled near the wrist limits.
                A=np.vstack([J,np.eye(len(q))*.003])
                b=np.r_[error,np.zeros(len(q))]
                delta=lsq_linear(A,b,bounds=(lower,upper),method='bvls',tol=1e-7,max_iter=20).x
                k.qpos[self.arm_q]+=delta
            else:
                delta = J.T@np.linalg.solve(J@J.T+np.eye(6)*1e-5,error)
                k.qpos[self.arm_q] = np.clip(k.qpos[self.arm_q]+np.clip(delta,-.12,.12),
                                          m.jnt_range[self.arm_j,0]+.001,m.jnt_range[self.arm_j,1]-.001)
            if np.linalg.norm(error) < 1e-5:break
        return k.qpos[self.arm_q].copy()

    def hand_contacts(self):
        groups = {'thumb':0.,'fingers':0.,'table':0.}
        normals = {'thumb':np.zeros(3), 'fingers':np.zeros(3)}
        for i in range(self.data.ncon):
            contact = self.data.contact[i]
            if self.can_geom not in (contact.geom1,contact.geom2):continue
            other = contact.geom2 if contact.geom1==self.can_geom else contact.geom1
            name = self.model.body(int(self.model.geom_bodyid[other])).name
            force = np.zeros(6);mujoco.mj_contactForce(self.model,self.data,i,force)
            group = ('thumb' if name and name.startswith(self.arm_side+'_hand_thumb') else
                     'fingers' if name and name.startswith((self.arm_side+'_hand_index',self.arm_side+'_hand_middle')) else None)
            if group:
                groups[group] += abs(float(force[0]))
                sign = 1 if contact.geom2 == self.can_geom else -1
                normals[group] += sign*contact.frame[:3]*abs(force[0])
            elif other == self.model.geom(self.support_geom_name).id:groups['table']+=abs(force[0])
        lengths = np.linalg.norm(normals['thumb'])*np.linalg.norm(normals['fingers'])
        groups['opposing'] = bool(lengths > 1e-6 and np.dot(normals['thumb'],normals['fingers'])/lengths < -.3)
        return groups

    def step(self, task_time=None):
        t = round(self.data.time if task_time is None else task_time, 9)
        if self.multi_cans and t>=18.:
            if self.place_phase is None:self.begin_place()
            self.place_step()
            return
        stages = [('SETTLE',2.,self.initial_hand,self.initial_hand,0.,0.),
                  ('RAISE',3.,self.initial_hand,self.raise_hand,0.,0.),
                  ('PREGRASP',3.,self.raise_hand,self.pre,0.,0.),
                  ('REACH',2.,self.pre,self.reach,0.,0.),
                  ('CLOSE',2.,self.reach,self.reach,0.,1.),
                  ('LIFT',3.,self.reach,self.lift,1.,1.),
                  ('HOLD',3.,self.lift,self.lift,1.,1.),
                  ('LOWER',3.,self.lift,self.reach,1.,1.),
                  ('RELEASE',2.,self.reach,self.reach,1.,0.),
                  ('RETRACT',2.,self.reach,self.pre,0.,0.)]
        elapsed = t
        for state,duration,a,b,g0,g1 in stages:
            if elapsed < duration:break
            elapsed -= duration
        else:
            state,duration,a,b,g0,g1 = ('DONE',1.,self.pre,self.pre,0.,0.)
            elapsed = 1.
        if state == 'CLOSE':
            contacts = self.hand_contacts()
            self.close_contacts.append(bool(contacts['thumb']>.05 and contacts['fingers']>.05 and contacts['opposing']))
        if state == 'LIFT' and self.state == 'CLOSE':
            # Evaluate a contact window, avoiding a single solver-tick normal flip.
            if len(self.close_contacts)<50 or sum(self.close_contacts)<.6*len(self.close_contacts):
                self.failure = 'No sustained opposing finger contact. Lift cancelled.'
        if self.failure:
            self.state = 'FAILED'
            self.data.ctrl[:12] = self.standing.torque()
            mujoco.mj_step(self.model,self.data)
            return
        self.state = state
        u = np.clip(elapsed/duration,0,1);u=u*u*(3-2*u)
        target = a+(b-a)*u;grip=g0+(g1-g0)*u
        thumb_grip = finger_grip = grip
        self.wrist_target = target.copy()
        if state=='RAISE' and self.multi_cans and self.arm_side=='left' and abs(self.pick_position[1])<.17:
            self.ctrl[self.arm_a]=self.initial_arm+(self.raise_pose-self.initial_arm)*u
            self.wrist_target=None # Pause retains this empty-arm joint posture.
        elif state != 'SETTLE' and self.standing.tick%5==0:
            self.ctrl[self.arm_a] = self.ik(target)
        for joint,closed in zip(('thumb_0','thumb_1','thumb_2','index_0','index_1','middle_0','middle_1'), self.grasp_spec.grip):
            self.ctrl[self.model.actuator(self.arm_side+'_hand_'+joint+'_joint').id] = (thumb_grip if joint.startswith('thumb') else finger_grip)*closed*(-1 if self.arm_side=='left' and joint!='thumb_0' else 1)
        self.advance_controls()
        if state=='RAISE' and elapsed>2.7:self.raised_pose=self.data.qpos[self.arm_q].copy()
        if state in {'RAISE','PREGRASP'} and self.standing.tick%150==0:
            self.approach_poses.append(self.data.qpos[self.arm_q].copy())
        height = float(self.data.xpos[self.can_body,2])
        if state == 'HOLD':
            self._hold_ticks += 1
        if state=='HOLD' and self._hold_ticks%25==0 and len(self.samples)<60:
            forces=self.hand_contacts()
            self.samples.append(dict(height=height,**forces))
        self.success=bool(len(self.samples)>=60 and all(s['height']>self.CAN_CENTER[2]+.08 and s['thumb']>.05 and s['fingers']>.05 and s['table']<.1 and s['opposing'] for s in self.samples))

    def can_table_gap(self):
        """Lowest point of the physical cylinder above the known tabletop."""
        axis_z = float(self.data.xmat[self.can_body].reshape(3,3)[2,2])
        extent = self.grasp_spec.half_height*abs(axis_z)+self.grasp_spec.radius*np.sqrt(max(0.,1-axis_z*axis_z))
        return float(self.data.xpos[self.can_body,2]-extent-self.TABLE_TOP)

    SORT_XY = {
        'cola': (.37, -.23), 'pepsi': (.37, -.13),
        '100plus': (.37, -.03), 'tuna': (.40, -.18),
    }
    SORT_HALF_WIDTH = .048

    def begin_place(self, sort_kind=None, *, support_geom='table'):
        self.support_geom_name = support_geom
        self.sort_kind = sort_kind
        goal_xy = self.pick_position[:2] if sort_kind is None else self.SORT_XY[sort_kind]
        self.place_phase = 'ALIGN'
        self.place_elapsed = self.place_age = self.place_supported = self.place_airborne = 0.
        self.placement_done = False
        self.pepsi_y_correction = 0.0
        self.lower_x_correction = 0.0
        self.placement_events = []
        self.placement_progress = 0.
        self.place_start = self.data.xpos[self.hand].copy()
        self.place_align = self.place_start.copy()
        # Return to the camera-measured XY position, compensating the actual
        # offset of the can inside the closed hand instead of dropping it.
        self.place_align[:2] += goal_xy-self.data.xpos[self.can_body,:2]
        from scipy.spatial.transform import Rotation, Slerp
        hand_r=self.data.xmat[self.hand].reshape(3,3).copy()
        can_r=self.data.xmat[self.can_body].reshape(3,3).copy()
        local_r=hand_r.T@can_r
        yaw=np.arctan2(can_r[1,0],can_r[0,0])
        c,s=np.cos(yaw),np.sin(yaw)
        upright=np.array([[c,-s,0],[s,c,0],[0,0,1]])
        desired_r=upright@local_r.T
        self.place_rotation=Slerp([0.,1.],Rotation.from_matrix(np.stack([self.hand_rotation,desired_r])))
        local_center=hand_r.T@(self.data.xpos[self.can_body]-self.place_start)
        can_goal=self.data.xpos[self.can_body].copy()
        can_goal[:2]=goal_xy
        if sort_kind == 'tuna':
            # Lower the approach by up to 25 mm while keeping the
            # upright can's base at least 50 mm above the tabletop.
            min_center_z = self.TABLE_TOP + self.grasp_spec.half_height + 0.050
            can_goal[2] = max(can_goal[2] - 0.025, min_center_z)
        print(
            f"[PLACE] file={__file__} detected={sort_kind} "
            f"configured={self.SORT_XY.get(sort_kind)} "
            f"applied={can_goal[:2].round(3).tolist()}",
            flush=True,
        )
        self.place_align=can_goal-desired_r@local_center
        self.place_lower = self.place_align.copy()
        self.place_release = None
        self.delivery_contact_height = None
        self.delivery_support_force = 0.
        self.delivery_vertical_speed = 0.
        self.model.opt.noslip_iterations = 2

    def _place_transition(self, phase):
        contact=self.hand_contacts()
        self.placement_events.append(dict(phase=phase,time=float(self.data.time),
            tableForce=contact['table'],gap=self.can_table_gap(),
            thumbForce=contact['thumb'],fingerForce=contact['fingers'],
            up=float(self.data.xmat[self.can_body,8]),
            canPosition=self.data.xpos[self.can_body].copy().tolist()))
        self.place_motion_start=self.data.xpos[self.hand].copy()
        if phase=='OPEN_AT_TABLE':self.hand_rotation=self.data.xmat[self.hand].reshape(3,3).copy()
        if phase == 'VERIFY_PLACED' and self.support_geom_name == 'delivery_table':
            self.placed_pose = self.data.xpos[self.can_body].copy()
            self.placed_rotation = self.data.xmat[self.can_body].copy()
        self.place_phase = phase
        self.place_elapsed = self.place_supported = 0.

    def _delivery_support_height(self, force, dt):
        desired_force = 1.4 * self.grasp_spec.mass * 9.81
        rate = np.clip(.005 * (force - desired_force), -.012, .012)
        self.delivery_contact_height += rate * dt
        return self.delivery_contact_height

    def place_step(self):
        """Contact-gated placement; no release while the can is airborne."""
        dt = self.model.opt.timestep
        phase,t = self.place_phase,self.place_elapsed
        contact = self.hand_contacts()
        on_delivery_table = self.support_geom_name == 'delivery_table'
        table_force = contact['table']
        if on_delivery_table:
            self.delivery_support_force += min(1., dt/.04) * (table_force - self.delivery_support_force)
            table_force = self.delivery_support_force
        supported = table_force > self.grasp_spec.mass*9.81*.6
        gap = self.can_table_gap()
        can_joint = self.model.body_jntadr[self.can_body]
        vertical_speed = abs(float(self.data.qvel[self.model.jnt_dofadr[can_joint]+2]))
        if on_delivery_table:
            self.delivery_vertical_speed += min(1., dt/.06) * (vertical_speed - self.delivery_vertical_speed)
            vertical_speed = self.delivery_vertical_speed
        ready = supported and gap<.003 and self.data.xmat[self.can_body,8]>.98 and vertical_speed<.025
        if phase not in {'ALIGN','LOWER','VERIFY_SUPPORT'}:
            self.place_airborne=self.place_airborne+dt if gap>.004 else 0.
            if self.place_airborne>.04:
                self.failure=f'Can lost table support during {phase}. Hand motion stopped; reset before retrying.'
        smooth = lambda v: np.clip(v,0,1)**2*(3-2*np.clip(v,0,1))
        thumb=fingers=1.
        target=self.place_align.copy()
        if phase=='ALIGN':
            self.hand_rotation=self.place_rotation(float(smooth(t/1.2))).as_matrix()
            target=self.place_start+(self.place_align-self.place_start)*smooth(t/1.2)
            if t>=1.2 and np.linalg.norm(self.data.xpos[self.hand]-self.place_align)<.015:
                self._place_transition('LOWER')
            elif t > 4.:
                actual = self.data.xpos[self.hand].copy()
                goal = self.place_align
                error_mm = (goal - actual) * 1000
                self.failure = (
                    f'{self.sort_kind or self.can_type} alignment failed. '
                    f'Wrist actual XYZ (m)={actual.round(3).tolist()}, '
                    f'goal XYZ (m)={goal.round(3).tolist()}, '
                    f'goal minus actual XYZ (mm)={error_mm.round(1).tolist()}, '
                    f'total error={np.linalg.norm(error_mm):.1f} mm '
                    f'(required <15 mm). Release cancelled.'
                )
        elif phase=='LOWER':
            target = self.place_align.copy()

            if on_delivery_table:
                center = self.data.xpos[self.can_body, :2]
                goal = self.SORT_XY[self.sort_kind]
                target[:2] += np.clip(.65 * (goal - center), -.018, .018)
                target[2] -= min(.18, .035*t)
                if self.delivery_contact_height is None and table_force > .4 and gap < .005:
                    self.delivery_contact_height = target[2]
                if self.delivery_contact_height is not None:
                    target[2] = self._delivery_support_height(table_force, dt)
            else:
                if self.sort_kind == 'tuna':
                    # Correct horizontal drift while the can is above the table.
                    if gap > 0.003 and contact['table'] < 0.1:
                        goal_x = self.SORT_XY['tuna'][0]
                        can_x = float(self.data.xpos[self.can_body, 0])
                        error_x = goal_x - can_x
                        correction_rate = np.clip(3.0 * error_x, -0.025, 0.025)
                        self.lower_x_correction = float(np.clip(
                            self.lower_x_correction + correction_rate * dt,
                            -0.025, 0.025,
                        ))
                    target[0] += self.lower_x_correction

                if self.sort_kind == 'pepsi':
                    if gap > 0.003 and contact['table'] < 0.1:
                        goal_y = self.SORT_XY['pepsi'][1]
                        can_y = float(self.data.xpos[self.can_body, 1])
                        error_y = goal_y - can_y
                        rate = np.clip(3.0 * error_y, -0.025, 0.025)
                        self.pepsi_y_correction = float(np.clip(
                            self.pepsi_y_correction + rate * dt, -0.030, 0.030
                        ))
                    target[1] += self.pepsi_y_correction

                target[2] -= min(.18, .035*t)
            self.place_lower=target.copy()
            self.place_supported = self.place_supported+dt if ready else 0.
            if self.place_supported>=.12:
                self.place_release=target.copy()
                self._place_transition('VERIFY_SUPPORT')
            elif t>6.:
                self.failure = (
                    f'Placement stopped: bottom gap={gap*1000:.1f} mm, '
                    f'table force={contact["table"]:.2f} N '
                    f'(needs >{self.grasp_spec.mass*9.81*.6:.2f} N), '
                    f'upright={self.data.xmat[self.can_body,8]:.3f} (needs >0.98), '
                    f'vertical speed={vertical_speed:.3f} m/s (needs <0.025), '
                    f'opposing grip={contact["opposing"]}.'
                )
        elif phase=='VERIFY_SUPPORT':
            target=self.place_release.copy()
            if on_delivery_table:
                target[2] = self._delivery_support_height(table_force, dt)
                self.place_release[2] = target[2]
            self.place_supported=self.place_supported+dt if ready else 0.
            if self.place_supported>=.2:
                if self.sort_kind is not None:
                    center_xy = self.data.xpos[self.can_body, :2]
                    goal_xy = np.asarray(self.SORT_XY[self.sort_kind])
                    delta_xy = center_xy - goal_xy
                    radius = float(self.model.geom_size[self.can_geom, 0])
                    if np.max(np.abs(delta_xy)) + radius > self.SORT_HALF_WIDTH:
                        self.failure = (
                            f'{self.sort_kind} outside zone before release. '
                            f'Can XY={center_xy.round(3).tolist()} m, '
                            f'goal XY={goal_xy.tolist()} m, '
                            f'can minus goal={(delta_xy * 1000).round(1).tolist()} mm. '
                            'Release cancelled.'
                        )
                        for event in self.placement_events:
                            if event['phase'] in ('LOWER', 'VERIFY_SUPPORT'):
                                xy = np.asarray(event['canPosition'][:2])
                                error_mm = (xy - goal_xy) * 1000
                                self.failure += (
                                    f" | entering {event['phase']}: "
                                    f"XY error={error_mm.round(1).tolist()} mm"
                                )
                        self.state = 'FAILED'
                        self.hold_pose()
                        return
                self._place_transition('OPEN_THUMB')
            elif t>1.:
                self.failure='Table support was not stable. Release cancelled.'
        elif phase=='OPEN_THUMB':
            target=self.place_release.copy()
            thumb=1-smooth(t/.8)
            if t>=.8:
                self.place_partial=1.
                self._place_transition('OPEN_AT_TABLE')
        elif phase=='OPEN_AT_TABLE':
            thumb=0.;fingers=self.place_partial*(1-smooth(t/1.2))
            target=self.place_motion_start.copy()
            if on_delivery_table:
                target[0] -= .025 * smooth((t-1.)/.7)
            clear=contact['fingers']<.1 and not contact['opposing']
            self.place_supported=self.place_supported+dt if clear and ready else 0.
            if t>=1.2 and self.place_supported>=.12:self._place_transition('PLAN_RETREAT')
            elif t>3.:self.failure='Open hand has not cleared the placed can. Retreat cancelled.'
        elif phase=='PLAN_RETREAT':
            thumb=fingers=0.;target=self.place_motion_start.copy()
            from backend.arm_retreat import EmptyArmPlanner
            try:
                planner=EmptyArmPlanner(self)
                self.place_joint_path=planner.plan(self.data.qpos[self.arm_q].copy(),self.raised_pose,self.approach_poses)
                self.place_path_index=1
                self.place_segment_start=self.data.qpos[self.arm_q].copy()
                self._place_transition('RETURN_EMPTY_ARM')
            except RuntimeError as exc:
                self.failure=f'Can is on the table, but arm return is blocked: {exc}'
        elif phase=='RETURN_EMPTY_ARM':
            thumb=fingers=0.
            goal=self.place_joint_path[self.place_path_index]
            duration=max(.7,1.5*float(np.max(np.abs(goal-self.place_segment_start)))/.65)
            self.ctrl[self.arm_a]=self.place_segment_start+(goal-self.place_segment_start)*smooth(t/duration)
            if t>=duration:
                self.place_path_index+=1
                if self.place_path_index>=len(self.place_joint_path):self._place_transition('NEUTRAL_THUMB')
                else:
                    self.place_segment_start=goal.copy()
                    self.place_elapsed=0.
        elif phase=='NEUTRAL_THUMB':
            thumb=fingers=0.
            if t>=.8:self._place_transition('PLAN_REST')
        elif phase=='PLAN_REST':
            thumb=fingers=0.
            from backend.arm_retreat import EmptyArmPlanner
            try:
                planner=EmptyArmPlanner(self)
                rest=self.rest_arms[self.arm_side].copy()
                rest[0]=-.02
                rest[1]=.35 if self.arm_side=='left' else -.35
                self.place_joint_path=planner.plan(self.data.qpos[self.arm_q].copy(),rest,self.approach_poses)
                self.place_path_index=1
                self.place_segment_start=self.data.qpos[self.arm_q].copy()
                self._place_transition('RETURN_REST')
            except RuntimeError as exc:self.failure=f'Can is on the table, but rest return is blocked: {exc}'
        elif phase=='RETURN_REST':
            thumb=fingers=0.
            goal=self.place_joint_path[self.place_path_index]
            duration=max(.7,1.5*float(np.max(np.abs(goal-self.place_segment_start)))/.65)
            self.ctrl[self.arm_a]=self.place_segment_start+(goal-self.place_segment_start)*smooth(t/duration)
            if t>=duration:
                self.place_path_index+=1
                if self.place_path_index>=len(self.place_joint_path):self._place_transition('VERIFY_PLACED')
                else:
                    self.place_segment_start=goal.copy()
                    self.place_elapsed=0.
        elif phase=='VERIFY_PLACED':
            thumb = fingers = 0.
            target = self.raise_hand.copy()
            verified = ready
            detail = 'Table support or upright position was not stable.'
            if self.sort_kind is not None:
                center = self.data.xpos[self.can_body, :2]
                offset = float(np.max(np.abs(center - self.SORT_XY[self.sort_kind])))
                radius = float(self.model.geom_size[self.can_geom, 0])
                fits = offset + radius <= self.SORT_HALF_WIDTH
                if on_delivery_table:
                    pose = self.data.xpos[self.can_body]
                    rotation = self.data.xmat[self.can_body]
                    resting = (np.linalg.norm(pose - self.placed_pose) < .002
                               and np.linalg.norm(rotation - self.placed_rotation) < .02)
                    if not resting:
                        self.placed_pose = pose.copy()
                        self.placed_rotation = rotation.copy()
                else:
                    adr = int(self.model.jnt_dofadr[can_joint])
                    velocity = self.data.qvel[adr:adr + 6]
                    resting = (np.linalg.norm(velocity[:3]) < .025
                               and np.linalg.norm(velocity[3:]) < .15)
                released = max(contact['thumb'], contact['fingers']) < .1
                verified = ready and fits and resting and released
                detail = (f'{self.sort_kind} zone: offset={offset*1000:.1f} mm, '
                          f'fits={fits}, resting={resting}, released={released}, '
                          f'tableReady={ready}.')
            self.place_supported = self.place_supported + dt if verified else 0.
            if self.place_supported >= .3:
                self.placement_done = True
                self._place_transition('COMPLETE')
            elif t > 2.:
                self.failure = 'Placement verification failed. ' + detail
                for event in self.placement_events:
                    xy = np.asarray(event['canPosition'][:2]).round(3).tolist()
                    print(f"[TUNA TRACE] {event['phase']} can XY={xy}", flush=True)

        else:
            thumb=fingers=0.;target=self.raise_hand.copy()
        if phase not in {'ALIGN','LOWER','VERIFY_SUPPORT'}:
            self.model.opt.noslip_iterations=0
        if self.failure:
            self.state='FAILED'
            self.hold_pose()
            return
        self.state='PLACE_'+self.place_phase
        if phase in {'PLAN_RETREAT','RETURN_EMPTY_ARM','NEUTRAL_THUMB','PLAN_REST','RETURN_REST','VERIFY_PLACED','COMPLETE'}:
            self.wrist_target=None
        else:
            self.wrist_target=target.copy()
            if self.standing.tick%5==0:self.ctrl[self.arm_a]=self.ik(target,bounded=True)
        for joint,closed in zip(('thumb_0','thumb_1','thumb_2','index_0','index_1','middle_0','middle_1'),self.grasp_spec.grip):
            value=(thumb if joint.startswith('thumb') else fingers)*closed
            if self.arm_side=='left' and joint!='thumb_0':value=-value
            if joint=='thumb_1':
                value+=(1-thumb)*(.65 if self.arm_side=='right' else -.65)
                if phase=='NEUTRAL_THUMB':value=(.65 if self.arm_side=='right' else -.65)*(1-smooth(t/.8))
                elif phase in {'PLAN_REST','RETURN_REST','VERIFY_PLACED','COMPLETE'}:value=0.
            self.ctrl[self.model.actuator(self.arm_side+'_hand_'+joint+'_joint').id]=value
        self.advance_controls()
        self.place_elapsed+=dt
        self.place_age+=dt
        self.placement_progress=1. if self.placement_done else min(.97,self.place_age/18.)

    def hold_pose(self):
        """Retain the commanded world wrist pose while balance changes leg/root pose.

        Finger targets stay closed. Only real arm joint torques support the can.
        """
        if self.wrist_target is not None and not self.failure and self.standing.tick%5==0:
            self.ctrl[self.arm_a] = self.ik(self.wrist_target,bounded=self.place_phase is not None)
        self.advance_controls()

    def advance_controls(self, leg_torque=None):
        self.data.ctrl[12:] = self.ctrl[12:]
        upper = self.model.jnt_dofadr[self.model.actuator_trnid[12:,0]]
        self.data.ctrl[12:] += self.data.qfrc_bias[upper]/self.model.actuator_gainprm[12:,0]
        self.data.ctrl[:12] = self.standing.torque() if leg_torque is None else leg_torque
        mujoco.mj_step(self.model,self.data)
        height = float(self.data.xpos[self.can_body,2]);self.max_height=max(self.max_height,height)
        w,x,y,z = self.data.qpos[3:7]
        tilt = max(abs(np.arctan2(2*(w*x+y*z),1-2*(x*x+y*y))),
                   abs(np.arcsin(np.clip(2*(w*y-z*x),-1,1))))
        if self.data.qpos[2] < .6 or tilt > .6:
            self.failure = 'Robot lost balance. Arm sequence cancelled.'


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--can',choices=list(CAN_TYPES),default='cola')
    args=parser.parse_args();demo=CanPickup(args.can)
    def run(viewer=None):
        last=None
        while viewer is not None or demo.data.time<25.:
            start=time.perf_counter();demo.step()
            if demo.state!=last:
                print(demo.state, 'can',np.round(demo.data.xpos[demo.can_body],3),'contacts',demo.hand_contacts(),flush=True);last=demo.state
            if viewer is not None:
                if not viewer.is_running():break
                if demo.standing.tick%15==0:viewer.sync()
                delay=demo.model.opt.timestep-(time.perf_counter()-start)
                if delay>0:time.sleep(delay)
        print(json.dumps(dict(success=demo.success, failure=demo.failure, max_height=demo.max_height,hold_samples=len(demo.samples), hold_min_height=min((s['height'] for s in demo.samples),default=0), contacts=demo.hand_contacts()),indent=2))
    if args.headless:
        run()
        if not demo.success or demo.failure:
            raise SystemExit(1)
    else:
        import mujoco.viewer
        with mujoco.viewer.launch_passive(demo.model,demo.data) as viewer:
            viewer.cam.lookat[:]=[.25,0,.8];viewer.cam.distance=2.2;viewer.cam.azimuth=145;viewer.cam.elevation=-12
            run(viewer)


if __name__=='__main__':main()

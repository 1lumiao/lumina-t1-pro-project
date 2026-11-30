"""T1-V2 cinematic FK/IK in URDF metres. +X forward, +Z up."""
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation


def ease(x):
    x = np.clip(x, 0., 1.)
    return x * x * (3 - 2 * x)


def ramp(t, a, b):
    return ease((t - a) / (b - a))


def ry(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rx(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1,0,0],[0,c,-s],[0,s,c]])


def rz(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def camera_basis(eye,aim):
    forward=aim-eye
    forward/=np.linalg.norm(forward)
    right=np.cross(forward,[0,0,1])
    right/=np.linalg.norm(right)
    return np.column_stack([right,np.cross(right,forward),-forward])


class FilmTimeline:
    def __init__(self,cfg):
        self.boundaries=np.cumsum(cfg['phase_seconds'])
        resume=self.boundaries[2]+cfg['unfold_s']
        self.cuts=np.ceil(np.r_[self.boundaries[:3],resume]*cfg['fps']).astype(int)

    def at(self,i):
        phase=int(np.searchsorted(self.cuts,i,side='right'))
        pause,resume=self.cuts[[0,3]]
        timecode=int(min(i,pause-1)+max(0,i-resume+1))
        return phase,phase in (0,4),timecode


class OnboardGimbal:
    def __init__(self,settings):
        self.park_s=settings['park_s']
        self.park_focal=settings['standby_focal_mm']
        self.park_basis=ry(np.deg2rad(settings['standby_down_deg'])) @ camera_basis(np.zeros(3),np.array([1.,0,0]))

    def pose(self,body,neutral,center,elapsed):
        base,rotation=body
        nominal_base,nominal_rotation,fold=neutral
        mount=np.array([.367,0,.025])
        eye=base+rotation@mount
        neutral_eye=nominal_base+nominal_rotation@mount
        # Upright +X points skyward. Remove only the folding angle, keeping the stair slope and gait.
        posture=ry((1-fold)*np.pi/2)
        carrier=rotation@posture
        if elapsed is None:
            basis=camera_basis(eye,center)
            local=carrier.T@basis
            focal=min(25.,np.linalg.norm(center-(eye-.052*basis[:,2]))*9.6)
            self.last_basis,self.last_focal=local,focal
        else:
            u=ramp(elapsed,0,self.park_s)
            local=self.park_basis
            if u<1:
                turn=Rotation.from_matrix(self.last_basis@local.T).as_rotvec()
                local=Rotation.from_rotvec((1-u)*turn).as_matrix()@local
            basis=carrier@local
            focal=self.last_focal+(self.park_focal-self.last_focal)*u
        nominal_basis=nominal_rotation@posture@local
        reference=(neutral_eye-.052*nominal_basis[:,2],nominal_basis)
        return eye-.052*basis[:,2],basis,focal,(mount,rotation.T@basis),reference


def stl(path):
    fmt = [('normal', '<f4', 3), ('points', '<f4', (3, 3)), ('attr', '<u2')]
    return np.fromfile(path, offset=84, dtype=fmt)['points'].copy()


class Stairs:
    def __init__(self, geometry):
        self.x = geometry['start_xyz_m'][0]
        edges = []
        for flight, landing in enumerate(('mid_start_xyz_m', 'upper_xyz_m'), 1):
            edges.extend(t['nose_world_y_m'] for t in geometry['treads'] if t['flight'] == flight)
            edges.append(geometry[landing][1])
        self.edges = np.array(edges)
        self.rise = geometry['rise_m']
        pitch = geometry['pitch_m']
        pads = []
        for flight in [1, 2]:
            pads.extend(t['centerline_xyz_m'][1] for t in geometry['treads'] if t['flight'] == flight)
            end = geometry['mid_start_xyz_m' if flight == 1 else 'upper_xyz_m'][1]
            count = 5 if flight == 1 else 6
            pads.extend(end + .12 + np.arange(count) * (1.6 / 5 if flight == 1 else pitch))
        self.pads = np.r_[pads[0] - np.arange(9, 0, -1) * pitch, pads]
        self.first_tread = 9
        self.levels = self.height(self.pads)
        self.start, self.end = 5, len(self.pads) - 4

    def height(self, y):
        return self.rise * np.searchsorted(self.edges, y, side='right')

    def lane(self, q):
        return np.interp(q, np.arange(len(self.pads)), self.pads)

    def grade(self, q):
        return np.interp(q, np.arange(len(self.pads)), self.levels)

    def progress(self, t):
        # Linear cruise with short quadratic acceleration and braking ramps.
        u = np.clip(t, 0., 1.)
        edge = .055
        d = u*u/(2*edge) if u < edge else (1-edge-(1-u)**2/(2*edge) if u > 1-edge else u-edge/2)
        return self.start + (self.end-self.start)*d/(1-edge)

    def paw(self, q, front, diagonal):
        idx = int(np.floor(q)) + (1 if front else -1)
        phase = q % 1
        a, b = (.005, .5) if diagonal else (.5, .995)
        u = np.clip((phase-a)/(b-a), 0., 1.)
        y0, y1 = self.pads[idx:idx+2]
        z0, z1 = self.levels[idx:idx+2]
        y = y0 + (y1-y0)*ease(u) + (-.05 if front else .05)
        lift = (.088 if front else .11) if z1>z0 else .045
        z = z0 + (z1-z0)*u + lift*4*u*(1-u)
        return y, z, not a < phase < b


class Robot:
    def __init__(self, path):
        path = Path(path)
        root = ElementTree.parse(path)
        self.links = {}
        for link in root.findall('link'):
            name = link.get('name')
            mesh = path.parent / link.find('visual/geometry/mesh').get('filename')
            self.links[name] = (mesh, np.fromstring(link.find('visual/material/color').get('rgba'), sep=' ')[:3])
        self.joints = {}
        self.axes = {}
        for j in root.findall('joint'):
            child = j.find('child').get('link')
            origin = np.fromstring(j.find('origin').get('xyz'), sep=' ')
            limits = j.find('limit')
            self.joints[child] = (j.find('parent').get('link'), origin,
                                  tuple(float(limits.get(k)) for k in ('lower', 'upper')))
            self.axes[child] = (np.fromstring(j.find('axis').get('xyz'),sep=' ')
                                if j.get('type')=='revolute' else None)
        self.soles = {}
        for leg in ('FL', 'FR', 'RL', 'RR'):
            cloud = np.unique(stl(self.links[leg+'_FOOT_Link'][0]).reshape(-1, 3), axis=0)
            self.soles[leg] = cloud[ConvexHull(cloud).vertices].astype(float)
        if len(self.links) != 17 or len(self.joints) != 16:
            raise ValueError('Expected full four-leg T1-V2 URDF')

        self.wheels = {}
        self.leg_y = {}
        for leg, sole in self.soles.items():
            self.leg_y[leg] = sum(self.joints[leg+'_'+part+'_Link'][1][1]
                                  for part in ('HIP_ROLL','HIP_PITCH','KNEE','FOOT'))
            if leg.startswith('R'):
                radii = np.hypot(sole[:,0], sole[:,2])
                radius = radii.max()
                crown_y = np.median(sole[radii > radius-.0001, 1])
                self.wheels[leg] = (radius, self.leg_y[leg]+crown_y)

    def solve(self, leg, tilt, pitch, target, wheel_angle, spatial):
        """Lock hub XY and solve height against the rotated factory sole hull."""
        j = self.joints
        socket = j[leg+'_HIP_ROLL_Link'][1]
        thigh = j[leg+'_KNEE_Link'][1]
        shin = j[leg+'_FOOT_Link'][1]
        l1, l2 = -thigh[2], np.hypot(shin[0],shin[2])
        correction = np.arctan2(-shin[0],-shin[2])
        sole = self.soles[leg]
        radius = .028 if leg[0]=='F' else self.wheels[leg][0]
        target = np.asarray(target)
        for _ in range(24):
            x,y,z = tilt.T @ (target+[0,0,radius]) - socket
            roll = 0.
            if spatial:
                # Undo hip abduction first. The lateral URDF offsets survive both Y joints.
                offset = thigh[1]+shin[1]
                planar_z = -np.sqrt(max(0., y*y+z*z-offset*offset))
                roll = np.arctan2(offset*z-planar_z*y, offset*y+planar_z*z)
                z = planar_z
            bend = -np.arccos(np.clip((x*x+z*z-l1*l1-l2*l2)/(2*l1*l2), -1., 1.))
            knee = bend-correction
            hip = np.arctan2(-x,-z)-np.arctan2(l2*np.sin(bend),l1+l2*np.cos(bend))
            hip = (hip+np.pi)%(2*np.pi)-np.pi
            spin = wheel_angle-pitch-hip-knee if leg[0]=='R' else 0.
            rot = tilt @ rx(roll) @ ry(hip+knee+spin)
            updated = -np.min(sole @ rot[2])
            if abs(updated-radius)<1e-10:
                break
            radius = updated
        return roll, hip, knee, spin

    def pose(self, t, stairs, cfg):
        approach, switch, climb, finish = np.cumsum(cfg['phase_seconds'])
        q = stairs.progress((t-switch)/(climb-switch))
        retreat = ramp(t,0,approach-3.3)
        advance = ramp(t,climb+5.2,finish)
        direction = np.pi - np.pi/2*ramp(t,approach-2.8,approach-.25)
        direction += np.pi/2*ramp(t,climb+3.0,climb+4.7)
        fold = ramp(t,approach+.65,switch) * (1-ramp(t,climb,climb+cfg['unfold_s']))
        front_level, rear_level = stairs.grade(q+1), stairs.grade(q-1)
        slope = np.arctan2(front_level-rear_level,stairs.lane(q+1)-stairs.lane(q-1))
        nominal_pitch = -(1-fold)*np.pi/2-fold*slope
        deck = max(stairs.grade(q),(front_level+rear_level)/2)
        base_y = stairs.lane(q)-.25*(1-fold)
        base_z = deck+.625*(1-fold)+.317*fold
        backward = cfg['lobby_retreat_m']*retreat
        forward = cfg['upper_advance_m']*advance
        x = stairs.x-cfg['lobby_retreat_m']+backward-forward
        gait = cfg['gait']
        envelope = ramp(q,stairs.start,stairs.start+.6)*(1-ramp(q,stairs.end-.6,stairs.end))
        phase = 2*np.pi*(q%1)
        side = envelope*np.sin(phase)
        heave = -gait['heave_m']*envelope*np.cos(2*phase)
        pitch = nominal_pitch-np.deg2rad(gait['pitch_deg'])*envelope*np.sin(2*phase)
        tilt = ry(pitch) @ rx(-np.deg2rad(gait['roll_deg'])*side)
        yaw = rz(direction)
        nominal_base = np.array([x,base_y,base_z])
        sway = gait['sway_m']*side
        base = nominal_base + yaw @ [0,sway,heave]
        out = {'BASELINK': (base,yaw@tilt)}
        errors, angles = [], {}
        relaxed_roll, relaxed_hip, relaxed_knee = cfg['relaxed_arm_rad']
        for leg, sole in self.soles.items():
            front = leg[0]=='F'
            py, pz, stance = stairs.paw(q,front,leg in ('FL','RR'))
            wheel_angle = 0.
            if not front:
                radius, lateral = self.wheels[leg]
                wheel_angle = (forward-backward-lateral*(direction-np.pi))/radius
            target = np.array([py-base_y,self.leg_y[leg]-sway,pz-base[2]])
            if front and fold < 1:
                sign = 1 if leg=='FL' else -1
                end = self.solve(leg,np.eye(3),0.,
                                 [py-stairs.lane(q),self.leg_y[leg],pz-deck-.317],0.,False)
                arm_roll, hip, knee, spin = (1-fold)*np.array([sign*relaxed_roll,relaxed_hip,relaxed_knee,0.])+fold*np.array(end)
                stance = False
            else:
                arm_roll,hip,knee,spin = self.solve(leg,tilt,pitch,target,wheel_angle,envelope>0)
            shoulder = rx(arm_roll)
            for suffix, rotation, value in [('HIP_ROLL',shoulder,arm_roll),('HIP_PITCH',ry(hip),hip),
                                             ('KNEE',ry(knee),knee),('FOOT',ry(spin),spin)]:
                name = leg+'_'+suffix+'_Link'
                parent, offset, limits = self.joints[name]
                loc, rot = out[parent]
                out[name] = (loc+rot@offset, rot@rotation)
                angles[name] = value
                if not limits[0]-1e-5 <= value <= limits[1]+1e-5:
                    raise ValueError(f'{t:.3f}s {name} {value:.4f} outside {limits}')
            loc, rot = out[leg+'_FOOT_Link']
            vertices = sole @ rot.T + loc
            clearance = float(np.min(vertices[:,2]-stairs.height(vertices[:,1])))
            errors.append((leg,stance,clearance))
        return out, angles, errors, (nominal_base, yaw@ry(nominal_pitch), fold)


def align(a, b):
    """Shortest rotation taking one direction to another, in the same axes."""
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    axis = np.cross(a,b)
    length = np.linalg.norm(axis)
    if length < 1e-9:
        if a@b > 0:
            return np.eye(3)
        axis = np.cross(a,np.eye(3)[np.argmin(abs(a))])
        return Rotation.from_rotvec(np.pi*axis/np.linalg.norm(axis)).as_matrix()
    return Rotation.from_rotvec(axis/length*np.arctan2(length,a@b)).as_matrix()


class Footsteps:
    """Alternating planted shoe poses. Each staircase landing counts as a rise."""
    def __init__(self, stairs, cfg):
        x = stairs.x
        start, switch, climb, end = np.cumsum(cfg['phase_seconds'])
        y = stairs.edges[0]-.32
        self.bouts = []
        def bout(a,b,centers,directions):
            poses = np.column_stack((centers,directions))
            self.bouts.append((a,b,poses))
        def line(a,b,count):
            return np.linspace(a,b,count)
        top_y = stairs.lane(stairs.end)+1.94
        lead = cfg['lobby_subject_lead_m']
        bout(0,start-3.3,line([x-lead-cfg['lobby_retreat_m'],y,0],[x-lead,y,0],7),np.zeros(7))
        first = line([x-lead,y,0],[x,y,0],5).tolist()
        upper = [[x,yy-.07,stairs.height(yy)] for yy in stairs.pads[stairs.first_tread:] if yy < top_y-.2]
        upper.extend([[x,stairs.pads[-1]+.36,stairs.levels[-1]],
                      [x,top_y,stairs.levels[-1]]])
        route = np.array(first+upper)
        headings = np.full(len(route),np.pi/2)
        headings[:len(first)] = np.linspace(0,np.pi/2,len(first))
        bout(start-2.05,climb-1.2,route,headings)
        bout(climb+5.2,end, line([x,top_y,stairs.levels[-1]],[x-cfg['upper_advance_m'],top_y,stairs.levels[-1]],7),
             np.full(7,np.pi))
        self.phases = (start,climb,end)

    def sample(self,t):
        a,b,poses = next((v for v in self.bouts if t <= v[1]),self.bouts[-1])
        first, second, third = self.bouts
        if first[1] < t < second[0]:
            a,b,poses = first
        if second[1] < t < third[0]:
            a,b,poses = second
        # The last two half-strides bring the feet together before each wave.
        count = len(poses)
        phase = float(np.clip((t-a)/(b-a),0.,1.)*count)
        index = min(int(phase),count-1)
        u = min(phase-index,1.)
        def anchor(k, side):
            pos = poses[np.clip(k,0,count-1)]
            left = np.array([-np.sin(pos[3]),np.cos(pos[3]),0])
            return pos[:3] + side*.088*left
        feet = []
        for i,side in enumerate((1,-1)):
            if i == index%2:
                old,new = anchor(index-1,side),anchor(index+1,side)
                target = old+(new-old)*ease(u)
                lift = .065 + .7*max(0,new[2]-old[2])
                target[2] += lift*4*u*(1-u)
            else:
                target = anchor(index,side)
            feet.append(target)
        # Use planned route for the pelvis; world-space shoe anchors determine leg flexion.
        center = (feet[0]+feet[1])/2
        center[2] = np.interp(phase,np.arange(count),poses[:,2])-.035
        facing = np.interp(phase,np.arange(count),poses[:,3])
        wave = ramp(t,first[1]-.4,first[1]+.35)*(1-ramp(t,second[0]-.35,second[0]+.3))
        wave += ramp(t,second[1]-.35,second[1]+.4)*(1-ramp(t,third[0]-.45,third[0]+.3))
        if first[1]<=t<second[0]:
            facing = -.7*ramp(t,first[1],first[1]+.4)+ (second[2][0,3]+.7)*ramp(t,second[0]-.8,second[0])
            feet=self.turn_feet(first[2][-1,:3],0,facing)
        elif second[1]<=t<third[0]+.4:
            facing = np.pi/2 + np.pi*ramp(t,second[1],second[1]+1.25) - np.pi/2*ramp(t,third[0]-1.2,third[0])
            if t<third[0]:
                feet=self.turn_feet(second[2][-1,:3],np.pi/2,facing)
        else:
            facing -= .18*wave
        return center, facing, np.array(feet), wave, phase

    @staticmethod
    def turn_feet(center,starting,facing):
        # Replant one shoe at a time as the pelvis turns in place.
        inc=np.pi/4
        span=(facing-starting)/inc
        idx=int(np.floor(span))
        u=span-idx
        poses=[]
        for k,side in enumerate((1,-1)):
            moving=k==idx%2
            a=starting+(idx+(-1+2*ease(u) if moving else 0))*inc
            if abs(span)<1:
                a=starting+(a-starting)*ease(abs(span))
            poses.append(center+np.array([-np.sin(a)*side*.088,np.cos(a)*side*.088,
                        .035*4*u*(1-u) if moving else 0]))
        return poses

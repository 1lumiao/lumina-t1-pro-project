"""Render the sceneCAD T1 film with Isaac Sim 6.2, from the remote run directory."""
import argparse
import json
import os
from pathlib import Path
import subprocess

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation

from t1_stair_motion import FilmTimeline, Footsteps, OnboardGimbal, Robot, Stairs, align, camera_basis, ease, ramp, rz, stl


def read(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def matrix(p, r):
    from pxr import Gf
    values = np.eye(4)
    values[:3,:3], values[3,:3] = r.T, p
    return Gf.Matrix4d(*values.ravel())


def hierarchy(joints):
    paths = list(map(str,joints))
    return [paths.index(parent) if (parent:=p.rpartition('/')[0]) in paths else -1 for p in paths]


class Clip:
    def __init__(self, path):
        from pxr import Usd, UsdSkel
        self.stage = Usd.Stage.Open(str(path))
        self.anim = next(UsdSkel.Animation(p) for p in self.stage.Traverse() if p.IsA(UsdSkel.Animation))
        joints = self.anim.GetJointsAttr().Get()
        self.names = [j.split('/')[-1] for j in joints]
        self.parents = hierarchy(joints)
        times = self.anim.GetRotationsAttr().GetTimeSamples()
        self.start, self.span = times[0], times[-1]-times[0]
        self.fps = self.stage.GetTimeCodesPerSecond()

    def sample(self, seconds):
        from pxr import UsdSkel
        time = self.start + seconds*self.fps % self.span
        a = self.anim
        local = UsdSkel.MakeTransforms(a.GetTranslationsAttr().Get(time),a.GetRotationsAttr().Get(time),
                                      a.GetScalesAttr().Get(time))
        world = np.array(local).transpose(0,2,1).copy()
        for i,p in enumerate(self.parents):
            if p>=0:
                world[i] = world[p] @ world[i]
        xyz = world[:,:3,3]
        return dict(zip(self.names,np.column_stack([xyz[:,0],-xyz[:,2],xyz[:,1]])))


class Actor:
    def __init__(self, stage, cfg, steps):
        from pxr import Usd, UsdGeom, UsdSkel, UsdShade, Sdf
        from isaacsim.core.experimental.utils.semantics import add_labels
        self.steps = Footsteps(steps,cfg)
        wrapper = UsdGeom.Xform.Define(stage,'/Film/Subject')
        self.xform = wrapper.AddTransformOp()
        model = UsdGeom.Xform.Define(stage,'/Film/Subject/Model').GetPrim()
        model.GetReferences().AddReference(str(cfg['character']))
        prims = list(Usd.PrimRange(model))
        skel = next(UsdSkel.Skeleton(p) for p in prims if p.IsA(UsdSkel.Skeleton))
        joints = skel.GetJointsAttr().Get()
        self.parents = hierarchy(joints)
        self.names = [j.split('/')[-1] for j in joints]
        self.idx = {n:i for i,n in enumerate(self.names)}
        self.rest = np.array(skel.GetRestTransformsAttr().Get()).transpose(0,2,1)
        self.rest_world = self.rest.copy()
        for i,p in enumerate(self.parents):
            if p>=0:
                self.rest_world[i] = self.rest_world[p] @ self.rest[i]
        self.anim = UsdSkel.Animation.Define(stage,'/Film/Performance')
        self.anim.CreateJointsAttr(joints)
        tr,rot,sc = UsdSkel.DecomposeTransforms(skel.GetRestTransformsAttr().Get())
        self.anim.CreateTranslationsAttr(tr)
        self.anim.CreateScalesAttr(sc)
        self.rotations = self.anim.CreateRotationsAttr(rot)
        UsdSkel.BindingAPI.Apply(skel.GetPrim()).CreateAnimationSourceRel().SetTargets([self.anim.GetPath()])
        self.cache = UsdSkel.Cache()
        self.cache.Populate(UsdSkel.Root.Find(skel.GetPrim()),Usd.PrimDefaultPredicate)
        self.query = self.cache.GetSkelQuery(skel)
        if self.query.GetAnimQuery().GetPrim()!=self.anim.GetPrim():
            raise ValueError('Action did not bind to the F_Business_02 skeleton')
        self.meshes = []
        textures = set()
        for p in prims:
            if p.IsA(UsdGeom.Mesh):
                add_labels(p,labels=['subject'])
                self.meshes.append((self.cache.GetSkinningQuery(p),UsdGeom.Mesh(p).GetPointsAttr().Get()))
            if p.IsA(UsdShade.Shader):
                for attr in p.GetAttributes():
                    if attr.GetTypeName()==Sdf.ValueTypeNames.Asset:
                        asset=attr.Get()
                        if asset and asset.path.lower().endswith('.png'):
                            if not Path(asset.resolvedPath).is_file() or not asset.resolvedPath:
                                raise FileNotFoundError(asset.path)
                            textures.add(asset.resolvedPath)
        if len(textures)!=3 or not self.meshes:
            raise ValueError('Incomplete subject textures or skinned meshes')
        for path in textures:
            with Image.open(path) as im:
                im.verify()
        self.clips = [Clip(cfg[k]) for k in ('walk','wave')]
        self.audit = dict(skeleton_joints=len(joints),skinned_meshes=len(self.meshes),
                          textures=sorted(Path(p).name for p in textures),
                          clips=[c.anim.GetPrim().GetStage().GetRootLayer().GetDisplayName() for c in self.clips])

    def pose(self,t,performance=None):
        from pxr import Gf, Vt, Usd
        base, facing, soles, wave, phase = performance or self.steps.sample(t)
        base=base.copy()
        yaw = rz(facing+np.pi/2)
        rest_xyz = self.rest_world[:,:3,3]
        index = self.idx
        ankles = {}
        for side,sole in zip(('L','R'),soles):
            target = yaw.T @ (sole-base)
            hip,knee,ankle = [rest_xyz[index[side+'_'+j]] for j in ('Thigh','Calf','Foot')]
            target[2] += ankle[2]
            ankles[side] = target
            reach = .981*(np.linalg.norm(knee-hip)+np.linalg.norm(ankle-knee))
            height_limit = target[2]+np.sqrt(max(.01,reach**2-np.sum((target[:2]-hip[:2])**2)))-hip[2]
            if height_limit < 0:
                base[2] += height_limit
                for pt in ankles.values():
                    pt[2] -= height_limit
        self.xform.Set(matrix(base,yaw))
        walk = self.clips[0].sample(phase*.46)
        downstairs=t<self.steps.bouts[1][1]
        wave_start=self.steps.bouts[0][1]-.35 if downstairs else self.steps.phases[1]+.15
        greeting = self.clips[1].sample(max(0.,t-wave_start)*(1.45 if downstairs else 1.))
        aims = {}
        def segment(bone,child,source,dest):
            left = walk[dest]-walk[source]
            right = greeting[dest]-greeting[source]
            aims[bone] = (child,(1-wave)*left+wave*right)
        for dest,child,src,nxt in [('Waist','Spine01','Spine1','Spine2'),
                                  ('Spine01','Spine02','Spine2','Chest'),
                                  ('Spine02','NeckTwist01','Chest','Neck1'),
                                  ('NeckTwist01','Head','Neck1','Head')]:
            segment(dest,child,src,nxt)
        for side in ('L_','R_'):
            for parent,child,src,dst in [('Clavicle','Upperarm','Clavicle','UpArm'),
                    ('Upperarm','Forearm','UpArm','LoArm'),('Forearm','Hand','LoArm','Wrist'),
                    ('Hand','Mid1','Wrist','MiddleFinger1')]:
                segment(side+parent,side+child,side+src,side+dst)
        world=self.rest_world.copy()
        local_rot=[]
        for i,(name,parent) in enumerate(zip(self.names,self.parents)):
            w = world[parent]@self.rest[i] if parent>=0 else self.rest[i].copy()
            r, origin = w[:3,:3],w[:3,3]
            side = name[:1]
            if name.endswith('_Thigh'):
                k,f = side+'_Calf',side+'_Foot'
                a,b = [np.linalg.norm(rest_xyz[index[j]]-rest_xyz[index[h]]) for j,h in [(k,name),(f,k)]]
                d = ankles[side]-origin
                length=np.linalg.norm(d)
                axis=d/length
                forward=np.array([0.,-1.,0.])
                bend=forward-axis*(forward@axis)
                along=(a*a-b*b+length*length)/(2*length)
                knee=origin+along*axis+np.sqrt(max(0.,a*a-along*along))*bend/np.linalg.norm(bend)
                aims[name]=(k,knee-origin)
                aims[k]=(f,ankles[side]-knee)
            if name in aims:
                child,direction=aims[name]
                bone=self.rest_world[i,:3,:3].T@(rest_xyz[index[child]]-rest_xyz[i])
                r=align(r@bone,direction)@r
            elif name in ('L_Foot','R_Foot'):
                r=self.rest_world[i,:3,:3]
            w[:3,:3]=r
            world[i]=w
            local_rot.append(world[parent,:3,:3].T@r if parent>=0 else r)
        xyzw=Rotation.from_matrix(np.asarray(local_rot)).as_quat()
        self.rotations.Set(Vt.QuatfArray([Gf.Quatf(q[3],Gf.Vec3f(*q[:3])) for q in xyzw]))
        skin=self.query.ComputeSkinningTransforms(Usd.TimeCode.Default())
        cloud=[]
        for query,original in self.meshes:
            vertices=Vt.Vec3fArray(original)
            if not query.ComputeSkinnedPoints(skin,vertices,Usd.TimeCode.Default()):
                raise ValueError('F_Business_02 mesh skinning failed')
            cloud.append(np.asarray(vertices)@yaw.T+base)
        return np.concatenate(cloud)


class Rig:
    def __init__(self,stage,robot):
        from pxr import UsdGeom,UsdShade,Sdf,Gf,Vt
        self.ops={}
        self.paths={}
        for name,(path,color) in robot.links.items():
            parent,offset,_ = robot.joints.get(name,(None,np.zeros(3),None))
            prefix='/Film/T1' if parent is None else self.paths[parent]
            loc=prefix+'/'+name
            self.paths[name]=loc
            xf=UsdGeom.Xform.Define(stage,loc)
            if parent is None:
                self.ops[name]=xf.AddTransformOp()
            else:
                xf.AddTranslateOp().Set(Gf.Vec3d(*offset))
                axis=robot.axes[name]
                if axis is not None:
                    channels={(1,0,0):xf.AddRotateXOp,(0,1,0):xf.AddRotateYOp}
                    self.ops[name]=channels[tuple(axis)](opSuffix='joint')
            faces=stl(path)
            points,indices=np.unique(faces.reshape(-1,3),axis=0,return_inverse=True)
            mesh=UsdGeom.Mesh.Define(stage,loc+'/FactoryMesh')
            mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points))
            mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(faces),3,np.int32)))
            mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(indices.reshape(-1).astype(np.int32)))
            mesh.CreateSubdivisionSchemeAttr('none')
            linear=np.where(color<=.04045,color/12.92,((color+.055)/1.055)**2.4)
            mesh.CreateDisplayColorAttr([Gf.Vec3f(*linear)])
        mount=UsdGeom.Cube.Define(stage,self.paths['BASELINK']+'/Mount')
        mount.CreateSizeAttr(1)
        mount.AddTranslateOp().Set((.292,0,.025))
        mount.AddScaleOp().Set((.135,.052,.058))
        mount.CreateDisplayColorAttr([(.14,.17,.19)])
        self.pivot=UsdGeom.Xform.Define(stage,self.paths['BASELINK']+'/Gimbal')
        self.gimbal=self.pivot.AddTransformOp()
        for name,pos,size,color in [
            ('Housing',(0,0,0),(.052,.033,.032),(.06,.075,.085)),
            ('Lens',(0,0,-.035),(.026,.026,.012),(.025,.16,.22)),
            ('REC',(.039,.020,-.033),(.008,.008,.008),(1.,.006,.004))]:
            obj=UsdGeom.Sphere.Define(stage,self.pivot.GetPath().AppendChild(name))
            obj.CreateRadiusAttr(1)
            obj.AddTranslateOp().Set(pos)
            obj.AddScaleOp().Set(size)
            obj.CreateDisplayColorAttr([Gf.Vec3f(*color)])
            if name=='REC':
                material=UsdShade.Material.Define(stage,self.pivot.GetPath().AppendChild('IndicatorMaterial'))
                shader=UsdShade.Shader.Define(stage,material.GetPath().AppendChild('Surface'))
                shader.CreateIdAttr('UsdPreviewSurface')
                shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set((.035,.043,.05))
                self.lamp=shader.CreateInput('emissiveColor',Sdf.ValueTypeNames.Color3f)
                material.CreateSurfaceOutput().ConnectToSource(shader.CreateOutput('surface',Sdf.ValueTypeNames.Token))
                UsdShade.MaterialBindingAPI.Apply(obj.GetPrim()).Bind(material)
                self.lamp_color=obj.GetDisplayColorAttr()

    def set_recording(self,recording):
        red=(1.,.006,.004)
        self.lamp.Set(red if recording else (0.,0.,0.))
        self.lamp_color.Set([red if recording else (.035,.043,.05)])
        if (self.lamp.Get()[0]>.5)!=recording:
            raise ValueError('USD REC indicator differs from recording state')

    def place(self,poses,angles):
        self.ops['BASELINK'].Set(matrix(*poses['BASELINK']))
        for name,angle in angles.items():
            if name in self.ops:
                self.ops[name].Set(float(np.degrees(angle)))


class CadSurface:
    """Intersect actual horizontal IFC triangles with the centre of the straight flights."""
    def __init__(self,stage,steps):
        from pxr import Usd,UsdGeom
        intervals=[]
        for p in Usd.PrimRange(stage.GetPrimAtPath('/Building')):
            if not p.IsA(UsdGeom.Mesh):
                continue
            mesh=UsdGeom.Mesh(p)
            xyz=np.asarray(mesh.GetPointsAttr().Get())
            if xyz[:,0].min()>steps.x or xyz[:,0].max()<steps.x:
                continue
            faces=xyz[np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1,3)]
            use=(np.ptp(faces[:,:,2],axis=1)<.0001)&(faces[:,0,2]>=-.02)&(faces[:,0,2]<=3.82)
            for tri in faces[use]:
                ys=[]
                for v,w in zip(tri,np.roll(tri,-1,axis=0)):
                    if (v[0]<=steps.x<w[0]) or (w[0]<=steps.x<v[0]):
                        ys.append(v[1]+(w[1]-v[1])*(steps.x-v[0])/(w[0]-v[0]))
                if len(ys)==2 and max(ys)>steps.pads[0] and min(ys)<steps.pads[-1]:
                    intervals.append([min(ys),max(ys),np.mean(tri[:,2])])
        self.planes=np.asarray(intervals).T
        self.steps=steps

    def measure(self,stage,rig,robot,contacts):
        from pxr import UsdGeom
        cache=UsdGeom.XformCache()
        lo,hi,z=self.planes
        result=[]
        for leg,stance,_ in contacts:
            name=leg+'_FOOT_Link'
            m=np.asarray(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(rig.paths[name])))
            xyz=robot.soles[leg]@m[:3,:3]+m[3,:3]
            y=xyz[:,1,None]
            nominal=self.steps.height(y)
            inside=(lo<=y)&(y<=hi)&(abs(z-nominal)<self.steps.rise+.002)
            floor=np.max(np.where(inside,z,-np.inf),axis=1)
            if not np.isfinite(floor).all():
                raise ValueError(f'No CAD support below {leg} at y={y[~np.isfinite(floor)].ravel()}')
            result.append((leg,stance,float(min(xyz[:,2]-floor))))
        return result


class View:
    def __init__(self,stage,path,size):
        from pxr import UsdGeom
        import omni.replicator.core as rep
        cam=UsdGeom.Camera.Define(stage,path)
        self.transform=cam.AddTransformOp()
        self.focal=cam.CreateFocalLengthAttr()
        self.size=np.array(size)
        cam.CreateHorizontalApertureAttr(36)
        cam.CreateVerticalApertureAttr(36*size[1]/size[0])
        cam.CreateClippingRangeAttr((.024,150))
        self.rp=rep.create.render_product(path,tuple(size))
        self.rgb=rep.AnnotatorRegistry.get_annotator('rgb')
        self.rgb.attach(self.rp)

    def place(self,eye,basis,lens):
        self.eye,self.basis,self.lens=eye,basis,lens
        self.transform.Set(matrix(eye,self.basis))
        self.focal.Set(float(lens))

    def bounds(self,points):
        view=(points-self.eye)@self.basis
        pixels=view[:,:2]*np.array([1,-1])/np.maximum(.001,-view[:,2:])*self.lens*self.size[0]/36+self.size/2
        return np.r_[pixels.min(0),pixels.max(0)]


LABELS=['[人形模式] 一楼跟拍录制中','[暂停录制] 一楼拍摄完成，切换四足模式上楼',
        '[四足转场] 暂停拍摄，正在攀爬楼梯 (1F → 2F)','[准备续拍] 到达二楼平台，恢复人形高机位',
        '[人形模式] 到达二楼，恢复跟拍录制']
NODES=['1F 跟拍','开始变形','变形中','四足站稳','第一跑爬楼','中间平台','第二跑爬楼','二楼起身','2F 跟拍']


def hud(im,box,dist,tc,fps,phase,font,small):
    d=ImageDraw.Draw(im,'RGBA')
    w,h=im.size
    d.rectangle((0,0,w,30),fill=(8,17,23,168))
    d.rectangle((0,h-38,w,h),fill=(8,17,23,176))
    d.text((w/2,3),'元仔  /  云台相机',font=small,anchor='ma',fill='white')
    d.text((w-12,3),f'00:{tc//fps//60:02}:{tc//fps%60:02}:{tc%fps:02}',font=small,anchor='ra',fill='white')
    d.text((15,h-34),LABELS[phase],font=font,fill='white')
    if box is None:
        d.rectangle((0,31,w,h-39),fill=(5,12,18,19))
        for x in (15,21):
            d.rectangle((x,9,x+2,20),fill='#e2b876')
        d.text((34,3),'STANDBY · 暂停录制',font=small,fill='#e2b876')
        return False,False
    if tc%fps<fps*.65:
        d.ellipse((15,10,25,20),fill='#ff454d')
    d.text((34,3),'REC',font=small,fill='white')
    for x,sx in [(20,1),(w-20,-1)]:
        for y,sy in [(45,1),(h-52,-1)]:
            d.line([(x+sx*23,y),(x,y),(x,y+sy*16)],fill='white',width=2)
    x0,y0,x1,y1=box
    tracking=bool(x1>=0 and x0<w and y1>32 and y0<h-38)
    if tracking:
        x0,x1=np.clip([x0,x1],2,w-3)
        y0,y1=np.clip([y0,y1],32,h-40)
        d.rectangle((x0,y0,x1,y1),outline='#65f4a5',width=2)
        d.text((max(5,min(x0,w-225)),max(31,y0-24)),f'SUBJECT TRACKING  ·  {dist:.1f} m',
               font=small,fill='#8dffb8',stroke_width=2,stroke_fill='#19362d')
    return True,tracking


def shot(t,cloud,poses,neutral,rig,left,right,gimbal,boundaries,recording):
    base,body=poses['BASELINK']
    center=(np.min(cloud,axis=0)+np.max(cloud,axis=0))/2
    a,_,c,_=boundaries
    eye,basis,lens,pivot,reference=gimbal.pose((base,body),neutral,center if recording else None,
                                                None if recording else t-a)
    rig.gimbal.Set(matrix(*pivot))
    right.place(eye,basis,lens)
    blend=ramp(t,a-.9,a+.75)
    finish=ramp(t,c-.65,c+2.4)
    aim=base+(center-base)*(.44-.39*blend+.35*finish)
    offset=(1-blend)*np.array([2.70,.48,1.08])+blend*np.array([1.85,.32,1.10])
    # Enter the open stairwell before the upstairs slab intersects the side view.
    well=ramp(base[1],9.12,9.87)*(1-ramp(base[1],18.15,19.0))
    offset=offset*(1-well)+np.array([.69,-1.18,.94])*well
    offset=offset*(1-finish)+finish*np.array([2.0,.50,1.16])
    left.place(aim+offset,camera_basis(aim+offset,aim),22.-2*blend+2*finish)
    if recording:
        return right.bounds(cloud),np.linalg.norm(center-eye),reference
    return None,None,reference


def render(args,cfg):
    from isaacsim import SimulationApp
    app=SimulationApp({'headless':True,'multi_gpu':False,'disable_viewport_updates':True,
                       'renderer':'RealTimePathTracing'})
    from pxr import UsdGeom,UsdLux
    import omni.replicator.core as rep
    import omni.usd
    from isaacsim.core.experimental.utils.semantics import add_labels
    from isaacsim.core.utils.stage import open_stage,is_stage_loading
    if not open_stage(str(cfg['scene'])):
        raise OSError(str(cfg['scene']))
    while is_stage_loading():
        app.update()
    stage=omni.usd.get_context().get_stage()
    stage.SetEditTarget(stage.GetSessionLayer())
    fill=UsdLux.SphereLight.Define(stage,'/Film/UpperFill')
    fill.CreateRadiusAttr(.40)
    fill.CreateIntensityAttr(24000)
    fill.CreateColorAttr((1.,.95,.88))
    fill.AddTranslateOp().Set((10.0,20.5,6.76))
    steps=Stairs(read(cfg['geometry'])['architecture'])
    robot=Robot(cfg['urdf'])
    actor=Actor(stage,cfg,steps)
    rig=Rig(stage,robot)
    add_labels(stage.GetPrimAtPath(rig.paths['BASELINK']),labels=['t1'])
    cad=CadSurface(stage,steps)
    size=cfg['view_size']
    left,right=[View(stage,'/Film/'+n,size) for n in ('Witness','Onboard')]
    def segmentation(view):
        ann=rep.AnnotatorRegistry.get_annotator('semantic_segmentation',init_params={'colorize':False})
        ann.attach(view.rp)
        return ann
    def pixels(ann,label):
        labels=ann.get_data()
        ids=[int(k) for k,v in labels['info']['idToLabels'].items() if v.get('class')==label]
        return np.isin(np.asarray(labels['data']).reshape(size[1],size[0]),ids)
    subject_mask,robot_mask=segmentation(right),segmentation(left)
    file=subprocess.check_output(['fc-match','-f','%{file}',cfg['font_family']],text=True)
    font,small=[ImageFont.truetype(file,n) for n in (23,16)]
    fps=cfg['fps']
    timeline=FilmTimeline(cfg)
    gimbal=OnboardGimbal(cfg['gimbal'])
    count=round(timeline.boundaries[-1]*fps)
    keys=[round(sec*fps) for sec in cfg['key_seconds']]
    dest=args.output
    dest.mkdir(exist_ok=True,parents=True)
    encoder=None
    rows=[]
    tiles=[]
    for i in sorted(set(keys)|{timeline.cuts[0]-1}) if args.preview else range(count):
        t=i/fps
        phase,recording,tc=timeline.at(i)
        if not rows or recording!=rows[-1]['recording']:
            rig.set_recording(recording)
        performance=actor.steps.sample(t)
        poses,angles,errors,neutral=robot.pose(t,steps,cfg)
        rig.place(poses,angles)
        if phase==2:
            errors=cad.measure(stage,rig,robot,errors)
        cloud=actor.pose(t,performance)
        box,distance,reference=shot(t,cloud,poses,neutral,rig,left,right,gimbal,timeline.boundaries,recording)
        rep.orchestrator.step(rt_subframes=5 if not rows or args.preview else 2,delta_time=0,pause_timeline=True)
        images=[Image.fromarray(np.asarray(v.rgb.get_data())[:,:,:3]) for v in (left,right)]
        robot_pixels=int(pixels(robot_mask,'t1').sum())
        yy,xx=np.nonzero(pixels(subject_mask,'subject')) if recording else ((),())
        visible=bool(len(xx))
        center_error=(float(np.hypot(xx.mean()/size[0]-.5,yy.mean()/size[1]-.5)) if visible else None)
        mask_height=(float(np.ptp(yy)+1)/max(1.,box[3]-box[1]) if visible else 0.)
        # Read back the USD camera and wheel transforms used by these render products.
        cam=np.asarray(right.transform.Get())
        pitch=np.degrees(np.arcsin(np.clip(-cam[2,2],-1,1)))
        roll=np.degrees(np.arctan2(cam[0,2],cam[1,2]))
        ref_eye,ref_basis=reference
        camera=(roll,pitch,pitch-np.degrees(np.arcsin(-ref_basis[2,2])),cam[3,2]-ref_eye[2])
        drive=None
        if neutral[2]==0:
            base=np.asarray(rig.ops['BASELINK'].Get())
            yaw=np.arctan2(-base[1,0],base[1,1])
            turns=[sum(np.radians(rig.ops[leg+'_'+part+'_Link'].Get())
                       for part in ('HIP_PITCH','KNEE','FOOT')) for leg in robot.wheels]
            drive=(base[3,:2].copy(),yaw,np.array(turns))
        rec_hud,tracking=hud(images[1],box,distance,tc,fps,phase,font,small)
        rows.append(dict(i=i,phase=phase,visible=visible,pixels=len(xx),center_error=center_error,mask_height=mask_height,
                         camera=camera,drive=drive,recording=rec_hud,tracking=tracking,tc=tc,
                         box=box,dist=distance,feet=errors,robot_pixels=robot_pixels))
        full=Image.new('RGB',(size[0]*2,size[1]))
        full.paste(images[0]); full.paste(images[1],(size[0],0))
        if i in keys:
            k=keys.index(i)
            filename={0:'key_1f_film',2:'key_transform',4:'key_stair_climb',8:'key_2f_film'}.get(k)
            if filename:full.save(dest/(filename+'.png'))
            tile=full.resize((960,270),Image.Resampling.LANCZOS)
            d=ImageDraw.Draw(tile)
            d.rectangle((0,0,142,23),fill='#182830')
            d.text((5,1),f'{t:05.2f}s  {NODES[k]}',font=small,fill='white')
            tiles.append(tile)
        if not args.preview:
            if encoder is None:
                encoder=subprocess.Popen(['ffmpeg','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24',
                    '-s',f'{full.width}x{full.height}','-r',str(fps),'-i','-','-an','-c:v','libx264',
                    '-preset','fast','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',
                    str(dest/'pending.mp4')],stdin=subprocess.PIPE)
            encoder.stdin.write(full.tobytes())
        if i%50==0 or args.preview or robot_pixels<150 or (recording and not visible):
            print('FRAME',i,'subject pixels',len(xx),'robot pixels',robot_pixels,'RGB ranges',
                  [im.getextrema()[0] for im in images],flush=True)
    sheet=Image.new('RGB',(2880,810))
    for k,tile in enumerate(tiles):sheet.paste(tile,(k%3*960,k//3*270))
    sheet.save(dest/'qa_contact_sheet.jpg',quality=94)
    if encoder:
        encoder.stdin.close()
        if encoder.wait():raise RuntimeError('H.264 encoding failed')
        audit(dest,rows,actor.audit,count,fps,size,robot.wheels)
    app.close()


def audit(dest,rows,assets,count,fps,size,wheels):
    path=dest/'pending.mp4'
    subprocess.run(['ffmpeg','-v','error','-xerror','-i',str(path),'-f','null','-'],check=True)
    stream=json.loads(subprocess.check_output(['ffprobe','-v','error','-count_frames','-select_streams','v:0',
        '-show_streams','-of','json',str(path)],text=True))['streams'][0]
    if (int(stream['nb_read_frames']),stream['codec_name'],stream['pix_fmt'],stream['width'],stream['height'],
        stream['avg_frame_rate'])!=(count,'h264','yuv420p',size[0]*2,size[1],f'{fps}/1'):
        raise ValueError('Decoded movie differs from requested format or frame count')
    stance=[f[2] for r in rows if r['phase']==2 for f in r['feet'] if f[1]]
    swing=[f[2] for r in rows if r['phase']==2 for f in r['feet'] if not f[1]]
    filming=[r for r in rows if r['recording']]
    transit=[r for r in rows if r['phase'] in (1,2,3)]
    last_1f=sum(r['phase']==0 for r in rows)-1
    if (any(r['recording']!=(r['phase'] in (0,4)) or r['tracking']!=r['recording'] for r in rows)
        or any(r['tc']!=last_1f for r in transit) or any(r['tc']!=i for i,r in enumerate(filming))):
        raise ValueError('REC, subject tracking or timecode differs from the recording phases')
    metrics={'duration_s':float(stream['duration']),'decoded_frames':count,'fps':fps,
             'recording_frames':len(filming),'standby_transit_frames':len(transit),
             'standby_rec_hud_frames':sum(r['recording'] for r in transit),
             'standby_tracking_box_frames':sum(r['tracking'] for r in transit),'frozen_timecode_frame':last_1f,
             'resolution':[stream['width'],stream['height']],'codec':'h264','pixel_format':'yuv420p',
             'render_engine':'Isaac Sim 6.2 RTX','motion':'kinematic','assets':assets,
             'third_person_robot_visible_frames':sum(r['robot_pixels']>0 for r in rows),
             'third_person_robot_min_pixels':min(r['robot_pixels'] for r in rows),
             'four_leg_support':{'measurement':'Rendered USD link transforms and factory STL hull vertices against sceneCAD centreline triangle surfaces',
                    'stance_samples':len(stance),'mean_absolute_m':float(np.mean(np.abs(stance))),
                    'max_absolute_m':float(np.max(np.abs(stance))),'swing_min_clearance_m':float(min(swing))}}
    lateral_speed=[]
    wheel_error=[]
    radius,offset=np.array(list(wheels.values())).T
    for prev,cur in zip(rows,rows[1:]):
        if prev['drive'] is None or cur['drive'] is None:
            continue
        p0,y0,w0=prev['drive']
        p1,y1,w1=cur['drive']
        dyaw=np.arctan2(np.sin(y1-y0),np.cos(y1-y0))
        mid=y0+dyaw/2
        forward=np.array([np.cos(mid),np.sin(mid)])
        lateral_speed.append(abs((p1-p0)@[-forward[1],forward[0]])*fps)
        wheel_error.append(np.abs(radius*(w1-w0)-(p1-p0)@forward+offset*dyaw)*fps)
    camera=np.array([r['camera'] for r in rows if r['phase']==2])
    metrics.update(biped_max_lateral_speed_m_s=float(max(lateral_speed)),
                   biped_intervals=len(lateral_speed),biped_max_wheel_speed_error_m_s=float(np.max(wheel_error)),
                   climb_camera_samples=len(camera),climb_camera_roll_deg_range=[min(camera[:,0]),max(camera[:,0])],
                   climb_camera_pitch_deg_range=[min(camera[:,1]),max(camera[:,1])],
                   climb_camera_pitch_ripple_deg=float(np.ptp(camera[:,2])),climb_camera_heave_m=float(np.ptp(camera[:,3])),
                   camera_ripple_measurement='Peak-to-peak rendered USD lens elevation angle and world Z minus the ungaited mount with the same parked gimbal orientation.')
    if max(lateral_speed)>=.005 or np.max(wheel_error)>=.0001:
        raise ValueError(f'Differential drive residuals: lateral={max(lateral_speed)}, wheels={np.max(wheel_error)}')
    if max(np.abs(stance))>=1e-6 or min(swing)<-1e-6:
        raise ValueError(f'CAD foot clearance: stance={max(np.abs(stance))}, swing={min(swing)}')
    if min(np.ptp(camera[:,0]),np.ptp(camera[:,2]))<1 or np.ptp(camera[:,3])<.01:
        raise ValueError('Climb camera lacks measured attitude or height response')
    for phase,label in ((0,'follow_1f'),(4,'follow_2f')):
        rr=[r for r in rows if r['phase']==phase]
        errors=[r['center_error'] for r in rr if r['visible']]
        inside=[r for r in rr if r['visible'] and min(r['box'][:2])>=0 and r['box'][2]<=size[0] and r['box'][3]<=size[1]]
        if len(inside)!=len(rr) or min(r['mask_height'] for r in rr)<.95:
            raise ValueError(f'{label} framing or obstruction at frame {min(rr,key=lambda r:r["mask_height"])["i"]}')
        metrics[label]=dict(frames=len(rr),mask_visible_fraction=len(errors)/len(rr),
                 full_body_projected_in_frame_fraction=len(inside)/len(rr),
                 minimum_visible_to_projected_height_ratio=min(r['mask_height'] for r in rr),
                 mean_subject_pixel_area_fraction=float(np.mean([r['pixels'] for r in rr]))/np.prod(size),
                 mean_normalized_center_offset=float(np.mean(errors)) if errors else None,
                 p95_normalized_center_offset=float(np.percentile(errors,95)) if errors else None,
                 distance_m=[min(r['dist'] for r in rr),max(r['dist'] for r in rr)])
    os.replace(path,dest/'dual-view-demo.mp4')
    (dest/'metrics.json').write_text(json.dumps(metrics,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--config',required=True,type=Path)
    p.add_argument('--output',type=Path,default=Path('.'))
    p.add_argument('--preview',action='store_true')
    args=p.parse_args()
    cfg=read(args.config)
    for key in ('scene','geometry','urdf','character','walk','wave'):
        cfg[key]=(args.config.resolve().parent/cfg[key]).resolve()
    render(args,cfg)

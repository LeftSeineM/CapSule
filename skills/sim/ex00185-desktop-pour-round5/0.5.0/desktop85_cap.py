"""EX001-85 measured desktop, Isaac/PhysX contact-only CAP experiment."""
import argparse
import json
import os
import sys
import time
import traceback
from pathlib import Path

os.environ['ROBODOJO_EX001_GRIPPER'] = 'rm001_g1_dvt1'
repo = Path(os.environ['DESKTOP85_ROBODOJO'])
sys.path[:0] = [str(repo), str(repo/'x1pro'), str(repo/'x1pro/noodle_scene/noodle_expert')]
from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument('--output', required=True)
parser.add_argument('--round', type=int, choices=(1, 2, 3, 4, 5), default=5)
parser.add_argument('--preview', action='store_true')
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
out = Path(args.output)
out.mkdir(parents=True, exist_ok=False)
app = AppLauncher(args).app
writers = []
result = {'task': 'EX001-85 bottle into black bowl', 'round': args.round, 'status': 'initializing', 'lift_target_m': .42, 'stages': []}

try:
    import numpy as np
    import torch
    import carb
    from PIL import Image, ImageDraw
    from scipy.spatial.transform import Rotation, Slerp
    from scipy.interpolate import PchipInterpolator
    from pxr import Usd, UsdGeom, UsdPhysics, UsdShade, PhysxSchema, Gf, Vt, Sdf
    import isaaclab.sim as su
    from isaaclab.assets import Articulation, RigidObject, RigidObjectCfg
    from isaacsim.core.simulation_manager import SimulationManager
    import omni.replicator.core as rep
    from env.robot_manager.robot_config.ex001 import get_robot_config
    from env.robot_manager.ex001_variants import gripper_profile, map_mimic_targets, nominal_tcp, optical_camera_config
    from kinematics import Kinematics
    from granular import shell, disk, cap, collision
    from physical_contact import guard_objects
    from utils.save_file import VideoStreamWriter

    dt = 1/240
    fps = 10
    sim = su.SimulationContext(su.SimulationCfg(dt=dt, device=args.device, use_fabric=False))
    SimulationManager.enable_fabric(False)
    stage = sim.stage
    for name in ('/physics/updateToUsd', '/physics/updateParticlesToUsd'):
        carb.settings.get_settings().set_bool(name, True)
    carb.settings.get_settings().set_bool('/physics/suppressReadback', False)

    def mat(name, color, opacity=1.):
        material = UsdShade.Material.Define(stage, '/World/Materials/'+name)
        shader = UsdShade.Shader.Define(stage, str(material.GetPath())+'/Surface')
        shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.48)
        shader.CreateInput('opacity', Sdf.ValueTypeNames.Float).Set(opacity)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
        return material

    wood = mat('Wood', (.48,.35,.21)); wall = mat('Wall', (.63,.65,.65))
    gray = mat('Frame', (.36,.38,.39)); white = mat('Paper', (.94,.94,.91))
    black = mat('Black', (.015,.016,.018)); plastic = mat('BottlePlastic', (.77,.73,.75))
    bottom_plastic = mat('BottlePinkBase', (.72,.36,.47))
    pink = mat('PinkGrains', (.9,.13,.43))
    friction = UsdShade.Material.Define(stage, '/World/Materials/Contact')
    ph = UsdPhysics.MaterialAPI.Apply(friction.GetPrim())
    ph.CreateStaticFrictionAttr(.9); ph.CreateDynamicFrictionAttr(.7); ph.CreateRestitutionAttr(0.)

    def bind(prim, material):
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)

    def box(path, pos, size, material, physical=False):
        obj = UsdGeom.Cube.Define(stage,path); obj.CreateSizeAttr(1.)
        obj.AddTranslateOp().Set(Gf.Vec3d(*pos)); obj.AddScaleOp().Set(Gf.Vec3f(*size))
        bind(obj.GetPrim(), material)
        if physical: collision(obj.GetPrim(), friction)
        return obj

    # Robot base +X forward/+Y left -> world +Y forward/+X right.
    table_z = .7423
    bottle_start = np.array([-.245,.755,table_z+.001])
    bowl_xy = np.array([.204,.700])
    board_xy = np.array([-.011,.876])
    box('/World/Floor',(0,.3,-.025),(5.,5.,.05),gray,True)
    box('/World/Table',(0,.691,table_z-.022), (1.15,.602,.044),wood,True)
    # Texture from RoboDojo's existing bamboo material.
    tex = repo/'Assets/Material/material_0114/Bamboo_Planks_BaseColor.png'
    surf = UsdGeom.Mesh.Define(stage,'/World/WoodSurface')
    surf.CreatePointsAttr([(-.575,.390,table_z+.0001),(.575,.390,table_z+.0001),(.575,.992,table_z+.0001),(-.575,.992,table_z+.0001)])
    surf.CreateFaceVertexCountsAttr([4]); surf.CreateFaceVertexIndicesAttr([0,1,2,3]); surf.CreateSubdivisionSchemeAttr('none')
    pv = UsdGeom.PrimvarsAPI(surf).CreatePrimvar('st',Sdf.ValueTypeNames.TexCoord2fArray,UsdGeom.Tokens.vertex); pv.Set([(0,0),(1,0),(1,1),(0,1)])
    if tex.is_file():
        uv = UsdShade.Shader.Define(stage,'/World/Materials/Wood/UV'); uv.CreateIdAttr('UsdPrimvarReader_float2'); uv.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st'); uv.CreateOutput('result',Sdf.ValueTypeNames.Float2)
        t = UsdShade.Shader.Define(stage,'/World/Materials/Wood/Texture'); t.CreateIdAttr('UsdUVTexture'); t.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(tex))); t.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(),'result');t.CreateInput('wrapS',Sdf.ValueTypeNames.Token).Set('repeat');t.CreateInput('wrapT',Sdf.ValueTypeNames.Token).Set('repeat');t.CreateInput('scale',Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(.77,.67,.60,1.)); t.CreateOutput('rgb',Sdf.ValueTypeNames.Float3)
        UsdShade.Shader.Get(stage,'/World/Materials/Wood/Surface').CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).ConnectToSource(t.ConnectableAPI(),'rgb')
    bind(surf.GetPrim(),wood)
    box('/World/BackWall',(0,1.035,1.3),(1.55,.025,2.6),wall)
    for x in (-.73,0.,.73): box('/World/Frame'+str(int((x+.73)*100)),(x,1.018,1.3),(.022,.025,2.6),gray)
    box('/World/Paper',(*board_xy,table_z+.0009),(.297,.210,.001),white)
    for row in range(7):
        for col in range(10):
            if (row+col)%2==0:
                box(f'/World/PaperSquare_{row}_{col}',(board_xy[0]+(col-4.5)*.0234,board_xy[1]+(row-3)*.0234,table_z+.0016),(.0234,.0234,.0003),black)

    def root_at(name,xyz):
        obj = UsdGeom.Xform.Define(stage,'/World/'+name)
        obj.AddTranslateOp().Set(Gf.Vec3d(*xyz))
        return str(obj.GetPath())

    def show(path, material):
        for prim in Usd.PrimRange(stage.GetPrimAtPath(path)):
            if prim.IsA(UsdGeom.Mesh) or prim.IsA(UsdGeom.Cylinder):
                UsdGeom.Imageable(prim).MakeVisible(); bind(prim,material)

    bowl_path = root_at('BlackBowl', [*bowl_xy,table_z])
    bowl_profile = [(0.032,.027,.004),(.045,.040,.022),(.065,.060,.052),(.075,.071,.084)]
    shell(stage,bowl_path+'/Walls',bowl_profile,friction,n=40)
    disk(stage,bowl_path+'/Bottom',.034,.004,.008,friction)
    show(bowl_path,black)
    bottle_path = root_at('Bottle',bottle_start)
    # The photographed vessel has a white flip lid and perforated top. Use
    # reusable convex wall/cap construction; scale the cap to the observed rim.
    shell(stage,bottle_path+'/Body',[(.025,.022,.006),(.030,.027,.025),(.028,.025,.072),(.023,.020,.092),(.022,.019,.101)],friction,n=32)
    disk(stage,bottle_path+'/Base',.026,.003,.006,friction)
    cap_root = UsdGeom.Xform.Define(stage,bottle_path+'/Cap');cap_root.AddTranslateOp().Set(Gf.Vec3d(0,0,-.0015));cap_root.AddScaleOp().Set(Gf.Vec3f(.79,.79,.80))
    cap(stage,bottle_path+'/Cap',friction)
    show(bottle_path+'/Body',plastic);show(bottle_path+'/Base',bottom_plastic);show(bottle_path+'/Cap',white)
    # The visible shell represents frosted plastic and a pink filled lower band.
    for prim in Usd.PrimRange(stage.GetPrimAtPath(bottle_path+'/Body')):
        if prim.IsA(UsdGeom.Mesh) and prim.GetName().startswith('Segment0_'):
            bind(prim,bottom_plastic)
    lid=UsdGeom.Cylinder.Define(stage,bottle_path+'/Lid');lid.CreateRadiusAttr(.024);lid.CreateHeightAttr(.004);lid.AddTranslateOp().Set(Gf.Vec3d(-.041,.002,.107));lid.AddRotateYOp().Set(35.);bind(lid.GetPrim(),white);collision(lid.GetPrim(),friction)
    box(bottle_path+'/Hinge',(-.023,0,.103),(.013,.012,.006),white,True)
    bottle_prim=stage.GetPrimAtPath(bottle_path)
    UsdPhysics.RigidBodyAPI.Apply(bottle_prim).CreateKinematicEnabledAttr(False)
    UsdPhysics.MassAPI.Apply(bottle_prim).CreateMassAttr(.055)
    rb=PhysxSchema.PhysxRigidBodyAPI.Apply(bottle_prim); rb.CreateSolverPositionIterationCountAttr(24); rb.CreateSolverVelocityIterationCountAttr(8)
    bottle=RigidObject(RigidObjectCfg(prim_path=bottle_path,spawn=None))

    from omni.physx.scripts import particleUtils,physicsUtils
    owner=next(p.GetPath() for p in stage.Traverse() if p.IsA(UsdPhysics.Scene))
    system=particleUtils.add_physx_particle_system(stage,Sdf.Path('/World/PinkParticleSystem'),simulation_owner=owner,contact_offset=.00135,rest_offset=.0011,particle_contact_offset=.00135,solid_rest_offset=.0011,fluid_rest_offset=.00065,enable_ccd=True,solver_position_iterations=16,max_velocity=3.,global_self_collision_enabled=True,non_particle_collision_enabled=True)
    pm='/World/Materials/ParticlePhysics';particleUtils.add_pbd_particle_material(stage,pm,friction=.15,particle_friction_scale=1.,damping=.05,cohesion=0.,adhesion=0.,gravity_scale=1.)
    physicsUtils.add_physics_material_to_prim(stage,system.GetPrim(),Sdf.Path(pm))
    pts=np.array([[x,y,z] for z in np.arange(.010,.035,.0038) for x in np.arange(-.019,.020,.0038) for y in np.arange(-.019,.020,.0038) if x*x+y*y<.019**2],dtype=np.float32)+bottle_start.astype(np.float32)
    pp=Sdf.Path('/World/PinkParticles'); particleUtils.add_physx_particleset_pointinstancer(stage,pp,Vt.Vec3fArray.FromNumpy(pts),Vt.Vec3fArray.FromNumpy(np.zeros_like(pts)),system.GetPath(),True,False,0,.000005,0.,num_prototypes=1,prototype_indices=[0]*len(pts))
    inst=UsdGeom.PointInstancer.Get(stage,pp); proto=UsdGeom.Sphere.Get(stage,pp.AppendChild('particlePrototype0'));proto.CreateRadiusAttr(.0011);bind(proto.GetPrim(),pink)

    light=su.DomeLightCfg(intensity=1100,color=(1.,1.,1.));light.func('/World/Dome',light)
    cfg=get_robot_config();cfg.prim_path='/World/EX001';cfg.init_state.pos=(0,0,0);cfg.init_state.rot=(.707106781,0,0,.707106781);cfg.init_state.joint_pos['lift_joint']=.42
    for side in ('left','right'):
        for i in range(1,7):cfg.init_state.joint_pos[f'{side}_arm_joint{i}']=0.
    cfg.init_state.joint_pos['head_pitch_joint']=0.;cfg.init_state.joint_pos['head_yaw_joint']=0.
    cfg.actuators['lift_joint'].stiffness=200000.;cfg.actuators['lift_joint'].damping=5000.
    robot=Articulation(cfg);profile=gripper_profile()
    for prim in Usd.PrimRange(stage.GetPrimAtPath('/World/EX001')):
        if '_gripper_' in str(prim.GetPath()) and prim.HasAPI(UsdPhysics.CollisionAPI):UsdShade.MaterialBindingAPI.Apply(prim).Bind(friction,materialPurpose='physics')
    cameras={}
    def camera(name,path,position,rotation,size,focal,aperture):
        cam=UsdGeom.Camera.Define(stage,path);cam.AddTranslateOp().Set(Gf.Vec3d(*position));cam.AddOrientOp().Set(Gf.Quatf(rotation[0],Gf.Vec3f(*rotation[1:])))
        cam.CreateFocalLengthAttr(focal);cam.CreateHorizontalApertureAttr(aperture);cam.CreateVerticalApertureAttr(aperture*size[1]/size[0]);cam.CreateClippingRangeAttr(Gf.Vec2f(.005,20.))
        rp=rep.create.render_product(path,size);ann=rep.AnnotatorRegistry.get_annotator('rgb');ann.attach(rp);cameras[name]=(ann,size)

    # Real 85 camera derived from live85 URDF at lift .42 m. World transform
    # is a 90-degree rotation about Z; use USD camera -Z forward/+Y up.
    Rbase=Rotation.from_euler('z',90,degrees=True).as_matrix()
    real_R=np.array([[0,-.563527756,.82609713],[-1,0,0],[0,-.82609713,-.563527756]])
    r=Rotation.from_matrix(Rbase@real_R@np.diag([1,-1,-1])).as_quat()
    camera('head','/World/HeadCamera',Rbase@np.array([.163728278,0,1.29132811]),r[[3,0,1,2]],(1280,720),12.,12.*1280/722.925476)
    for side in ('left','right'):
        c=optical_camera_config(profile['urdf'],side+'_arm_link6',side+'_arm_gripper_camera_color_frame','wrist')
        camera(side,'/World/EX001/'+c['link']+'/CAPWrist',c['pos'],c['ori'],(640,480),10.,15.)
    ov=rep.create.camera(position=(.92,-.15,1.65),look_at=(0,.66,.85),focal_length=24,clipping_range=(.01,20))
    rp=rep.create.render_product(ov,(960,720));ann=rep.AnnotatorRegistry.get_annotator('rgb');ann.attach(rp);cameras['overview']=(ann,(960,720))
    sim.reset();robot.update(dt);bottle.update(dt)
    names=list(robot.joint_names);index={n:i for i,n in enumerate(names)};target=robot.data.default_joint_pos.clone()
    for side in ('left','right'):target[0,index[side+'_arm_gripper']]=0.
    map_mimic_targets(target,names,profile);robot.write_joint_state_to_sim(target,torch.zeros_like(target));robot.reset()
    audit=guard_objects([bottle],stage,UsdPhysics)
    def physics_step():
        map_mimic_targets(target,names,profile);robot.set_joint_position_target(target);robot.write_data_to_sim();sim.step(render=False);robot.update(dt);bottle.update(dt)
    for _ in range(240):physics_step()
    def particles():return np.asarray(inst.GetPositionsAttr().Get(),dtype=np.float32).copy()
    def bottle_pose():
        a=bottle.data.root_state_w[0,:7].cpu().numpy(); T=np.eye(4);T[:3,3]=a[:3];T[:3,:3]=Rotation.from_quat(a[[4,5,6,3]]).as_matrix();return T
    def stats():
        p=particles();b=bottle_pose();local=(p-b[:3,3])@b[:3,:3];h=p[:,2]-table_z;rad=np.linalg.norm(p[:,:2]-bowl_xy,axis=1)
        inside=(h>.006)&(h<.085)&(rad<np.interp(h,[.008,.022,.052,.084],[.027,.040,.060,.071]))
        inner_radius=np.interp(local[:,2],[.006,.025,.072,.092,.101],[.022,.027,.025,.020,.019])
        retained=(local[:,2]>0)&(local[:,2]<.107)&(np.linalg.norm(local[:,:2],axis=1)<inner_radius+.002)
        inside &= ~retained
        return {'count':len(p),'in_bowl':int(inside.sum()),'in_bottle':int(retained.sum()),'elsewhere':int((~inside&~retained).sum())}
    for _ in range(12):sim.render()
    def frame(name):
        ann,size=cameras[name]; data=np.asarray(ann.get_data());assert data.shape[:2]==(size[1],size[0]),(name,data.shape);return data[...,:3].astype(np.uint8)
    for name in cameras:Image.fromarray(frame(name)).save(out/(name+'_initial.png'))
    stage.GetRootLayer().Export(str(out/'scene.usda'))
    result.update(status='scene_rendered',base_frame='world x right, y forward',initial_particles=stats(),actual_lift_m=float(robot.data.joint_pos[0,index['lift_joint']]),bottle_start=bottle_start.tolist(),board_center=board_xy.tolist(),bowl_center=bowl_xy.tolist(),particle_representation='PhysX solid granular surrogate; material properties estimated')
    (out/'result.json').write_text(json.dumps(result,indent=2));print('SCENE_RENDERED',result,flush=True)

    if not args.preview:
        from desktop85_stages import run_cap
        run_cap(locals())
except BaseException as exc:
    result.update(status='failed',error=str(exc));(out/'result.json').write_text(json.dumps(result,indent=2));(out/'failure.txt').write_text(traceback.format_exc());traceback.print_exc()
finally:
    for writer in writers:writer.close()
    app.close()

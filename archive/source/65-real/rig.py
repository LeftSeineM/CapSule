"""Private simulation host. Describe the calibrated fixed-lift articulation and workbench."""
from pathlib import Path
import json
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation as R

ROOT=Path(__file__).resolve().parent
CFG=json.loads((ROOT/"calibration.json").read_text())
SIDES=("left","right")
NAMES=[s+"_arm_"+suffix for s in SIDES for suffix in
       [*[f"joint{i}" for i in range(1,7)],"gripper_left_joint","gripper_right_joint"]]


def description():
    path=ROOT/"asset"/"ex65.urdf"
    if path.exists():
        return path
    source=next(Path.home().glob("bright_x1pro_d3/upstream/RoboDojo-*/Assets/Robots/x1pro_g/x1pro_scene_split_colliders.urdf"))
    robot=ET.parse(source)
    reduced=ET.Element("robot",name="ex65")
    ET.SubElement(reduced,"link",name="base_link")
    for i,s in enumerate(SIDES):
        base=s+"_arm_base_link"
        root=ET.SubElement(reduced,"joint",name=s+"_mount",type="fixed")
        ET.SubElement(root,"parent",link="base_link")
        ET.SubElement(root,"child",link=base)
        ET.SubElement(root,"origin",rpy="0 0 0",xyz=" ".join(map(str,CFG["base"][i])))
        remaining=[base]
        while remaining:
            name=remaining.pop()
            link=robot.find(f"link[@name='{name}']")
            if name==base:
                # The stationary mount and its directly connected shoulder are adjacent.
                for child in link.findall("collision"):
                    link.remove(child)
            reduced.append(link)
            for j in robot.findall("joint"):
                if j.find("parent").get("link")!=name:
                    continue
                key=j.get("name")
                if key in CFG["kin"]:
                    for field in ("origin","limit"):
                        j.find(field).attrib.update(CFG["kin"][key][field])
                elif j.get("type")!="fixed":
                    continue
                reduced.append(j)
                remaining.append(j.find("child").get("link"))
    for v in reduced.iter("mesh"):
        assert Path(v.get("filename")).is_file(),v.get("filename")
    assert {j.get("name") for j in reduced.findall("joint") if j.get("type")!="fixed"}==set(NAMES)
    ET.ElementTree(reduced).write(path,encoding="unicode")
    return path


def rotation(m):
    return tuple(float(x) for x in np.roll(R.from_matrix(m).as_quat(),1))


def make_robot():
    import isaaclab.sim as sim
    from isaaclab.assets import Articulation,ArticulationCfg
    from isaaclab.actuators import ImplicitActuatorCfg
    q=np.column_stack([CFG["home"],[.275,.275],[-.275,-.275]]).ravel()
    cfg=ArticulationCfg(prim_path="/World/EX001",
       spawn=sim.UsdFileCfg(usd_path=str(ROOT/"asset"/"ex65.usd"),
          rigid_props=sim.RigidBodyPropertiesCfg(disable_gravity=True),
          articulation_props=sim.ArticulationRootPropertiesCfg(enabled_self_collisions=True,
                       solver_position_iteration_count=32,solver_velocity_iteration_count=4)),
       init_state=ArticulationCfg.InitialStateCfg(joint_pos=dict(zip(NAMES,map(float,q)))),
       actuators={"arm":ImplicitActuatorCfg(joint_names_expr=["(left|right)_arm_joint[1-6]"],
                                            stiffness=1500.,damping=75.),
                  "gripper":ImplicitActuatorCfg(joint_names_expr=["(left|right)_arm_gripper_(left|right)_joint"],
                                                 stiffness=100.,damping=4.)})
    return Articulation(cfg)


def build_scene(seed):
    import isaaclab.sim as sim
    from pxr import UsdGeom,UsdPhysics,UsdShade,Gf,PhysxSchema
    import omni.usd
    stage=omni.usd.get_context().get_stage()
    mat=sim.RigidBodyMaterialCfg(static_friction=.85,dynamic_friction=.68,restitution=0.)
    collision=sim.CollisionPropertiesCfg(contact_offset=.001,rest_offset=0.)
    def solid(name,xyz,size,color,mobile=False,angle=0.):
        settings=dict(size=tuple(size),collision_props=collision,physics_material=mat,
                      visual_material=None)
        if mobile:
            settings.update(rigid_props=sim.RigidBodyPropertiesCfg(solver_position_iteration_count=24,
                       solver_velocity_iteration_count=4),mass_props=sim.MassPropertiesCfg(density=470.))
        cuboid=sim.CuboidCfg(**settings)
        cuboid.func("/World/"+name,cuboid,translation=tuple(map(float,xyz)),
                    orientation=rotation(R.from_euler("z",angle).as_matrix()))
        prim=stage.GetPrimAtPath("/World/"+name)
        material=UsdShade.Material.Define(stage, "/World/Mat"+name)
        shader=UsdShade.Shader.Define(stage, "/World/Mat"+name+"/Shader")
        from pxr import Sdf
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor",Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        shader.CreateInput("roughness",Sdf.ValueTypeNames.Float).Set(.68)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),"surface")
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)
    rng=np.random.default_rng(seed)
    z=.754+rng.uniform(-.003,.003)
    solid("Worktop",(.76,0,z-.023),(.88,1.20,.046),(.68,.66,.60))
    solid("Wall",(1.46,0,1.12),(.04,4.,2.6),(.54,.56,.62))
    solid("Whiteboard",(1.426,0,1.55),(.02,2.,1.22),(.75,.76,.78))
    solid("Floor",(0,0,-.04),(5.,5.,.08),(.16,.17,.19))
    for i,y in enumerate((-1.65,1.65)):
        solid(f"Side{i}",(0,y,1.1),(4.,.05,2.5),(.62,.62,.61))
    light=sim.DomeLightCfg(intensity=730.,color=(1.,.99,.97))
    light.func("/World/Sky",light)
    fill=sim.DiskLightCfg(intensity=1400.,radius=.72,color=(1.,.97,.93))
    fill.func("/World/Light",fill,translation=(.56,-.35,2.3))
    # Placement recipe stays inside the simulated workspace.
    layout=[("post",.625,.274,.14),("post",.637,-.278,-.1),("post",.78,.303,-.08),
            ("post",.795,-.309,.1),("long",.55,0,np.pi/2),("short",.448,0,np.pi/2),
            ("cap",.752,.403,.06),("roof",.71,-.405,0)]
    rng.shuffle(layout)
    names=[]
    for i,(kind,x,y,yaw) in enumerate(layout):
        name=f"Part{i}"
        names.append("/World/"+name)
        size=CFG["dims"][kind]
        angle=yaw+rng.uniform(-.035,.035)
        pos=(x+rng.uniform(-.008,.008),y+rng.uniform(-.008,.008),z+size[2]/2+.0004)
        if kind!="roof":
            solid(name,pos,size,(.65,.46,.29) if kind=="post" else (.73,.52,.32),True,angle)
            continue
        w,l,h=size
        mesh=UsdGeom.Mesh.Define(stage,"/World/"+name)
        mesh.CreatePointsAttr([(a,b,c) for a in (-l/2,l/2) for b,c in ((-w/2,-h/2),(w/2,-h/2),(0,h/2))])
        mesh.CreateFaceVertexCountsAttr([3,3,4,4,4])
        mesh.CreateFaceVertexIndicesAttr([0,2,1,3,4,5,0,1,4,3,1,2,5,4,2,0,3,5])
        mesh.CreateSubdivisionSchemeAttr("none")
        mesh.CreateDisplayColorAttr([(.025,.20,.105)])
        mesh.AddTranslateOp().Set(Gf.Vec3d(*pos))
        mesh.AddRotateZOp().Set(float(np.degrees(angle)))
        prim=mesh.GetPrim()
        UsdPhysics.CollisionAPI.Apply(prim)
        UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr("convexHull")
        PhysxSchema.PhysxCollisionAPI.Apply(prim).CreateContactOffsetAttr(.001)
        UsdPhysics.RigidBodyAPI.Apply(prim)
        UsdPhysics.MassAPI.Apply(prim).CreateDensityAttr(470.)
    return names

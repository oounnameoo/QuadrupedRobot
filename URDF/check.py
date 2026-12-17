import numpy as np, mujoco, yourdfpy
m=mujoco.MjModel.from_xml_path('rumi.xml'); d=mujoco.MjData(m)
u=yourdfpy.URDF.load('rumi_printed.urdf',build_scene_graph=True,load_meshes=False,build_collision_scene_graph=False)
print('urdf joints',len(u.actuated_joint_names),'links',len(u.link_map),'mass',round(sum(l.inertial.mass for l in u.link_map.values()),3),'mj',m.body_mass.sum().round(3))
rng=np.random.default_rng(0); worst=0
for _ in range(30):
    q={}
    for j in range(1,m.njnt):
        lo,hi=m.jnt_range[j]; q[m.joint(j).name]=rng.uniform(lo,hi)
    d.qpos[:7]=[0,0,0,1,0,0,0]
    for j in range(1,m.njnt): d.qpos[m.jnt_qposadr[j]]=q[m.joint(j).name]
    mujoco.mj_forward(m,d); u.update_cfg(np.array([q[n] for n in u.actuated_joint_names]))
    for leg in ('FL','FR','BL','BR'):
        a=d.site(leg).xpos - d.body('body').xpos
        T=u.get_transform(f'{leg}_calf','body')   # calf frame in body frame
        s=m.site(leg).pos; b=T@np.r_[s,1]
        worst=max(worst,np.linalg.norm(a-b[:3]))
print('max foot position error vs MuJoCo (m):',worst)

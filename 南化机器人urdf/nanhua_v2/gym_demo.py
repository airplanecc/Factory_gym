"""Isaac Gym Preview 4, PhysX, Z up."""
from isaacgym import gymapi
import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np

def main():
    args = argparse.ArgumentParser()
    args.add_argument('--headless', action='store_true')
    opt = args.parse_args()
    root = Path(__file__).resolve().parent
    xml = ET.parse(str(root / 'nanhua.urdf'))
    offset = xml.find("joint[@name='front_left_wheel_joint']/origin")
    track = 2 * float(offset.get('xyz').split()[1])
    radius = track * 0.14 / 0.60
    gym = gymapi.acquire_gym()
    params = gymapi.SimParams()
    params.up_axis = gymapi.UP_AXIS_Z
    params.gravity = gymapi.Vec3(0,0,-9.81)
    params.dt = 1/60
    params.substeps = 4
    params.physx.solver_type = 1
    params.physx.num_position_iterations = 8
    params.physx.num_velocity_iterations = 3
    params.physx.contact_offset = .003
    params.physx.rest_offset = 0.
    params.physx.use_gpu = False
    sim = gym.create_sim(0, -1 if opt.headless else 0, gymapi.SIM_PHYSX, params)
    if sim is None:
        raise RuntimeError('create_sim failed')
    viewer = None
    try:
        ground = gymapi.PlaneParams()
        ground.normal = gymapi.Vec3(0,0,1)
        ground.static_friction = .65
        ground.dynamic_friction = .55
        gym.add_ground(sim,ground)
        options = gymapi.AssetOptions()
        options.fix_base_link = False
        options.collapse_fixed_joints = False
        options.mesh_normal_mode = gymapi.COMPUTE_PER_FACE
        options.use_mesh_materials = False
        options.vhacd_enabled = False
        asset = gym.load_asset(sim,str(root),'nanhua.urdf',options)
        if asset is None or gym.get_asset_rigid_body_count(asset) != 7:
            raise RuntimeError('Check URDF and meshes folder')
        env = gym.create_env(sim,gymapi.Vec3(-5,-5,0),gymapi.Vec3(5,5,3),1)
        pose = gymapi.Transform()
        pose.p.z = radius + .008
        actor = gym.create_actor(env,asset,pose,'nanhua',0,1)
        idx = gym.get_actor_dof_dict(env,actor)
        print(idx)
        wheels = {idx[end+'_'+side+'_wheel_joint']: sign
                  for end in ('front','rear') for side,sign in [('left',-1),('right',1)]}
        pan, tilt = idx['pan_joint'], idx['tilt_joint']
        props = gym.get_actor_dof_properties(env,actor)
        for i in wheels:
            props['driveMode'][i] = gymapi.DOF_MODE_VEL
            props['stiffness'][i],props['damping'][i] = 0.,32.
        for i in (pan,tilt):
            props['driveMode'][i] = gymapi.DOF_MODE_POS
            props['stiffness'][i],props['damping'][i] = 75.,10.
        gym.set_actor_dof_properties(env,actor,props)
        shapes = gym.get_actor_rigid_shape_properties(env,actor)
        for shape in shapes:
            shape.friction = .6
            shape.restitution = 0.
        gym.set_actor_rigid_shape_properties(env,actor,shapes)
        gym.prepare_sim(sim)
        if not opt.headless:
            viewer = gym.create_viewer(sim,gymapi.CameraProperties())
            if viewer is None:
                raise RuntimeError('Viewer creation failed, try --headless')
            gym.viewer_camera_look_at(viewer,env,gymapi.Vec3(-1.7,-2.9,1.9),gymapi.Vec3(.7,0,.45))
        vel = np.zeros(len(idx),dtype=np.float32)
        pos = np.zeros_like(vel)
        base = gym.find_actor_rigid_body_handle(env,actor,'base_link')
        for step in range(600):
            if viewer is not None and gym.query_viewer_has_closed(viewer):
                break
            t = step * params.dt
            v,w = (0.,0.) if t<.5 or t>=8 else ((.4,0.) if t<4 else (.16,.85))
            for i,sign in wheels.items():
                vel[i] = (v+sign*w*track/2)/radius
            pos[pan],pos[tilt] = .9*math.sin(t),.26*math.sin(1.3*t)
            gym.set_actor_dof_velocity_targets(env,actor,vel)
            gym.set_actor_dof_position_targets(env,actor,pos)
            gym.simulate(sim)
            gym.fetch_results(sim,True)
            if step % 60 == 59:
                p = gym.get_rigid_transform(env,base).p
                print('t=%.1f xyz=%.3f %.3f %.3f'%(t,p.x,p.y,p.z))
                if not np.isfinite([p.x,p.y,p.z]).all() or p.z < .5*radius:
                    raise RuntimeError('Invalid base pose')
                if step == 239 and p.x < .1:
                    raise RuntimeError('Insufficient forward travel')
            if viewer is not None:
                gym.step_graphics(sim)
                gym.draw_viewer(viewer,sim,True)
                gym.sync_frame_time(sim)
    finally:
        if viewer is not None:
            gym.destroy_viewer(viewer)
        gym.destroy_sim(sim)

if __name__ == '__main__':
    main()

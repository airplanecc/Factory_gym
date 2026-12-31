"""Drive the Nanhua robot through the surveyed stop sequence with CPU PhysX."""
from isaac_scene import FactoryScene, HERE, gymapi, vec

import json
import math
import numpy as np


def drive(scene, segments):
    gym, sim, env = scene.gym, scene.sim, scene.env
    robot = scene.actors["nanhua"]
    joints = gym.get_actor_dof_dict(env, robot)
    wheels = {index: -.30 if "left" in name else .30
              for name, index in joints.items() if name.endswith("_wheel_joint")}
    base = gym.find_actor_rigid_body_handle(env, robot, "base_link")
    speeds = np.zeros(len(joints), dtype=np.float32)
    trace, arrivals = [], []

    def step():
        gym.set_actor_dof_velocity_targets(env, robot, speeds)
        gym.simulate(sim)
        gym.fetch_results(sim, True)

    def pose():
        transform = gym.get_rigid_transform(env, base)
        q, pos = transform.r, transform.p
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        return scene.origin + [pos.x,pos.y,pos.z], yaw

    def goto(target):
        for i in range(2500):
            xyz, yaw = pose()
            if i % 6 == 0:
                trace.append(xyz.tolist())
            dx, dy = target - xyz[:2]
            distance = math.hypot(dx,dy)
            if distance < .065:
                return
            error = math.atan2(dy,dx)-yaw
            error = math.atan2(math.sin(error),math.cos(error))
            angular = max(-2.2,min(2.2,12*error+math.copysign(.5,error)))
            linear = min(.48,1.6*distance) if abs(error)<.09 else 0
            for index, offset in wheels.items():
                speeds[index] = (linear + offset*angular)/.14
            step()
        raise RuntimeError(f"Stalled at {xyz} approaching {target}")

    def follow(start, end):
        count = math.ceil(math.dist(start,end)/1.4)
        for target in np.linspace(start,end,count+1)[1:]:
            goto(target)

    def stop(number):
        speeds.fill(0)
        for _ in range(30):
            step()
        xyz, _ = pose()
        error = math.dist(scene.stations[number]["base_world"][:2],xyz[:2])
        print(number, xyz, error, flush=True)
        if error > .35:
            raise RuntimeError(f"Missed station {number}")
        arrivals.append(dict(station=number,xyz=xyz.tolist(),error_m=error))
        trace.append(xyz.tolist())

    # Approach the first station by the open aisle past the shed.
    aisle = scene.stations[3]["base_world"][:2]
    goto(aisle)
    follow(aisle,segments[0]["waypoints"][0])
    trace.clear()
    stop(2)
    for segment in segments:
        waypoints = segment["waypoints"]
        for start,end in zip(waypoints,waypoints[1:]):
            follow(start,end)
        stop(segment["end"])
    return dict(arrivals=arrivals,trace=trace)


def main():
    gym = gymapi.acquire_gym()
    params = gymapi.SimParams()
    params.up_axis = gymapi.UP_AXIS_Z
    params.gravity = vec((0,0,-9.81))
    params.physx.num_threads = 4
    params.physx.use_gpu = False
    params.substeps = 4
    params.physx.contact_offset = .003
    sim = gym.create_sim(0,-1,gymapi.SIM_PHYSX,params)
    try:
        scene = FactoryScene(gym,sim,graphics=False)
        print(f"Station 2 inlet: {scene.inlet_state}")
        gym.prepare_sim(sim)
        route = json.loads((scene.bundle/"route.json").read_text())
        report = drive(scene,route["segments"])
        report["inlet_state"] = scene.inlet_state
        (HERE/"captures").mkdir(exist_ok=True)
        (HERE/"captures/patrol.json").write_text(json.dumps(report)+"\n")
    finally:
        gym.destroy_sim(sim)


if __name__ == "__main__":
    main()

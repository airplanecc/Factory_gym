"""Open the factory in Isaac Gym or photograph each inspection device."""
import argparse
import json
from pathlib import Path

from isaac_scene import FactoryScene, HERE, gymapi, vec



def run(args):
    gym = gymapi.acquire_gym()
    params = gymapi.SimParams()
    params.up_axis = gymapi.UP_AXIS_Z
    params.gravity = vec((0, 0, -9.81))
    params.physx.use_gpu = False
    params.physx.num_threads = 4
    params.use_gpu_pipeline = False
    sim = gym.create_sim(args.compute_device, -1 if args.mode == "validate" else args.graphics_device,
                         gymapi.SIM_PHYSX, params)
    if sim is None:
        raise RuntimeError("Could not initialize Isaac Gym")
    viewer = None
    try:
        scene = FactoryScene(gym, sim, args.bundle, scan=not args.no_scan,
                             graphics=args.mode != "validate", inlet_state=args.inlet_state)
        print(f"Station 2 inlet: {scene.inlet_state}")
        if args.mode in ("capture", "overview"):
            camera = scene.camera(args.width, args.height, hfov=args.hfov or
                                  (82 if args.mode == "capture" else 65))
        gym.prepare_sim(sim)
        for device, readings in args.readings:
            scene.set_gauge_readings(device, readings)
        gym.simulate(sim)
        gym.fetch_results(sim, True)

        if args.mode == "validate":
            print(f"PhysX step OK | {len(scene.stations)} stations | "
                  f"{len(scene.tasks)} devices | {gym.get_sim_rigid_body_count(sim)} rigid bodies | "
                  f"{sum(map(len, scene.gauge_dofs.values()))} gauge joints")
        elif args.mode in ("capture", "overview"):
            from PIL import Image
            import numpy as np

            args.output.mkdir(parents=True, exist_ok=True)
            if args.mode == "overview":
                eye, target = ((29, 8, 34), (-22, 56, 5)) if args.tank_view else (
                    (-105, -52, 85), (-35, 39, 3))
                views = {
                    "shed": ((-28.9, 7.2, 2.26), (-28.4, 20.4, 2.02)),
                    "room_exterior": ((-61.9, 1.45, 2.12), (-59.68, 9.1, 1.48)),
                    "ramp": ((-59.72, 4.83, 1.52), (-59.68, 10.1, .48)),
                    "building": ((-14.6, 10.8, 2.25), (-18.12, 21.27, 1.54)),
                }
                if args.detail:
                    if args.detail == "robot":
                        x, y, z = scene.data["robot"]["xyz"]
                        eye, target = (x+2.6, y-3.1, z+1.8), (x, y+.55, z+.43)
                    else:
                        eye, target = views[args.detail]
                gym.set_camera_location(camera, scene.env, scene.local(eye), scene.local(target))
                gym.step_graphics(sim)
                gym.render_all_camera_sensors(sim)
                rgba = np.asarray(gym.get_camera_image(sim, scene.env, camera, gymapi.IMAGE_COLOR))
                Image.fromarray(rgba.reshape(args.height, args.width, 4)[:, :, :3]).save(
                    args.output / (args.detail+".png" if args.detail else "tank_frames.png" if args.tank_view else "factory_3d.png")
                )
                return
            devices = args.device or list(scene.tasks)
            unknown = sorted(set(devices) - scene.tasks.keys())
            if unknown:
                raise ValueError(f"Unknown devices: {unknown}")
            rows = []
            for device in dict.fromkeys(devices):
                task = scene.tasks[device]
                scene.aim(camera, device)
                rgba, visibility = scene.capture(camera, device, args.width, args.height)
                name = f"station_{task['station']:02d}_device_{device:02d}.png"
                Image.fromarray(rgba[:, :, :3]).save(args.output / name)
                rows.append(dict(inlet_state=scene.inlet_state, station=task["station"], device=device, image=name,
                                 display_value=task.get("display_value"),
                                 expected_gauges=task["gauges"],
                                 gauge_readings=scene.gauge_readings(device),
                                 camera_world=task["camera_world"], look_at_world=task["look_at_world"],
                                 **visibility))
                print(f"{name}: {visibility}")
            (args.output / "report.json").write_text(json.dumps(rows, indent=2) + "\n")
        else:
            viewer = gym.create_viewer(sim, gymapi.CameraProperties())
            if viewer is None:
                raise RuntimeError("Viewer creation failed. Use a desktop session or capture mode.")
            gym.viewer_camera_look_at(viewer, scene.env, scene.local((-109, -53, 56)),
                                      scene.local((-37, 37, 1)))
            while not gym.query_viewer_has_closed(viewer):
                gym.simulate(sim)
                gym.fetch_results(sim, True)
                gym.step_graphics(sim)
                gym.draw_viewer(viewer, sim, False)
                gym.sync_frame_time(sim)
    finally:
        if viewer is not None:
            gym.destroy_viewer(viewer)
        gym.destroy_sim(sim)


def parse_readings(text):
    try:
        device, values = text.split("=", 1)
        return int(device), [float(value) for value in values.split(",")]
    except ValueError as error:
        raise argparse.ArgumentTypeError("Expected device=value[,value...]") from error


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("validate", "viewer", "capture", "overview"))
    parser.add_argument("--inlet-state", choices=("random", "normal", "leak"), default="random")
    parser.add_argument("--bundle", type=Path, default=HERE / "generated")
    parser.add_argument("--output", type=Path, default=HERE / "captures")
    parser.add_argument("--device", type=int, action="append", help="Repeat to select devices.")
    parser.add_argument("--readings", type=parse_readings, action="append", default=[],
                        help="Set synthetic gauge readings. Example: --readings 6=10,35,65,90")
    parser.add_argument("--compute-device", type=int, default=0)
    parser.add_argument("--graphics-device", type=int, default=0)
    parser.add_argument("--width", type=int, default=800)
    parser.add_argument("--height", type=int, default=600)
    parser.add_argument("--hfov", type=float, help="Override the horizontal camera field of view.")
    parser.add_argument("--detail", choices=("shed","ramp","building","room_exterior","robot"))
    parser.add_argument("--tank-view", action="store_true", help="Use a closer tank-area overview.")
    parser.add_argument("--no-scan", action="store_true", help="Hide scan geometry for calibration.")
    run(parser.parse_args())

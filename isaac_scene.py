"""Load the factory and expose camera poses and inspection capture to a robot controller."""
# Import Isaac Gym before libraries that may load PyTorch.
from isaacgym import gymapi

import json
import math
import random
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
def vec(values):
    return gymapi.Vec3(*map(float, values))


class FactoryScene:
    """One full-size factory environment. Manifest positions use PCD world coordinates."""

    def __init__(self, gym, sim, bundle=HERE / "generated", scan=True, graphics=True, inlet_state="random"):
        self.gym, self.sim, self.bundle = gym, sim, Path(bundle)
        self.data = json.loads((self.bundle / "scene.json").read_text(encoding="utf-8"))
        self.config = self.data["config"]
        self.stations = {station["id"]: station for station in self.data["stations"]}
        self.tasks = {task["device"]: task for task in self.data["tasks"]}
        left, right, bottom, top = self.config["crop_xy"]
        heights = [station["base_world"][2] for station in self.data["stations"]]
        self.env = gym.create_env(sim, vec((left, bottom, min(heights)-2)),
                                  vec((right, top, 24)), 1)
        origin = gym.get_env_origin(self.env)
        self.origin = np.array([origin.x, origin.y, origin.z])
        self.actors = {}
        self.gauges = {}

        if scan and self.data.get("scan", {}).get("enabled", True):
            with np.load(self.bundle / "scan_mesh.npz") as mesh:
                vertices, triangles = mesh["vertices"], mesh["triangles"]
                if "surface_vertices" in mesh.files:
                    vertices = mesh["surface_vertices"]
            params = gymapi.TriangleMeshParams()
            params.nb_vertices, params.nb_triangles = len(vertices), len(triangles)
            params.static_friction, params.dynamic_friction = .9, .7
            gym.add_triangle_mesh(sim, vertices.ravel(), triangles.ravel(), params)

        self.gauge_dofs = {}
        self.gauge_scales = {}
        self.textures = {}
        self.dial_texture = None
        if graphics:
            gym.set_light_parameters(sim, 0, vec((.64,.61,.56)), vec((.64,.64,.65)), vec((.3,-.5,.84)))
            texture = self.bundle / "assets/dial.png"
            self.dial_texture = gym.create_texture_from_file(sim, str(texture))
            if self.dial_texture < 0:
                raise RuntimeError(f"Could not load dial texture {texture}")
        for asset in self.data["site_assets"]:
            color = (0.46, 0.48, 0.50) if asset["name"] == "slab" else None
            self.load_actor(asset["name"], asset["urdf"], asset["xyz"],
                            yaw=asset.get("yaw_deg", 0), color=color)
        for device, task in self.tasks.items():
            self.load_device(device, task)
        if inlet_state == "random":
            inlet_state = random.choice(("normal", "leak"))
        elif inlet_state not in ("normal", "leak"):
            raise ValueError("Expected random, normal or leak")
        self.inlet_state = inlet_state
        if inlet_state == "leak":
            inlet = self.tasks[3]
            self.load_actor("inlet_leak", "assets/inlet_leak.urdf", inlet["asset_anchor_world"],
                            yaw=inlet["yaw_deg"], segmentation=3003)
        robot = self.data.get("robot")
        if robot:
            actor = self.load_actor(robot["name"], robot["urdf"], robot["xyz"],
                                    yaw=robot["yaw_deg"], floating=True)
            props = gym.get_actor_dof_properties(self.env, actor)
            for name, index in gym.get_actor_dof_dict(self.env, actor).items():
                if name.endswith("_wheel_joint"):
                    props["driveMode"][index] = gymapi.DOF_MODE_VEL
                    props["stiffness"][index], props["damping"][index] = 0., 32.
                else:
                    props["driveMode"][index] = gymapi.DOF_MODE_POS
                    props["stiffness"][index], props["damping"][index] = 75., 10.
            gym.set_actor_dof_properties(self.env, actor, props)
            shapes = gym.get_actor_rigid_shape_properties(self.env, actor)
            for shape in shapes:
                shape.friction = .6
                shape.restitution = 0.
            gym.set_actor_rigid_shape_properties(self.env, actor, shapes)

    def local(self, world_xyz):
        return vec(np.asarray(world_xyz) - self.origin)

    def load_actor(self, name, urdf, xyz, yaw=0, segmentation=0, color=None, floating=False):
        path = (self.bundle / urdf).resolve()
        options = gymapi.AssetOptions()
        options.fix_base_link = not floating
        options.disable_gravity = not floating
        if floating:
            options.mesh_normal_mode = gymapi.COMPUTE_PER_FACE
            options.use_mesh_materials = False
        options.collapse_fixed_joints = False
        asset = self.gym.load_asset(self.sim, str(path.parent), path.name, options)
        if asset is None:
            raise RuntimeError(f"Could not load {path}")
        transform = gymapi.Transform()
        transform.p = self.local(xyz)
        transform.r = gymapi.Quat.from_axis_angle(vec((0, 0, 1)), math.radians(yaw))
        actor = self.gym.create_actor(self.env, asset, transform, name, 0, int(floating), segmentation)
        if actor < 0:
            raise RuntimeError(f"Could not create actor {name}")
        if color is not None:
            for body in range(self.gym.get_actor_rigid_body_count(self.env, actor)):
                self.gym.set_rigid_body_color(self.env, actor, body, gymapi.MESH_VISUAL,
                                              vec(color))
        self.actors[name] = actor
        return actor

    def load_device(self, device, task):
        name = f"device_{device}"
        actor = self.load_actor(name, task["urdf"], task["asset_anchor_world"], task["yaw_deg"],
                                device)
        bodies = self.gym.get_actor_rigid_body_dict(self.env, actor)
        dofs = self.gym.get_actor_dof_dict(self.env, actor)
        self.gauges[device] = []
        self.gauge_dofs[device] = []
        if self.dial_texture is not None:
            for link, filename in task.get("surface_textures", {}).items():
                if filename not in self.textures:
                    texture = self.gym.create_texture_from_file(self.sim, str(self.bundle / "assets" / filename))
                    if texture < 0:
                        raise RuntimeError(filename)
                    self.textures[filename] = texture
                self.gym.set_rigid_body_texture(self.env, actor, bodies[link], gymapi.MESH_VISUAL,
                                                self.textures[filename])
        if task["gauge_scale"] is None:
            return

        self.gauge_scales[device] = task["gauge_scale"]
        for index in range(task["gauges"]):
            prefix = f"gauge_{index}"
            number = 1000 + device*10 + index
            for part in ("case", "dial", "needle"):
                body = bodies[f"{prefix}_{part}"]
                self.gym.set_rigid_body_segmentation_id(self.env, actor, body, number)
                if part == "dial" and self.dial_texture is not None and prefix+"_dial" not in task.get("surface_textures", {}):
                    self.gym.set_rigid_body_texture(self.env, actor, body, gymapi.MESH_VISUAL,
                                                    self.dial_texture)
            self.gauges[device].append(number)
            self.gauge_dofs[device].append(dofs[f"{prefix}_angle"])

        if self.gauge_dofs[device]:
            props = self.gym.get_actor_dof_properties(self.env, actor)
            for index in self.gauge_dofs[device]:
                props["driveMode"][index] = gymapi.DOF_MODE_POS
                props["stiffness"][index] = 0.2
                props["damping"][index] = 0.005
            self.gym.set_actor_dof_properties(self.env, actor, props)
            initial = self.config.get("initial_gauge_percent", {}).get(str(device))
            if initial is not None:
                self.set_gauge_readings(device, initial)

    def set_gauge_readings(self, device, readings):
        """Set synthetic readings in gauge order during initialization or between steps."""
        dofs = self.gauge_dofs[device]
        if not dofs:
            raise ValueError(f"Device {device} has no controllable gauges")
        scale = self.gauge_scales[device]
        values = np.asarray(readings, dtype=float)
        if (values.shape != (len(dofs),) or not np.isfinite(values).all()
                or np.any(values < scale["min"]) or np.any(values > scale["max"])):
            raise ValueError(f"Device {device} expects {len(dofs)} readings in [0, 100]")
        normalized = (values-scale["min"])/(scale["max"]-scale["min"])
        angles = np.deg2rad(scale["sweep_deg"]*(2*normalized-1))
        actor = self.actors[f"device_{device}"]
        states = self.gym.get_actor_dof_states(self.env, actor, gymapi.STATE_ALL)
        targets = states["pos"].copy()
        states["pos"][dofs] = targets[dofs] = angles
        states["vel"][dofs] = 0
        self.gym.set_actor_dof_states(self.env, actor, states, gymapi.STATE_ALL)
        self.gym.set_actor_dof_position_targets(self.env, actor, targets)

    def gauge_readings(self, device):
        indices = self.gauge_dofs[device]
        if not indices:
            return []
        scale = self.gauge_scales[device]
        actor = self.actors[f"device_{device}"]
        angles = self.gym.get_actor_dof_states(self.env, actor, gymapi.STATE_POS)["pos"][indices]
        fractions = (1+np.rad2deg(angles)/scale["sweep_deg"])/2
        return np.clip(scale["min"] + fractions*(scale["max"]-scale["min"]),
                       scale["min"], scale["max"]).tolist()

    def camera(self, width=800, height=600, hfov=65):
        properties = gymapi.CameraProperties()
        properties.width, properties.height = width, height
        properties.horizontal_fov = hfov
        properties.near_plane, properties.far_plane = .05, 180.
        handle = self.gym.create_camera_sensor(self.env, properties)
        if handle < 0:
            raise RuntimeError("Camera sensor creation failed. Select a graphics device.")
        return handle

    def aim(self, camera, device):
        task = self.tasks[device]
        self.gym.set_camera_location(camera, self.env, self.local(task["camera_world"]),
                                     self.local(task["look_at_world"]))

    def arrived(self, device, base_world_xyz, tolerance=0.35):
        goal = self.stations[self.tasks[device]["station"]]["base_world"]
        return bool(np.linalg.norm(np.asarray(base_world_xyz)[:2] - np.asarray(goal)[:2]) <= tolerance)

    def capture(self, camera, device, width, height):
        """Save/categorize pixels at the camera's current pose, including robot-mounted cameras."""
        self.gym.step_graphics(self.sim)
        self.gym.render_all_camera_sensors(self.sim)
        rgba = np.asarray(self.gym.get_camera_image(
            self.sim, self.env, camera, gymapi.IMAGE_COLOR)).reshape(height, width, 4).copy()
        mask = np.asarray(self.gym.get_camera_image(
            self.sim, self.env, camera, gymapi.IMAGE_SEGMENTATION)).reshape(height, width)
        dial_masks = [mask == gauge for gauge in self.gauges[device]]
        target = mask == device
        gauge_pixels, gauge_boxes = [], []
        for dial in dial_masks:
            y, x = np.nonzero(dial)
            gauge_pixels.append(len(x))
            gauge_boxes.append([int(x.min()), int(y.min()), int(x.max()+1), int(y.max()+1)]
                               if len(x) else None)
            target |= dial
        y, x = np.nonzero(target)
        bounds = [int(x.min()), int(y.min()), int(x.max()+1), int(y.max()+1)] if len(x) else None
        return rgba, {"device_pixels": len(x), "device_bbox_px": bounds,
                      "device_touches_border": bool(bounds and
                          (bounds[0] == 0 or bounds[1] == 0 or bounds[2] == width or bounds[3] == height)),
                      "gauge_pixels": gauge_pixels, "gauge_bboxes_px": gauge_boxes}

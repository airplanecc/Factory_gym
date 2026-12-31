"""Build a local, inspectable scene bundle from the factory survey."""
import argparse
import csv
import json
from pathlib import Path
import re
from shutil import copy2, copytree
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np
from scipy import ndimage
from scipy.optimize import least_squares
from scipy.sparse import csr_matrix
from scipy.spatial import cKDTree

from urdf_assets import build_assets
from field_assets import buildings, RISE, leak_asset
from pcd_io import read_pcd
from background import bridge_scan_gaps, build_background, build_pipe_spans, build_tank_frames, build_tank_pipelines

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parent
WORD = "{http://schemas.openxmlformats.org/wordprocessingml/2006/main}"
BLIP = "{http://schemas.openxmlformats.org/drawingml/2006/main}blip"
EMBED = "{http://schemas.openxmlformats.org/officeDocument/2006/relationships}embed"



def read_inspections(docx, config, output):
    photos = {}
    for path in (docx.parent / "点位图片").glob("*.jpg"):
        match = re.fullmatch(r"(\d+)号巡检点(\d+)号设备(?:(\d+)个仪表|故障诊断)", path.stem)
        if match:
            point, device, gauges = match.groups()
            photos[int(device)] = (int(point), int(gauges or 0), path.name)

    stations, tasks, point, task_type = [], [], None, None
    reference_order = iter(config["reference_order"])
    refs = output / "references"
    refs.mkdir(exist_ok=True)
    with ZipFile(docx) as source:
        relationships = {
            item.attrib["Id"]: item.attrib["Target"]
            for item in ET.fromstring(source.read("word/_rels/document.xml.rels"))
        }
        body = ET.fromstring(source.read("word/document.xml")).find(WORD + "body")
        for paragraph in body.iter(WORD + "p"):
            text = "".join(node.text or "" for node in paragraph.iter(WORD + "t")).strip()
            if re.fullmatch(r"\d+号巡检点", text):
                point = {"id": int(text.split("号")[0])}
                stations.append(point)
                task_type = None
            elif text.startswith("坐标"):
                x, y = re.split(r"[，,]", re.split(r"[：:]", text, maxsplit=1)[1])
                correction = config["coordinate_corrections"].get(str(point["id"]))
                point["xy"] = correction if correction is not None else [float(x), float(y)]
                point["source_coordinate"] = text
            elif text.startswith("巡检任务"):
                task_type = re.split(r"[：:]", text, maxsplit=1)[1].strip()
            for image in paragraph.iter(BLIP):
                device = next(reference_order)
                photo_station, gauges, photo = photos[device]
                expected = "仪表读数识别" if gauges else "故障诊断"
                if photo_station != point["id"] or task_type != expected:
                    raise ValueError(f"Document and image filename disagree for device {device}")
                target = relationships[image.attrib[EMBED]]
                reference = f"references/device_{device:02d}{Path(target).suffix}"
                (output / reference).write_bytes(source.read("word/" + target))
                tasks.append(dict(station=point["id"], device=device, source_task=task_type,
                                  action="photograph", gauges=gauges,
                                  reference=reference, source_photo_name=photo))
    if next(reference_order, None) is not None or set(photos) != {x["device"] for x in tasks}:
        raise ValueError("Document photos and point-photo directory differ")
    if any("xy" not in s for s in stations) or len({s["id"] for s in stations}) != len(stations):
        raise ValueError("Missing or duplicate station coordinate")
    return stations, tasks


# Each exposed voxel face is wound outward. Reuse vertices at shared corners.
FACES = [
    ((1, 0, 0), [(1, 0, 0), (1, 1, 0), (1, 1, 1), (1, 0, 1)]),
    ((-1, 0, 0), [(0, 0, 0), (0, 0, 1), (0, 1, 1), (0, 1, 0)]),
    ((0, 1, 0), [(0, 1, 0), (0, 1, 1), (1, 1, 1), (1, 1, 0)]),
    ((0, -1, 0), [(0, 0, 0), (1, 0, 0), (1, 0, 1), (0, 0, 1)]),
    ((0, 0, 1), [(0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)]),
    ((0, 0, -1), [(0, 0, 0), (0, 1, 0), (1, 1, 0), (1, 0, 0)]),
]


def fit_tanks(points, seeds):
    fitted, evidence = [], []
    for x, y, r, z in seeds:
        seed = np.array([x, y, z, r])
        delta = np.array([1.4, 1.4, 3.5, 1.2])
        rows = points[(np.linalg.norm(points[:, :2] - seed[:2], axis=1) < r+1)
                      & (points[:, 2] > 3.4) & (points[:, 2] < 16)]
        if len(rows) < 100:
            raise ValueError(f"Insufficient scan support for tank near {(x, y)}")

        def residual(q):
            return np.linalg.norm(rows - q[:3], axis=1) - q[3]

        fit = least_squares(residual, seed, loss="cauchy", f_scale=.22,
                            bounds=(seed-delta, seed+delta))
        if not fit.success:
            raise RuntimeError(f"Tank fit failed near {(x, y)}: {fit.message}")
        solution = fit.x.round(4)
        fitted.append(solution[[0, 1, 3, 2]].tolist())
        result = {"seed_xyzr": seed.tolist(), "fit_xyzr": solution.tolist(),
                  "candidate_points": len(rows)}
        for label, model in (("seed", seed), ("fit", solution)):
            error = abs(residual(model))
            result[label+"_inliers_025m"] = int(np.count_nonzero(error < .25))
            result[label+"_median_abs_residual_m"] = round(float(np.median(error)), 4)
        evidence.append(result)
    return fitted, evidence


def scan_grid(points, config):
    left, right, bottom, top = config["crop_xy"]
    voxel = config["voxel_size"]
    origin = np.array([left, bottom, config["ground_z"]])
    upper = np.array([right, top, 22.0])
    roi = points[np.all((points >= origin) & (points < upper), axis=1)]
    # Exclude the near-ground band and the locations represented by reconstructed tanks.
    mask = roi[:, 2] > origin[2] + 0.42
    for x, y, radius, z in config["tanks"]:
        distance2 = (roi[:, 0] - x)**2 + (roi[:, 1] - y)**2 + (roi[:, 2] - z)**2
        mask &= distance2 > (radius + 0.55)**2
    index = np.floor((roi[mask] - origin) / voxel).astype(int)
    cells, counts = np.unique(index, axis=0, return_counts=True)
    dimensions = np.ceil((upper - origin) / voxel).astype(int)
    grid = np.zeros(tuple(dimensions + 2), dtype=bool)
    grid[tuple((cells[counts >= 2] + 1).T)] = True
    labels, _ = ndimage.label(grid, structure=np.ones((3, 3, 3), dtype=bool))
    sizes = np.bincount(labels.ravel())
    sizes[0] = 0
    grid = sizes[labels] >= 5
    return origin, grid, len(roi)


def scan_mesh(origin, grid, voxel):
    faces = []
    padded = np.pad(grid, 1, mode="constant")
    for direction, corners in FACES:
        neighbour = np.roll(padded, tuple(-x for x in direction), axis=(0, 1, 2))
        exposed = np.argwhere(padded & ~neighbour) - 1
        faces.append(exposed[:, None, :] + np.asarray(corners))
    quads = np.concatenate(faces)
    vertices, index = np.unique(quads.reshape(-1, 3), axis=0, return_inverse=True)
    index = index.reshape(-1, 4)
    triangles = np.concatenate((index[:, [0, 1, 2]], index[:, [0, 2, 3]]))
    return (origin + vertices*voxel).astype(np.float32), triangles.astype(np.uint32)


def smooth_scan_surface(vertices, triangles, voxel):
    """Round voxel corners with bounded displacement on the existing topology."""
    edges = np.concatenate((triangles[:, [0, 1]], triangles[:, [1, 2]], triangles[:, [2, 0]]))
    edges = np.unique(np.concatenate((edges, edges[:, ::-1])), axis=0)
    adjacency = csr_matrix((np.ones(len(edges), dtype=np.float32), edges.T),
                           shape=(len(vertices), len(vertices)))
    counts = np.maximum(np.asarray(adjacency.sum(axis=1)), 1)
    surface = vertices.copy()
    for weight in (.53, -.50, .53, -.50, .42):
        surface += weight * (adjacency @ surface / counts - surface)
    delta = surface - vertices
    length = np.linalg.norm(delta, axis=1, keepdims=True)
    return vertices + delta * np.minimum(1., (.43 * voxel) / np.maximum(length, 1e-6))


def preview(output, config, grid, origin, stations, tasks, background):
    from PIL import Image, ImageDraw
    voxel = config["voxel_size"]
    left, right, bottom, top = config["crop_xy"]
    scale, margin = 9, 35
    image = Image.new("RGB", (int((right-left)*scale)+2*margin, int((top-bottom)*scale)+2*margin),
                      "#e6e2d9")
    draw = ImageDraw.Draw(image)

    def pixel(x, y):
        return (margin + (x-left)*scale, margin + (top-y)*scale)

    height = grid.shape[2] - 1 - np.argmax(grid[:, :, ::-1], axis=2)
    for i, j in np.argwhere(grid.any(axis=2)):
        x, y = origin[:2] + (np.array([i, j])-1)*voxel
        tone = int(np.clip(153-height[i, j]*3, 46, 153))
        draw.rectangle((pixel(x, y+voxel), pixel(x+voxel, y)), fill=(tone, tone+12, tone+16))
    for x, y, r, _ in config["tanks"]:
        draw.ellipse((pixel(x-r, y+r), pixel(x+r, y-r)), fill="#56818b", outline="#314c53")
    for structure in background:
        draw.line((pixel(*structure["start_xy"]), pixel(*structure["end_xy"])),
                  fill="#446c79", width=4)
    for job in tasks:
        a, b = pixel(*job["camera_world"][:2]), pixel(*job["look_at_world"][:2])
        draw.line((a, b), fill="#c65527", width=2)
        draw.ellipse((b[0]-2, b[1]-2, b[0]+2, b[1]+2), fill="#c65527")
    for station in stations:
        x, y = pixel(*station["base_world"][:2])
        draw.ellipse((x-3, y-3, x+3, y+3), fill="#104b83")
        draw.text((x+5, y+4), str(station["id"]), fill="#133a68", stroke_width=1,
                  stroke_fill="#eeebdf")
    draw.text((margin, 10), "PCD XY [m]   |   numbered marks: robot stops   |   orange: camera sight lines",
              fill="#253743")
    image.save(output / "overview.png")


def build(config_path, output):
    config = json.loads(config_path.read_text(encoding="utf-8"))
    output.mkdir(parents=True, exist_ok=True)
    stations, tasks = read_inspections(SOURCE / "巡检点位说明/巡检点位说明.docx", config, output)
    points = read_pcd(SOURCE / "罐区地图/scans.pcd")
    config["tanks"], tank_review = fit_tanks(points, config["tanks"])
    (output / "assets").mkdir(exist_ok=True)
    retained, background_assets, background_review = build_background(points, output, config["ground_z"])
    frame_mask, frames, frame_review = build_tank_frames(points, config["tanks"], output,
                                                         config["ground_z"])
    pipe_mask, pipes, pipe_review = build_pipe_spans(points, output, config["ground_z"])
    network_mask, network, network_review = build_tank_pipelines(
        points, config["tanks"], output, config["ground_z"])
    background_assets += frames + pipes + network
    background_review += frame_review + pipe_review + network_review
    origin, grid, _ = scan_grid(points[retained & frame_mask & pipe_mask & network_mask], config)
    bridged = bridge_scan_gaps(grid, config["voxel_size"])
    vertices, triangles = scan_mesh(origin, bridged, config["voxel_size"])
    left, right, bottom, top = config["crop_xy"]
    roi_count = int(np.count_nonzero((points[:, 0] >= left) & (points[:, 0] < right)
                                   & (points[:, 1] >= bottom) & (points[:, 1] < top)
                                   & (points[:, 2] >= config["ground_z"]) & (points[:, 2] < 22)))
    surface = smooth_scan_surface(vertices, triangles, config["voxel_size"])
    np.savez_compressed(output / "scan_mesh.npz", vertices=vertices, triangles=triangles,
                        surface_vertices=surface)
    scan_xy = cKDTree(points[:, :2])
    station_by_id = {station["id"]: station for station in stations}
    # XY distance to the nearest reconstructed scan voxel in the robot body band.
    voxel = config["voxel_size"]
    low_scan = grid[:, :, 1:1+int(np.ceil(1.1 / voxel))].any(axis=2)
    voxel_centers = origin[:2] + (np.argwhere(low_scan) - 0.5) * voxel
    ground_points = points[(points[:, 2] >= -1.0) & (points[:, 2] < -.35)]
    for station in stations:
        delta = ground_points[:, :2] - station["xy"]
        distances = np.linalg.norm(delta, axis=1)
        z_samples = ground_points[distances < 3, 2]
        station["survey_review"] = dict(
            ground_band_points_1m=int(np.count_nonzero(distances < 1)),
            ground_band_points_3m=len(z_samples),
            median_ground_band_z_m=round(float(np.median(z_samples)), 3) if len(z_samples) else None,
            xy_status="identity_xy_by_user",
        )
        offset = config["stop_offsets_xy"].get(str(station["id"]), [0.0, 0.0])
        stop = (np.asarray(station["xy"]) + offset).tolist()
        floor_z = config["ground_z"] + (RISE if station["id"] == 10 else 0)
        distance, nearest = scan_xy.query([station["xy"], stop])
        station["survey_review"].update(
            nearest_source_scan_xyz=points[nearest[0]].tolist(),
            nearest_source_scan_xy_m=round(float(distance[0]), 3),
            nearest_stop_scan_xyz=points[nearest[1]].tolist(),
            nearest_stop_scan_xy_m=round(float(distance[1]), 3),
        )
        station["stop_offset_xy"] = offset
        station["base_world"] = [*stop, floor_z]
        station["camera_world"] = [*stop, floor_z + config["camera_height"]]
        station["survey_review"]["ground_z_world_m"] = round(floor_z, 3)
        for field, xy in (("source_low_scan_clearance_m", station["xy"]),
                          ("stop_low_scan_clearance_m", stop)):
            offsets = np.maximum(np.abs(voxel_centers - xy) - voxel / 2, 0)
            station[field] = (
                round(float(np.linalg.norm(offsets, axis=1).min()), 3)
                if len(offsets) else None
            )
    for task in tasks:
        key = str(task["device"])
        kind, yaw, distance = config["devices"][key]
        station = station_by_id[task["station"]]
        direction = np.array([np.cos(np.deg2rad(yaw)), np.sin(np.deg2rad(yaw))])
        face_xy = (np.asarray(station["xy"]) + distance * direction).tolist()
        override = config["asset_overrides"].get(key)
        aim_height = 1.24 if task["gauges"] else {
            "utility_wall": 1.43,
            "tank_section": 1.85,
        }.get(kind, 1.08)
        if kind == "tank_section" and task["device"] == 26:
            aim_height = 1.64
        aim_height = {3: 1.73, 4: 1.49, 6: 1.09, 8: 1.31, 14: 1.27, 15: 1.36, 16: 1.36}.get(task["device"], aim_height)
        if override:
            override = dict(override)
            asset = (config_path.parent / override["urdf"]).resolve()
            if not asset.is_file():
                raise FileNotFoundError(asset)
            override["urdf"] = str(asset)
            aim_height = override["look_at_local"][2]
        task.update(
            kind=kind, yaw_deg=yaw, asset_override=override,
            asset_anchor_world=[*face_xy, station["base_world"][2]],
            camera_world=station["camera_world"],
            look_at_world=[*face_xy, station["base_world"][2] + aim_height],
            pose_source="photo_guided_estimate",
        )
        if override:
            front, side, _ = override["look_at_local"]
            task["look_at_world"][:2] = (
                face_xy + front * direction + side * np.array([-direction[1], direction[0]])
            ).tolist()
        dx, dy, dz = np.asarray(task["look_at_world"]) - task["camera_world"]
        task["camera_yaw_deg"] = float(np.degrees(np.arctan2(dy, dx)))
        task["camera_pitch_deg"] = float(np.degrees(np.arctan2(dz, np.hypot(dx, dy))))
        delta = points - task["look_at_world"]
        close = np.linalg.norm(delta, axis=1)
        task["survey_review"] = dict(
            nearby_points_050m=int(np.count_nonzero(close < .50)),
            nearby_points_100m=int(np.count_nonzero(close < 1)),
            nearest_scan_point_m=round(float(close.min()), 3),
            xyz_status="photo_guided_estimate",
        )
    site_assets = build_assets(output, config, tasks) + background_assets
    leak_asset(output / "assets")
    site_assets += buildings(station_by_id, output / "assets", config["ground_z"])
    for task in tasks:
        if task["asset_override"]:
            task["urdf"] = task["asset_override"]["urdf"]
            task["gauge_scale"] = None
    robot_source = HERE / "南化机器人urdf" / "nanhua_v2"
    robot_dir = output / "assets" / "nanhua"
    copytree(robot_source / "meshes", robot_dir / "meshes", dirs_exist_ok=True)
    copy2(robot_source / "nanhua.urdf", robot_dir / "nanhua.urdf")
    # The second entry in the inspection document is station 3.
    station = stations[1]
    robot_xyz = np.asarray(station["base_world"]) + [-1.1, -1.1, .148]
    station_task = next(task for task in tasks if task["station"] == station["id"])
    dx, dy = np.asarray(station_task["look_at_world"][:2]) - robot_xyz[:2]
    robot = dict(name="nanhua", urdf="assets/nanhua/nanhua.urdf", xyz=robot_xyz.tolist(),
                 yaw_deg=float(np.degrees(np.arctan2(dy, dx))), station=station["id"])
    review = dict(
        xy_transform=[[1, 0, 0], [0, 1, 0], [0, 0, 1]],
        map_alignment="identity XY by user instruction",
        ground_band_z_m=[-1.0, -.35], tanks=tank_review, background=background_review,
        stations=[dict(id=s["id"], source_xy=s["xy"], stop_xyz=s["base_world"],
                       source_low_scan_clearance_m=s["source_low_scan_clearance_m"],
                       stop_low_scan_clearance_m=s["stop_low_scan_clearance_m"],
                       **s["survey_review"]) for s in stations],
        devices=[dict(id=t["device"], kind=t["kind"], anchor_xyz=t["asset_anchor_world"],
                      target_xyz=t["look_at_world"], **t["survey_review"]) for t in tasks],
    )
    (output / "survey_review.json").write_text(
        json.dumps(review, ensure_ascii=False, indent=2)+"\n", encoding="utf-8"
    )
    manifest = dict(
        schema_version=2, units="m", axes="PCD XYZ, Z up",
        source_alignment="identity XY by user instruction; ground and device poses estimated",
        xy_transform=[[1, 0, 0], [0, 1, 0], [0, 0, 1]],
        config=config, stations=stations, tasks=tasks, site_assets=site_assets, robot=robot,
        scan=dict(enabled=False, points=len(points), points_in_crop=roi_count, occupied_voxels=int(grid.sum()),
                  mesh_vertices=len(vertices), mesh_triangles=len(triangles),
                  bridged_voxels=int(np.count_nonzero(bridged & ~grid))),
    )
    (output / "scene.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    with (output / "station_assets.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("station", "source_x", "source_y", "stop_x", "stop_y", "stop_z",
                         "nearest_scan_x", "nearest_scan_y", "nearest_scan_z",
                         "nearest_scan_xy_m", "device", "urdf", "gauges"))
        for task in tasks:
            station = station_by_id[task["station"]]
            survey = station["survey_review"]
            writer.writerow((station["id"], *station["xy"], *station["base_world"],
                             *survey["nearest_source_scan_xyz"], survey["nearest_source_scan_xy_m"],
                             task["device"], task["urdf"], task["gauges"]))
    preview(output, config, np.zeros_like(bridged), origin, stations, tasks, background_review)
    print(f"{len(stations)} stations, {len(tasks)} devices, {len(triangles):,} scan triangles: {output}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=HERE / "site.json")
    parser.add_argument("--output", type=Path, default=HERE / "generated")
    args = parser.parse_args()
    build(args.config, args.output)

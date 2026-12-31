"""Check the ordered stops against the exported collision shapes in PCD coordinates."""
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from shapely.geometry import LineString, MultiPoint, Point
from shapely.ops import unary_union

ROOT = Path(__file__).resolve().parent
BUNDLE = ROOT / "generated"
RADIUS = math.hypot(1.135, .79)/2 + .05


def obstacles(scene):
    ground = scene["config"]["ground_z"]
    for asset in scene["site_assets"] + scene["tasks"]:
        name = asset.get("name") or f"device_{asset['device']}"
        if name == "slab":
            continue
        position = np.array(asset.get("xyz") or asset["asset_anchor_world"])
        rotation = Rotation.from_euler("z", asset["yaw_deg"] if "yaw_deg" in asset else 0, degrees=True)
        xml = ET.parse(BUNDLE / asset["urdf"])
        parts = []
        joints = {j.find("child").get("link"): j for j in xml.findall("joint")}
        for link in xml.findall("link"):
            for item in link.findall("collision"):
                if name == "instrument_room" and item.get("name") in ("ramp", "slab"):
                    continue
                origin = item.find("origin")
                center = position + rotation.apply(np.fromstring(origin.get("xyz"), sep=" "))
                axes = rotation * Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" "))
                if link.get("name") != "base":
                    joint = joints[link.get("name")]
                    assert joint.get("type") == "fixed" and joint.find("parent").get("link") == "base"
                    center += rotation.apply(np.fromstring(joint.find("origin").get("xyz"), sep=" "))
                shape = item.find("geometry")[0]
                if shape.tag == "box":
                    half = np.fromstring(shape.get("size"), sep=" ")/2
                else:
                    radius = float(shape.get("radius"))
                    half = np.array([radius, radius, float(shape.get("length",2*radius))/2])
                corners = center + axes.apply((np.indices((2,2,2)).reshape(3,-1).T*2-1)*half)
                if corners[:,2].min() <= ground+1.4:
                    parts.append(MultiPoint(corners[:,:2]).convex_hull)
        if parts:
            yield name, unary_union(parts)
        if name == "instrument_room":
            x,y = position[:2]
            for side in (-1,1):
                edge = x+side*1.08
                yield "ramp_edge", LineString([(edge,y-6.2),(edge,y-3.4)])


# Intermediate positions in metres. Enter and leave the raised room via its ramp.
VIA = {
    4: [(-38.51,10.85)],
    6: [(-46.6,9.61)],
    8: [(-49.59,7.5),(-50,5.1),(-59.68,4.96),(-59.68,9.95)],
    10: [(-59.68,4.96),(-64.2,6.1)],
    11: [(-66.4,4.25)],
    17: [(-49.35,4.28)],
    18: [(-49.51,6.3)],
    19: [(-47.4,9.55),(-45.1,9.55),(-42.1,7.25),(-38,5.78)],
}


def check():
    scene = json.loads((BUNDLE/"scene.json").read_text())
    if scene["scan"]["enabled"]:
        raise ValueError("This check requires the URDF-only scene")
    stops = {s["id"]:s["base_world"][:2] for s in scene["stations"]}
    planned = stops.copy()
    planned[18] = [stops[18][0]-.32,stops[18][1]]
    shapes = list(obstacles(scene))
    segments = []
    for a,b in zip(stops,list(stops)[1:]):
        direct = LineString([stops[a],stops[b]])
        near = [n for n,g in shapes if g.distance(direct)<RADIUS]
        path = [planned[a],*VIA.get(a,[]),planned[b]]
        line = LineString(path)
        clearance, closest = min((g.distance(line),n) for n,g in shapes)
        print(a,b,near,round(clearance,3),closest)
        segments.append(dict(start=a,end=b,straight_conflicts=near,waypoints=path,
                             clearance_m=round(clearance,4),length_m=round(line.length,3)))
    return segments, shapes, stops


if __name__ == "__main__":
    segments, shapes, stops = check()
    if any(s["clearance_m"] < RADIUS for s in segments):
        raise RuntimeError("Insufficient clearance along patrol")
    route = dict(radius_m=RADIUS, length_m=sum(s["length_m"] for s in segments), segments=segments)
    (BUNDLE/"route.json").write_text(json.dumps(route, indent=2)+"\n")

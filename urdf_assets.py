"""Export editable URDF assets and a scale-only gauge texture."""
import math
from xml.etree import ElementTree as ET

from PIL import Image, ImageDraw, ImageFont


STEEL = (0.64, 0.68, 0.68)
DARK_STEEL = (0.28, 0.36, 0.39)
BLUE = (0.15, 0.39, 0.48)
RED = (0.63, 0.10, 0.07)
CONCRETE = (0.53, 0.52, 0.47)
IVORY = (0.90, 0.90, 0.83)
GREEN = (0.14, 0.35, 0.25)
SWEEP_DEG = 125


def triple(values):
    return " ".join(f"{value:.8g}" for value in values)


class Urdf:
    def __init__(self, name):
        self.robot = ET.Element("robot", name=name)
        self.base = self.link("base")

    def link(self, name):
        link = ET.SubElement(self.robot, "link", name=name)
        inertia = ET.SubElement(link, "inertial")
        ET.SubElement(inertia, "mass", value="0.01")
        ET.SubElement(inertia, "inertia", ixx="0.00001", iyy="0.00001", izz="0.00001",
                      ixy="0", ixz="0", iyz="0")
        return link

    def joint(self, name, child, xyz, kind="fixed"):
        joint = ET.SubElement(self.robot, "joint", name=name, type=kind)
        ET.SubElement(joint, "origin", xyz=triple(xyz))
        ET.SubElement(joint, "parent", link="base")
        ET.SubElement(joint, "child", link=child.attrib["name"])
        if kind == "revolute":
            angle = str(math.radians(SWEEP_DEG))
            ET.SubElement(joint, "axis", xyz="1 0 0")
            ET.SubElement(joint, "limit", lower="-"+angle, upper=angle, effort="0.1", velocity="20")
            ET.SubElement(joint, "dynamics", damping="0.002")

    def part(self, name, geometry, xyz, color, collision=True, rpy=(0, 0, 0), link=None):
        tag, attributes = geometry
        link = self.base if link is None else link
        for kind in ("visual", "collision") if collision else ("visual",):
            element = ET.SubElement(link, kind, name=name)
            ET.SubElement(element, "origin", xyz=triple(xyz), rpy=triple(rpy))
            ET.SubElement(ET.SubElement(element, "geometry"), tag, attributes)
            if kind == "visual":
                material = ET.SubElement(element, "material", name=name + "_paint")
                ET.SubElement(material, "color", rgba=triple((*color, 1)))

    def box(self, name, size, xyz, color, *, link=None, collision=True):
        self.part(name, ("box", {"size": triple(size)}), xyz, color, collision, link=link)

    def tube(self, name, radius, length, xyz, color, axis="z", collision=True, link=None):
        rpy = {"x": (0, math.pi/2, 0), "y": (-math.pi/2, 0, 0), "z": (0, 0, 0)}[axis]
        attrs = {"radius": str(radius)}
        if length is not None:
            attrs["length"] = str(length)
        self.part(name, ("sphere" if length is None else "cylinder", attrs),
                  xyz, color, collision, rpy, link)

    def save(self, filename):
        ET.indent(self.robot)
        ET.ElementTree(self.robot).write(filename, encoding="utf-8", xml_declaration=True)


def dial_files(directory):
    size = 512
    center = (size-1)/2
    image = Image.new("RGB", (size, size), "#ece9dc")
    draw = ImageDraw.Draw(image)
    font = ImageFont.truetype("DejaVuSans.ttf", 30)
    draw.ellipse((10, 10, size-11, size-11), outline="#323934", width=7)

    def point(radius, angle):
        return center + radius*math.sin(angle), center - radius*math.cos(angle)

    for i in range(41):
        angle = math.radians(-SWEEP_DEG + 2*SWEEP_DEG*i/40)
        major = i % 10 == 0
        draw.line([point(222 if major else 216, angle), point(191 if major else 203, angle)],
                  fill="#242924", width=6 if major else 3)
        if major:
            draw.text(point(160, angle), str(i*5//2), anchor="mm",
                      font=font, fill="#242924")
    image.save(directory / "dial.png")

    # The face points along -X. In a front-facing image, -Y points right.
    (directory / "dial.mtl").write_text("newmtl dial\nKd 1 1 1\nmap_Kd dial.png\n")
    rows = ["mtllib dial.mtl", "usemtl dial", "v 0 0 0", "vt 0.5 0.5"]
    for index in range(64):
        angle = index*2*math.pi/64
        y, z = math.cos(angle), math.sin(angle)
        rows.extend([f"v 0 {0.096*y:.8f} {0.096*z:.8f}",
                     f"vt {(1-y)/2:.8f} {(1+z)/2:.8f}"])
    for index in range(64):
        a, b = index+2, (index+1)%64+2
        rows.append(f"f 1/1 {b}/{b} {a}/{a}")
    (directory / "dial.obj").write_text("\n".join(rows) + "\n")


def device_urdf(task, filename):
    model = Urdf(f"device_{task['device']}")
    box, tube = model.box, model.tube
    kind = task["kind"]
    from field_assets import GAUGES, panel, exchanger, inlet, room_line
    layout = GAUGES.get(task["device"])
    if task["device"] in (15,16):
        room_line(model,task["device"])
    elif task["device"] == 3:
        inlet(model, task, filename.parent)
    elif task["device"] in (4, 8):
        exchanger(model, task, filename.parent)
    elif task["device"] in (6, 14):
        panel(model, task, filename.parent)
    elif kind == "utility_wall":
        box("wall", (.26, 2.5, 2.45), (.88, 0, 1.225), IVORY)
        for side in (-1, 1):
            box(f"upright_{side}", (.16, .16, 2.65), (.36, side*1.06, 1.325), BLUE)
            y = side*.49
            tube(f"hose_reel_{side}", .22, .13, (.66, y, 1.27), GREEN, "x")
            tube(f"reel_hub_{side}", .07, .04, (.577, y, 1.27), DARK_STEEL, "x", False)
            tube(f"hose_drop_{side}", .033, .61, (.66, y+.17, .87), GREEN)
            box(f"reel_mount_{side}", (.11, .11, .30), (.73, y, 1.27), DARK_STEEL)
        tube("header", .1, 2.45, (.58, 0, 2.28), STEEL, "y")
    elif kind == "tank_section":
        tube("shell", 1.55, None, (2.38, 0, 2.65), STEEL)
        for side in (-1, 1):
            box(f"column_{side}", (.22, .22, 3.0), (.72, side*1.15, 1.5), BLUE)
            box(f"foot_{side}", (.47, .47, .16), (.72, side*1.15, .08), CONCRETE)
            box(f"brace_{side}", (.13, .13, 1.42), (.74, side*.66, 1.1), BLUE,
                collision=False)
            tube(f"flange_{side}", .155, .055, (.41, side*.94, .59), DARK_STEEL, "y")
        for z in (.61, 1.55, 2.65):
            box(f"beam_{z}", (.16, 2.52, .18), (.71, 0, z), BLUE)
        tube("pipe", .12, 2.46, (.41, 0, .59), STEEL, "y")
    elif kind in ("vessel", "horizontal_vessel"):
        horizontal = kind == "horizontal_vessel"
        radius, height, length = (0.50, 1.30, 1.85) if horizontal else (0.65, 1.42, 1.45)
        axis = "y" if horizontal else "z"
        tube("shell", radius, length, (0.63, 0, height), STEEL, axis)
        for side in (-1, 1):
            y, z = (side*length/2, height) if horizontal else (0, height+side*length/2)
            tube(f"cap_{side}", radius, None, (0.63, y, z), STEEL)
            box(f"support_{side}", (.45, .22, .84), (0.63, side*.43, .42), BLUE)
    elif kind == "panel":
        box("cabinet", (0.32, 0.98, 1.25), (.38, 0, 1.21), (0.68, 0.65, 0.52))
        box("door", (.035, .87, 1.14), (.202, 0, 1.21), (0.71, 0.70, 0.58))
        box("readout", (.025, .30, .18), (.174, 0, 1.55), DARK_STEEL)
        box("readout_frame", (.014, .34, .21), (.19, 0, 1.55), STEEL, collision=False)
        box("door_handle", (.04, .04, .20), (.16, -.37, 1.16), DARK_STEEL, collision=False)
        box("nameplate", (.009, .25, .049), (.179, 0, 1.73), STEEL, collision=False)
        for j in range(3):
            tube(f"button_{j}", .029, .026, (.168, -.18+j*.18, .99),
                 RED if j == 0 else GREEN, "x", collision=False)
        for side in (-1, 1):
            box(f"leg_{side}", (.17, .15, .70), (.40, side*.32, .35), DARK_STEEL)
            box(f"baseplate_{side}", (.34, .25, .07), (.40, side*.32, .035), CONCRETE)
            for z in (.88, 1.58):
                box(f"hinge_{side}_{z}", (.06, .044, .092), (.20, side*.45, z), DARK_STEEL,
                    collision=False)
    elif kind == "pump":
        box("plinth", (.95, 1.46, .21), (.50, 0, .105), CONCRETE)
        tube("pump_body", .39, .6, (.39, -.23, .62), BLUE, "y")
        tube("motor", .26, .63, (.39, .46, .55), DARK_STEEL, "y")
        tube("intake", .17, .90, (.68, -.55, .54), STEEL, "x")
        tube("outlet", .15, .99, (.58, -.34, .93), STEEL)
        tube("outlet_flange", .20, .067, (.58, -.34, 1.34), DARK_STEEL)
        for index in range(6):
            tube(f"motor_fin_{index}", .274, .02, (.39, .24+index*.08, .55), BLUE, "y", False)
    elif kind in ("pipe", "pipe_rack", "fire_manifold"):
        red = kind == "fire_manifold"
        color = RED if red else STEEL
        tube("manifold", .15, 1.73 if kind == "pipe_rack" or red else 1.10,
             (.38, 0, .68), color, "y")
        for side in (-1, 1):
            y = side*(.69 if kind == "pipe_rack" or red else .42)
            tube(f"riser_{side}", .13, 1.72, (.43, y, .97), color)
            tube(f"flange_{side}", .19, .08, (.43, y, .90), DARK_STEEL)
            tube(f"valve_{side}", .16, .06, (.25, y, 1.07), RED, "x")
            tube(f"valve_hub_{side}", .048, .049, (.205, y, 1.07), DARK_STEEL, "x", False)
            box(f"pipe_base_{side}", (.37, .36, .10), (.43, y, .05), CONCRETE)
        if kind == "pipe_rack":
            box("lintel", (.20, 1.90, .18), (.52, 0, 2.10), BLUE)
    else:
        raise ValueError(f"Unknown device model {kind!r}")

    count = task["gauges"]
    if count and not layout and kind != "panel" and task["station"] != 10:
        box("instrument_bracket", (.09, .48 if count > 1 else .10, .45),
            (.145, 0, 1.04), DARK_STEEL)
    if count and kind in ("pipe", "fire_manifold") and task["station"] != 10:
        box("instrument_crossbar", (.34, 1.54 if kind == "fire_manifold" else 1.01, .07),
            (.29, 0, .86), DARK_STEEL)
    for index in range(count):
        column = index % 2 if count > 1 else 0.5
        y = (0.5-column)*0.27
        z = 1.24 + ((0.12 if index < 2 else -0.12) if count > 2 else 0)
        if layout:
            y, z, face = layout[index]
            task.setdefault("surface_textures", {})[f"gauge_{index}_dial"] = face+".png"
        tube(f"gauge_mount_{index}", .028, .18, (.09, y, z), STEEL, "x")

        case = model.link(f"gauge_{index}_case")
        model.joint(f"gauge_{index}_case_fixed", case, (0, y, z))
        tube("case", .111, .065, (.017, 0, 0), DARK_STEEL, "x", link=case)
        tube("face_backing", .096, .01, (-.018, 0, 0), IVORY, "x", False, case)

        dial = model.link(f"gauge_{index}_dial")
        model.joint(f"gauge_{index}_dial_fixed", dial, (-.024, y, z))
        model.part("dial", ("mesh", {"filename": "dial.obj"}), (0, 0, 0),
                   (1, 1, 1), False, link=dial)

        needle = model.link(f"gauge_{index}_needle")
        model.joint(f"gauge_{index}_angle", needle, (-.032, y, z), "revolute")
        box("pointer", (.003, .006, .106), (0, 0, .028), (.10,.10,.11) if layout else RED, link=needle, collision=False)
        tube("hub", .011, .005, (-.001, 0, 0), DARK_STEEL, "x", False, needle)
    model.save(filename)


def build_assets(output, config, tasks):
    directory = output / "assets"
    directory.mkdir(exist_ok=True)
    from field_assets import make_faces
    dial_files(directory)
    make_faces(directory)
    left, right, bottom, top = config["crop_xy"]
    slab = Urdf("slab")
    slab.box("floor", (right-left, top-bottom, .4), (0, 0, -.2), CONCRETE)
    slab.save(directory / "slab.urdf")
    assets = [dict(name="slab", urdf="assets/slab.urdf",
                   xyz=[(left+right)/2, (bottom+top)/2, config["ground_z"]])]
    for index, (x, y, radius, z) in enumerate(config["tanks"], 1):
        name = f"tank_{index}"
        tank = Urdf(name)
        height = z-config["ground_z"]
        tank.tube("shell", radius, None, (0, 0, height), STEEL)
        for i, (dx, dy) in enumerate(((1, 1), (-1, 1), (1, -1), (-1, -1))):
            bx, by = dx*radius*.62, dy*radius*.62
            tank.box(f"foot_{i}", (1.15, 1.15, .22), (bx, by, .11), CONCRETE)
            tank.box(f"leg_{i}", (.36, .36, height), (bx, by, height/2), BLUE)
        for side in (-1, 1):
            tank.box(f"brace_y_{side}", (radius*1.24, .21, .28), (0, side*radius*.62, 2.65), BLUE)
            tank.box(f"brace_x_{side}", (.21, radius*1.24, .28), (side*radius*.62, 0, 2.65), BLUE)
        # Access structures are schematic details based on the field photographs.
        platform_x = radius*.8
        tank.box("access_platform", (1.24, 2.2, .14), (platform_x, 0, 2.65), DARK_STEEL)
        for side in (-1, 1):
            tank.tube(f"rail_post_{side}", .044, 1.05, (platform_x+.55, side, 3.25), BLUE)
            tank.tube(f"ladder_rail_{side}", .035, 2.67, (platform_x+.70, side*.25, 1.335), BLUE)
        tank.tube("platform_handrail", .039, 2.04, (platform_x+.55, 0, 3.75), BLUE, "y")
        for step in range(1, 10):
            tank.tube(f"ladder_rung_{step}", .022, .52, (platform_x+.70, 0, step*.27),
                      STEEL, "y", False)
        tank.tube("bottom_nozzle", .18, 1.18, (0, 0, height-radius+.10), DARK_STEEL)
        tank.save(directory / (name + ".urdf"))
        assets.append(dict(name=name, urdf=f"assets/{name}.urdf", xyz=[x, y, config["ground_z"]]))
    for task in tasks:
        name = f"device_{task['device']:02d}.urdf"
        if task["device"] == 3:
            task["display_value"] = config.get("inlet_display", 36.5)
        device_urdf(task, directory / name)
        task["urdf"] = "assets/" + name
        task["gauge_scale"] = (
            dict(min=0, max=100, sweep_deg=SWEEP_DEG, source="synthetic")
            if task["gauges"] else None
        )
    return assets

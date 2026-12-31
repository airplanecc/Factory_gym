"""Replace selected scan-supported industrial structures with continuous URDF geometry."""
import math

import numpy as np
from scipy import ndimage

from urdf_assets import BLUE, CONCRETE, DARK_STEEL, RED, STEEL, Urdf

# Endpoints trace visible linear structures in the PCD XY plane.
# Each entry is a separate span, leaving openings between supported runs.
WALLS = (
    ("northwest", (-86, 91.1), (-66, 87.6), 2.75),
    ("north_west", (-65, 88.1), (-42, 94.6), 3.45),
    ("north_east", (-39, 94.1), (-7, 101.8), 3.45),
    ("northeast", (-6.5, 101.4), (9.5, 83.1), 4.35),
    ("east_south", (21.8, 39.5), (24.1, 23.3), 3.0),
)
RACKS = (
    ("east_inner", (11.2, 40), (6.55, 74.5), 3.55, 2.15),
    ("east_inner_extension", (6.55, 74.5), (5.56, 84.0), 3.55, 2.15),
    ("east_outer", (22.5, 25), (20.8, 48.5), 5.20, 2.35),
)


def build_background(points, output, ground):
    remaining = np.ones(len(points), dtype=bool)
    assets, evidence = [], []
    for kind, specs in (("wall", WALLS), ("rack", RACKS)):
        for label, start, end, top, *width in specs:
            start, end = np.asarray(start), np.asarray(end)
            delta = end-start
            length = float(np.linalg.norm(delta))
            forward = delta/length
            side = np.array([-forward[1], forward[0]])
            along, across = (points[:, :2]-start) @ forward, (points[:, :2]-start) @ side
            half = .65 if kind == "wall" else width[0]/2+.65
            select = ((along >= 0) & (along <= length) & (abs(across) <= half)
                      & (points[:, 2] > ground+.45) & (points[:, 2] < top+.32))
            bins = np.linspace(0, length, math.ceil(length/4)+1)
            support = np.histogram(along[select], bins=bins)[0]
            if len(support) < 2 or support[0] < 8 or support[-1] < 8 or np.mean(support >= 8) < .8:
                continue
            name = f"{kind}_{label}"
            model = Urdf(name)
            height = top-ground
            bays = math.ceil(length/(4.2 if kind == "wall" else 4.8))
            if kind == "wall":
                model.box("wall", (length, .32, height-.23), (length/2, 0, (height-.23)/2),
                          (.60, .59, .55))
                model.box("coping", (length, .44, .16), (length/2, 0, height-.15), STEEL)
                model.box("plinth", (length, .46, .44), (length/2, 0, .22), CONCRETE)
                for i, x in enumerate(np.linspace(.12, length-.12, bays+1)):
                    model.box(f"pier_{i}", (.25, .53, height-.16), (x, 0, (height-.16)/2), CONCRETE)
                remaining &= ~select
            else:
                span = width[0]
                for i, x in enumerate(np.linspace(.14, length-.14, bays+1)):
                    for sign in (-1, 1):
                        y = sign*(span/2-.15)
                        model.box(f"upright_{i}_{sign}", (.20, .22, height-.26),
                                  (x, y, (height-.26)/2), BLUE)
                        model.box(f"foot_{i}_{sign}", (.55, .55, .23), (x, y, .115), CONCRETE)
                    model.box(f"crossbeam_{i}", (.22, span, .22), (x, 0, height-.63), BLUE)
                # Diagonal members stiffen each end bay while preserving ground access.
                brace_run = min(4.2, length / bays)
                brace_rise = min(1.8, height - 1.0)
                for sign in (-1, 1):
                    y = sign*(span/2-.15)
                    for end_index, x in enumerate((brace_run/2, length-brace_run/2)):
                        model.part(f"brace_{sign}_{end_index}",
                                   ("box", {"size": f"{math.hypot(brace_run, brace_rise)} .12 .12"}),
                                   (x, y, height-.68-brace_rise/2), DARK_STEEL,
                                   rpy=(0, math.atan2(brace_rise, brace_run), 0))
                for sign in (-1, 1):
                    model.box(f"stringer_{sign}", (length, .17, .23),
                              (length/2, sign*(span/2-.15), height-.68), BLUE)
                for i, y in enumerate(np.linspace(-span*.34, span*.34, 3)):
                    model.part(f"pipe_{i}", ("cylinder", {"radius": str(.13+.025*i),
                               "length": str(length)}), (length/2, y, height-.30),
                               STEEL if i != 1 else DARK_STEEL, rpy=(0, math.pi/2, 0))
                    for j, x in enumerate(np.linspace(.25, length-.25, bays)):
                        model.tube(f"joint_{i}_{j}", .19+.025*i, .09,
                                   (x, y, height-.30), DARK_STEEL, "x")
                # Replace the scanned overhead band while keeping low equipment in the rack corridor.
                remaining &= ~(select & (points[:, 2] > top-1.35))
            model.save(output / "assets" / f"{name}.urdf")
            assets.append(dict(name=name, urdf=f"assets/{name}.urdf", xyz=[*start.tolist(), ground],
                               yaw_deg=math.degrees(math.atan2(delta[1], delta[0]))))
            evidence.append(dict(asset=name, start_xy=start.tolist(), end_xy=end.tolist(),
                                 top_z=top, candidate_points_by_bay=support.tolist(),
                                 source="scan_guided_approximation"))
    return remaining, assets, evidence


# Observed beam heights in PCD Z, one set per scan-fitted tank.
TANK_LEVELS = (
    (1.63, 3.43, 5.59, 7.39),
    (1.45, 3.25, 5.41, 7.21, 9.3),
    (1.99, 4.69, 7.39, 10.09),
)


def build_tank_frames(points, tanks, output, ground):
    """Complete a regular access envelope around scan-fitted tanks."""
    retained = np.ones(len(points), dtype=bool)
    assets, review = [], []
    for index, (x, y, radius, center_z) in enumerate(tanks, 1):
        levels = TANK_LEVELS[index-1]
        # A regular six-sided envelope completes the observed access framework.
        # Unsupported faces are explicitly recorded as inferred geometry.
        apothem = radius + .65
        circumradius = apothem / math.cos(math.pi/6)
        angles = np.radians(35 + np.arange(6)*60)
        corners = np.column_stack((np.cos(angles), np.sin(angles))) * circumradius
        delta = points[:, :2] - [x, y]
        sphere_error = abs(np.linalg.norm(points - [x, y, center_z], axis=1) - radius)
        reconstruction_volume = ((np.linalg.norm(delta, axis=1) < circumradius+.45)
                                 & (points[:, 2] > ground+.4)
                                 & (points[:, 2] < center_z+radius+.65)
                                 & (sphere_error > .25))
        replaced = np.zeros(len(points), dtype=bool)
        name = f"tank_enclosure_{index}"
        model = Urdf(name)
        highest = levels[-1] + .28
        face_evidence = []
        for face in range(6):
            start, end = corners[face], corners[(face+1) % 6]
            direction = (end-start) / np.linalg.norm(end-start)
            length = float(np.linalg.norm(end-start))
            normal = np.array([-direction[1], direction[0]])
            along = (delta-start) @ direction
            across = (delta-start) @ normal
            envelope = ((along > -.5) & (along < length+.5) & (abs(across) < 1.05)
                        & (points[:, 2] > ground+.4) & (points[:, 2] < highest+.6)
                        & (sphere_error > .25))
            counts = [int(np.count_nonzero(envelope & (abs(points[:, 2]-z) < .35)))
                      for z in levels]
            # Suppress only returns near reconstructed members. Preserve other
            # observations for later inspection and reconstruction.
            member = np.zeros(len(points), dtype=bool)
            for level in levels:
                member |= abs(points[:, 2] - level) < .27
            for position in (0, length/2, length):
                member |= abs(along-position) < .30
            replaced |= envelope & (abs(across) < .38) & member
            face_evidence.append(dict(face=face, observed_points_by_beam=counts,
                                      inferred=sum(n >= 18 for n in counts) < 2))
            yaw = math.atan2(direction[1], direction[0])
            midpoint = (start+end)/2
            for row, level in enumerate(levels):
                model.part(f"beam_{face}_{row}", ("box", {"size": f"{length+.15} .19 .22"}),
                           (*midpoint, level-ground), BLUE, rpy=(0, 0, yaw))
            for post, position in enumerate((start, midpoint)):
                model.box(f"post_{face}_{post}", (.23, .23, highest-ground),
                          (*position, (highest-ground)/2), BLUE)
                model.box(f"foot_{face}_{post}", (.66, .66, .24), (*position, .12), CONCRETE)
            # Continuous rails on the access level replace the broken upper scan band.
            deck = levels[1]-ground
            model.part(f"deck_{face}", ("box", {"size": f"{length} .66 .10"}),
                       (*midpoint, deck-.10), DARK_STEEL, rpy=(0, 0, yaw))
            for height in (.52, 1.04):
                model.part(f"rail_{face}_{height}",
                           ("cylinder", {"radius": ".038", "length": str(length)}),
                           (*midpoint, deck+height), BLUE, rpy=(0, math.pi/2, yaw))
            for post, position in enumerate((start, midpoint)):
                model.tube(f"rail_post_{face}_{post}", .038, 1.04,
                           (*position, deck+.52), BLUE)
        retained &= ~replaced
        model.save(output / "assets" / f"{name}.urdf")
        assets.append(dict(name=name, urdf=f"assets/{name}.urdf", xyz=[x, y, ground], yaw_deg=0))
        review.append(dict(asset=name, start_xy=(corners[0]+[x,y]).tolist(),
                           end_xy=(corners[3]+[x,y]).tolist(), top_z=highest, tank=index,
                           faces=face_evidence, envelope_apothem_m=apothem,
                           suppressed_scan_points=int(replaced.sum()),
                           candidate_envelope_points=int(reconstruction_volume.sum()),
                           unresolved_geometry="Unmatched scan returns retained subject to sphere filtering",
                           source="scan_guided_approximation"))
    return retained, assets, review


def build_pipe_spans(points, output, ground):
    """Model straight runs with evidence along their axis; omit unobserved connections."""
    retained = np.ones(len(points), dtype=bool)
    assets, review = [], []
    for name, start, end, height, radius in (
        ("pipe_south_run", (-52., 7.15), (-37., 3.35), 1.65, .15),
        ("pipe_tank_east_approach", (8.95, 46.75), (11.6, 46.75), 2.90, .16),
    ):
        start, end = np.array(start), np.array(end)
        delta = end-start
        length = np.linalg.norm(delta)
        direction = delta/length
        along = (points[:, :2]-start) @ direction
        across = (points[:, :2]-start) @ [-direction[1], direction[0]]
        band = ((along >= 0) & (along <= length) & (abs(across) <= .34)
                & (abs(points[:, 2]-height) < .35))
        bins = np.linspace(0, length, max(3, math.ceil(length/1.9)+1))
        counts = np.histogram(along[band], bins=bins)[0]
        if np.min(counts) < 5:
            continue
        model = Urdf(name)
        z = height-ground
        model.tube("run", radius, length, (length/2, 0, z), STEEL, "x")
        for i, x in enumerate(np.linspace(.17, length-.17, math.ceil(length/4)+1)):
            model.tube(f"coupling_{i}", radius+.05, .13, (x, 0, z), DARK_STEEL, "x")
            if height > 2.15 or 0 < i < math.ceil(length/4):
                model.box(f"post_{i}", (.19, .22, z-radius), (x, .15, (z-radius)/2), BLUE)
                model.box(f"foot_{i}", (.46, .48, .18), (x, .15, .09), CONCRETE)
        model.save(output / "assets" / f"{name}.urdf")
        retained &= ~band
        assets.append(dict(name=name, urdf=f"assets/{name}.urdf", xyz=[*start.tolist(), ground],
                           yaw_deg=math.degrees(math.atan2(delta[1], delta[0]))))
        review.append(dict(asset=name, start_xy=start.tolist(), end_xy=end.tolist(), top_z=height+radius,
                           candidate_points_by_bay=counts.tolist(),
                           replaced_points=int(band.sum()), source="scan_guided_approximation"))
    return retained, assets, review


def build_tank_pipelines(points, tanks, output, ground):
    """Complete an approximate low-level header and two tank branches from scan traces."""
    model = Urdf("tank_pipe_network")
    retained = np.ones(len(points), dtype=bool)
    paths = [[(-3.2, 73., 1.78), (-.2, 41., 1.78)]]
    for x, y, radius, center_z in tanks[:2]:
        height = 1.78
        socket_x = x + math.sqrt(max(0, radius**2-(center_z-height)**2))
        junction_x = -3.2 + (73-y)*3/32
        paths.append([(socket_x, y, height), (junction_x, y, height)])
    review = []
    for index, path in enumerate(paths):
        for segment, (start, end) in enumerate(zip(path, path[1:])):
            start, end = np.array(start), np.array(end)
            delta = end-start
            length = float(np.linalg.norm(delta))
            direction = delta/length
            along = (points-start) @ direction
            distance = np.linalg.norm((points-start)-along[:, None]*direction, axis=1)
            band = (along >= 0) & (along <= length) & (distance < .48)
            counts = np.histogram(along[band], bins=np.linspace(0,length,math.ceil(length/2)+1))[0]
            midpoint = (start+end)/2 - [0,0,ground]
            rpy = (0, math.acos(direction[2]), math.atan2(direction[1], direction[0]))
            model.part(f"run_{index}_{segment}",
                       ("cylinder", {"radius": ".16", "length": str(length)}),
                       midpoint, STEEL, rpy=rpy)
            for joint, fraction in enumerate(np.linspace(.03,.97,max(2,math.ceil(length/4)))):
                center = start + fraction*delta - [0,0,ground]
                model.part(f"flange_{index}_{segment}_{joint}",
                           ("cylinder", {"radius": ".225", "length": ".12"}),
                           center, DARK_STEEL, rpy=rpy)
            for support, fraction in enumerate(np.linspace(.15,.85,max(2,math.ceil(length/8)))):
                position = start+fraction*delta
                height = position[2]-ground-.16
                model.box(f"support_{index}_{segment}_{support}", (.24,.34,height),
                          (*position[:2],height/2), BLUE)
                model.box(f"foot_{index}_{segment}_{support}", (.60,.65,.20),
                          (*position[:2],.10), CONCRETE)
            if index > 0:
                position = start+.6*delta-[0,0,ground]
                model.tube(f"valve_body_{index}",.25,.42,position,DARK_STEEL,"x")
                model.tube(f"valve_stem_{index}",.035,.40,position+[0,0,.30],STEEL)
                model.tube(f"valve_wheel_{index}",.19,.035,position+[0,0,.51],RED)
            retained &= ~band
            review.append(dict(asset="tank_pipe_network", start_xy=start[:2].tolist(),
                               end_xy=end[:2].tolist(), top_z=float(start[2]+.16),
                               candidate_points_by_bay=counts.tolist(),
                               inferred_length_m=round(float(np.count_nonzero(counts < 5)*length/len(counts)),2),
                               replaced_points=int(band.sum()), source="scan_guided_approximation"))
    model.save(output / "assets/tank_pipe_network.urdf")
    return retained, [dict(name="tank_pipe_network", urdf="assets/tank_pipe_network.urdf",
                           xyz=[0,0,ground], yaw_deg=0)], review


def bridge_scan_gaps(grid, voxel):
    """Fill a one-cell break only between runs supported on both sides."""
    bridged = grid.copy()
    for axis in range(3):
        shape = [1, 1, 1]
        shape[axis] = 3
        continuations = ndimage.binary_closing(grid, structure=np.ones(shape, dtype=bool)) & ~grid
        # Keep the navigation band and station clearances based on the original scan.
        continuations[:, :, :1+math.ceil(2.15/voxel)] = False
        bridged |= continuations
    return bridged

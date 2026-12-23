"""Common 3–6 motor extraHand chassis and insertion study.

Printed bodies describe the chassis and removable module housings. The
drivetrain and electrical blocks are interface envelopes, kept out of STLs.
"""
from dataclasses import dataclass
import itertools
import math
from pathlib import Path

import numpy as np
import trimesh

import l3s_check
import l3s_service as cad
import preview as pv
import extrahand_cartridge_L3S as sts

OUT = Path(__file__).resolve().parent / "out" / "modular_motor_bays"
APOTHEM = 81.0
WALL = 2.5
SHELL_BOT, SHELL_TOP = -115.0, -12.0
FLEX_Z, SWIVEL_Z = -75.0, -24.0
SERVO_FACE = 43.5
PINION_R = 20.0
FINGER_R = 35.0
SWIVEL_TANGENT = -PINION_R * math.sin(math.radians(60))
OPENING_W = 34.6
TRACK_START = 50.0
SEAT_DEPTH = 0.22
COLLISION_TOLERANCE = 0.015

# Three flexion servos remain in every condition. Rotate each partial mask
# across the three stations to avoid folding station effects into motor count.
CONFIGURATIONS = {3: (), 4: (0,), 5: (0, 1), 6: (0, 1, 2)}


@dataclass(frozen=True)
class Bay:
    kind: str
    finger: int
    angle: float
    tangent: float
    z: float

    @property
    def name(self):
        return f"{self.kind}_{self.finger + 1}"

    def place(self, local, slide=0.0):
        mesh = local.copy()
        mesh.apply_translation([slide, self.tangent, self.z])
        return cad.place(mesh, self.angle, 0)


def hex_prism(apothem, lo, hi, initial_face):
    radius = apothem / math.cos(math.pi / 6)
    vertices = [(radius * math.cos(a), radius * math.sin(a), z)
                for z in (lo, hi)
                for a in np.deg2rad(np.arange(initial_face + 30, initial_face + 390, 60))]
    return trimesh.convex.convex_hull(vertices)


def _aperture():
    return cad.box([[APOTHEM - WALL - 1, -OPENING_W / 2, -38.6],
                    [APOTHEM + 1, OPENING_W / 2, 11.35]])


def _panel_holes():
    return [cad.radial_hole(3.4, APOTHEM - WALL - 1, APOTHEM + 4, y, z)
            for y in (-20.3, 20.3) for z in (-31.5, 4.0)]


def _rails():
    solids = []
    for sign in (-1, 1):
        foot = sorted([13 * sign, 18.8 * sign])
        wall = sorted([15.60 * sign, 18.8 * sign])
        lip = sorted([14.35 * sign, 18.8 * sign])
        solids.extend([
            cad.box([[TRACK_START, foot[0], -38.1], [APOTHEM - 0.1, foot[1], -36.55]]),
            cad.box([[TRACK_START, wall[0], -38.1], [APOTHEM - 0.1, wall[1], -33.4]]),
            cad.box([[TRACK_START, lip[0], -34.55], [APOTHEM - 0.1, lip[1], -33.4]]),
        ])
    return cad.union(solids)


def power_plate(z=-33):
    """Replaceable inlet blank. Drill a second one for the measured connector."""
    blank = cad.box([[APOTHEM + SEAT_DEPTH, -22, z - 11],
                     [APOTHEM + 3.0, 22, z + 11]])
    screws = [cad.radial_hole(3.4, APOTHEM - 4, APOTHEM + 4, y, z) for y in (-18, 18)]
    return cad.cut(blank, screws), screws


def xt60_plate(angle, z=-33):
    # AMASS XT60E-M v1.2 drawing: surface-mount body, 20 mm hole pitch.
    # Cut for the rear terminals, not for the full connector body.
    plate, _ = power_plate(z)
    solder_window = cad.box([[APOTHEM - 0.5, -5.1, z - 2.65],
                             [APOTHEM + 4.0, 5.1, z + 2.65]])
    screws = [cad.radial_hole(3.2, APOTHEM - 1, APOTHEM + 4.0, y, z)
              for y in (-10.0, 10.0)]
    return cad.place(cad.cut(plate, [solder_window, *screws]), angle, 0)


def chassis(G, p, bays):
    """Enclosure and rails form the same fixed body in all configurations."""
    angle = G.angles[0]
    outer = hex_prism(APOTHEM, SHELL_BOT, SHELL_TOP, angle)
    inner = hex_prism(APOTHEM - WALL, SHELL_BOT - 0.5, SHELL_TOP + 0.5, angle)
    rim = cad.cut(outer, [inner])
    rim = cad.cut(rim, [bay.place(_aperture()) for bay in bays])
    # Independent rails tie into the wall at their outer ends, just outside
    # the aperture. Each removable cassette seats against the outside panel.
    raceways = []
    for a in np.arange(angle + 30, angle + 390, 60):
        for sign in (-1, 1):
            lo, hi = sorted([3.5 * sign, 5.1 * sign])
            raceways.append(cad.place(cad.box([[84.7, lo, -109], [89.4, hi, -20]]), a, 0))
    shell = cad.union([rim, *(bay.place(_rails()) for bay in bays), *raceways])
    entry, screws = power_plate()
    port = cad.box([[APOTHEM - 4, -14.5, -40.0], [APOTHEM + 4, 14.5, -26.0]])
    cutouts = [bay.place(hole) for bay in bays for hole in _panel_holes()]
    cutouts.extend(cad.place(hole, angle, 0) for hole in [port, *screws])

    # Six bolting lugs around both endcaps, outside of the cassette travel.
    ends = []
    for a in np.arange(angle + 30, angle + 390, 60):
        for lo, hi in [(SHELL_BOT, SHELL_BOT + 6), (SHELL_TOP - 6, SHELL_TOP)]:
            # Vertex-region lugs on the inside of the hex, at r=88.5 mm.
            xy = tuple(88.5 * np.array([math.cos(math.radians(a)), math.sin(math.radians(a))]))
            ends.append(cad.cylinder(8.3, lo, hi, xy))
        cutouts.append(cad.cylinder(3.4, SHELL_BOT - 5, SHELL_TOP + 5, xy))
    shell = cad.cut(cad.union([shell, *ends]), cutouts)

    def cap(lo, hi):
        solid = hex_prism(APOTHEM, lo, hi, angle)
        screws = []
        for a in np.arange(angle + 30, angle + 390, 60):
            xy = tuple(88.5 * np.array([math.cos(math.radians(a)), math.sin(math.radians(a))]))
            screws.append(cad.cylinder(3.4, lo - 1, hi + 1, xy))
        return cad.cut(solid, screws)

    # Reuse the current palm face, bearing seats and peg datum from the
    # checked geometry. The wider cap joins it below the Ø86 mm face.
    old_palm = G.tags["palm"][0][2].mesh
    palm_core = trimesh.boolean.intersection(
        [old_palm, cad.box([[-44, -44, -15], [44, 44, 0.1]])], engine=cad.ENGINE)
    top = cad.cut(cap(SHELL_TOP, -7.0), [cad.cylinder(83.7, SHELL_TOP - 1, -6.0)])
    top = cad.union([top, palm_core])
    bottom = cap(-119.0, SHELL_BOT)
    fasteners = [cad.cylinder(3.4, -120, -114, pv.geo.polar(p["IF_R"], a))
                 for a in pv.geo.lug_angles(G)]
    fasteners.append(cad.cylinder(3.4, -120, -114, pv.geo.polar(p["IF_R"], pv.geo.key_pin_angle(G))))
    fasteners.append(cad.cylinder(12.0, -120, -114))
    bottom = cad.cut(bottom, fasteners)
    return shell, top, bottom, cad.place(entry, angle, 0)


def cassette():
    """Two side keys, rear motor ears, and a replaceable external face."""
    face = blank()
    arms = []
    for sign in (-1, 1):
        # Case width is 24.73 mm. Leave clearance to its long sides.
        y = sorted([13.40 * sign, 15.25 * sign])
        riser = sorted([12.7 * sign, 14.05 * sign])
        arms.extend([
            cad.box([[46.0, y[0], -36.24], [APOTHEM + 0.4, y[1], -34.88]]),
            cad.box([[72.55, riser[0], -35.2], [76.3, riser[1], -5.4]]),
        ])
        y = sorted([(sts.HOLE_HALF_WIDTH - 2.15) * sign, 14.15 * sign])
        arms.append(cad.box([[72.55, y[0], -35.2], [75.35, y[1], -5.4]]))
    mount_holes = [cad.radial_hole(3.25, 72.46, 76.40, y, -offset)
                   for y in (-sts.HOLE_HALF_WIDTH, sts.HOLE_HALF_WIDTH)
                   for offset in sts.REAR_HOLES]
    return cad.cut(cad.union([face, *arms]), mount_holes)


def blank():
    face = cad.box([[APOTHEM + SEAT_DEPTH, -23.3, -40.1], [APOTHEM + 3, 23.3, 13.2]])
    return cad.cut(face, _panel_holes())


def motor(p, angles):
    fixture = pv.TrimeshBackend(p, angles)
    sts.build_servo(fixture, "servo", 0)
    geometry = fixture.tags["servo"][0][2].mesh.copy()
    geometry.apply_transform(trimesh.transformations.rotation_matrix(math.pi, [0, 0, 1]))
    geometry.apply_translation([SERVO_FACE + sts.FACE_X, 0, 0])
    return geometry


def drive_envelopes(angles):
    """Fixed actuator interfaces and bounds for carried mechanical loads."""
    envelopes = {}
    for k, a in enumerate(angles):
        # Plan view pitch centres are 15 mm apart for two equal m0.5/Z30 gears.
        # Use pitch cylinders as reference envelopes, not gear tooth solids.
        point = pv.geo.polar(PINION_R, a)
        envelopes[f"pinion_pitch_{k+1}"] = cad.cylinder(14.9, -10.5, -6.5, point)
        envelopes[f"swivel_box_{k+1}"] = cad.cylinder(13.0, -30.2, -10.7, point)
        envelopes[f"swivel_input_{k+1}"] = cad.place(
            cad.radial_hole(5.0, PINION_R * math.cos(math.pi / 3), 39.8, SWIVEL_TANGENT, SWIVEL_Z),
            a + 60, 0)
        envelopes[f"rotating_rod_coupler_{k+1}"] = cad.cylinder(
            14.0, -43.5, -16.2, pv.geo.polar(FINGER_R, a))
        envelopes[f"pusher_guidance_{k+1}"] = cad.place(
            cad.box([[31.8, -4.5, -64.3], [38.2, 4.5, -43.0]]), a, 0)
        envelopes[f"fixed_flexion_input_{k+1}"] = cad.place(
            cad.radial_hole(5.0, 34.5, 39.8, 0, FLEX_Z), a, 0)
        envelopes[f"flexion_crank_sweep_{k+1}"] = cad.place(
            cad.radial_hole(18.0, 32.0, 34.4, 0, FLEX_Z), a, 0)
    return envelopes


def lock_envelope(bay):
    return bay.place(cad.radial_hole(5.0, 40.1, APOTHEM + SEAT_DEPTH, 0, 0))


def validate(bays, chassis_mesh, top, bottom, panel, holder, cap, servo, envelopes):
    fixed = {"case": chassis_mesh, "palm": top, "base": bottom, "power_plate": panel}
    fixtures = {**fixed, **envelopes}
    failures = []

    def check(label, mesh, others):
        for name, other in others.items():
            value = cad.overlap(mesh, other)
            if value > COLLISION_TOLERANCE:
                failures.append((label, name, round(value, 3)))

    for label, body in fixed.items():
        if not body.is_watertight or len(body.split(only_watertight=False)) != 1:
            failures.append((label, "expected a single watertight body"))
    for label, body in (("cassette", holder), ("blank plate", cap)):
        if not body.is_watertight or len(body.split(only_watertight=False)) != 1:
            failures.append((label, "expected a single watertight body"))
    check("bare servo/rear carrier", servo, {"carrier": holder})
    for (left, a), (right, b) in itertools.combinations(envelopes.items(), 2):
        # These are mating interfaces to be designed in detail. Their fixed
        # components can intentionally share a datum or overlap here.
        station_a = left.rsplit("_", 1)[1]
        station_b = right.rsplit("_", 1)[1]
        if station_a == station_b and any(
            left.startswith(x) and right.startswith(y) for x, y in [
                ("swivel_box", "swivel_input"),
                ("rotating_rod_coupler", "pusher_guidance"),
            ]
        ):
            continue
        check(left, a, {right: b})
    for name, geom in envelopes.items():
        check(name, geom, fixed)
    def validate_configuration(count, active):
        before = len(failures)
        occupied = {}
        for bay in bays:
            if bay.kind == "flex" or bay.finger in active:
                occupied[bay.name + " carrier"] = bay.place(holder)
                occupied[bay.name + " servo"] = bay.place(servo)
            else:
                occupied[bay.name + " cover"] = bay.place(cap)
                occupied[bay.name + " lock envelope"] = lock_envelope(bay)
        for (name, a), (other, b) in itertools.combinations(occupied.items(), 2):
            check(name, a, {other: b})
        for name, geom in occupied.items():
            check(name, geom, fixtures)
        active_label = ",".join(str(finger + 1) for finger in active) or "none"
        print(f"{count} motors | active swivels {active_label} | nominal seated envelopes: "
              f"{'PASS' if len(failures) == before else failures[before:]}", flush=True)

    for count in CONFIGURATIONS:
        for active in itertools.combinations(range(3), count - 3):
            validate_configuration(count, active)

    for bay in bays:
        before = len(failures)
        other_bays = {b.name + " cassette": b.place(holder) for b in bays if b != bay}
        other_motors = {b.name + " servo": b.place(servo) for b in bays if b != bay}
        others = {**fixtures, **other_bays, **other_motors}
        for slide in np.linspace(0, 49, 50):
            for part, mesh in (("motor", servo), ("carrier", holder)):
                check(f"{bay.name} {part} at {slide:.0f} mm", bay.place(mesh, slide), others)
        print(f"{bay.name} | straight insertion: "
              f"{'PASS' if len(failures) == before else failures[before:before+5]}", flush=True)
    if failures:
        raise RuntimeError(f"Nominal packaging errors ({len(failures)}): {failures[:32]}")
    print("All motor/cover substitutions use independent bays. Checked at 1 mm insertion increments.")


def finger_models(G, p):
    """Use the same visible L3S linkage and stations in every layout."""
    for name, builder in l3s_check.lf.COMPONENTS:
        builder(G, name)
    home = l3s_check.fingers.pose(G, 0.0)
    for k, angle in enumerate(G.angles):
        for _, kind, part, mesh in home:
            # An actual toothed sector interface is still required on each
            # driven swivel. The existing simplified proxy is left out.
            if part != "swivel_gear":
                yield f"finger_{k + 1}/{part}", kind, cad.place(mesh, angle, p["BASE_R"])


def exports(bays, shell, top, bottom, panel, holder, cap, servo, envelopes, fingers):
    OUT.mkdir(parents=True, exist_ok=True)
    parts = {"chassis": shell, "palm_top": top, "base": bottom, "power_inlet_blank": panel,
             "power_inlet_XT60E-M_trial": xt60_plate(bays[0].angle),
             "motor_cassette": holder, "unused_bay_cover": cap}
    for name, mesh in parts.items():
        # Exact coordinates preserved in these CAD prototype meshes.
        mesh.export(OUT / f"{name}.stl")
    # A small rail gauge uses the same profile as the full chassis.
    # Its side rails connect through a floor outside the mating surfaces.
    rails = trimesh.boolean.intersection(
        [_rails(), cad.box([[55, -20, -41], [67, 20, -32]])], engine=cad.ENGINE)
    bridge = cad.box([[55, -18.8, -40.7], [67, 18.8, -37.8]])
    gauge = l3s_check.flat_mesh(cad.union([rails, bridge]), np.eye(4))
    gauge.export(OUT / "slide_rail_fit_gauge.stl")
    keys = trimesh.boolean.intersection(
        [holder, cad.box([[52, -15.3, -36.3], [68, 15.3, -34.85]])], engine=cad.ENGINE)
    tab = cad.box([[67.5, -15.23, -36.24], [72.0, 15.23, -34.88]])
    coupon = l3s_check.flat_mesh(cad.union([keys, tab]), np.eye(4))
    coupon.export(OUT / "slide_rail_key_sample.stl")
    l3s_check.write_plate(OUT, "slide_rail_fit_gauge",
                          [("slide_rail_fit_gauge", gauge), ("slide_rail_key_sample", coupon)])
    for count, active in CONFIGURATIONS.items():
        scene = trimesh.Scene()
        shell_copy = shell.copy()
        shell_copy.visual.face_colors = [45, 125, 151, 105]
        scene.add_geometry(shell_copy, node_name="fixed_chassis")
        for name, mesh in [("shared_palm", top), ("shared_base", bottom), ("replaceable_power_plate", panel)]:
            model = mesh.copy()
            model.visual.face_colors = [61, 89, 115, 255]
            scene.add_geometry(model, node_name=name)
        for name, kind, mesh in fingers:
            model = mesh.copy()
            model.visual.face_colors = [44, 95, 141, 255] if kind == "pad" else [190, 199, 207, 255]
            scene.add_geometry(model, node_name=name)
        for name, mesh in envelopes.items():
            model = mesh.copy()
            model.visual.face_colors = [219, 170, 65, 230]
            scene.add_geometry(model, node_name=name)
        for bay in bays:
            driven = bay.kind == "flex" or bay.finger in active
            cover = bay.place(holder if driven else cap)
            cover.visual.face_colors = [54, 68, 78, 255] if driven else [143, 156, 174, 255]
            scene.add_geometry(cover, node_name=f"{bay.name}_{'cassette' if driven else 'cover'}")
            if driven:
                model = bay.place(servo)
                model.visual.face_colors = [207, 119, 57, 255] if bay.kind == "swivel" else [66, 135, 173, 255]
                scene.add_geometry(model, node_name=f"{bay.name}_STS3215")
            else:
                # Reserve a direct, removable steel locking spindle from the
                # cover to the common drive interface. Final key geometry and
                # clamp are deliberately excluded from printable models.
                lock = lock_envelope(bay)
                lock.visual.face_colors = [225, 119, 87, 255]
                scene.add_geometry(lock, node_name=f"{bay.name}_fixed_lock_envelope")
        scene.export(OUT / f"extraHand_{count}_motor_layout.glb")


def main():
    p = pv.values()
    G = pv.TrimeshBackend(p, pv.FINGER_ANG)
    pv.geo.build_palm(G, "palm")
    bays = [
        bay for k, a in enumerate(G.angles) for bay in (
            Bay("flex", k, a, 0.0, FLEX_Z),
            Bay("swivel", k, a + 60, SWIVEL_TANGENT, SWIVEL_Z),
        )
    ]
    shell, top, bottom, panel = chassis(G, p, bays)
    holder, cap, servo = cassette(), blank(), motor(p, G.angles)
    envelopes = drive_envelopes(G.angles)
    validate(bays, shell, top, bottom, panel, holder, cap, servo, envelopes)
    fingers = list(finger_models(G, p))
    exports(bays, shell, top, bottom, panel, holder, cap, servo, envelopes, fingers)
    print(f"Wrote common prototype bodies and all four GLB layouts to {OUT}")


if __name__ == "__main__":
    main()

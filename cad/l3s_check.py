"""Build, check and optionally export L3S using the shared CAD feature list."""
import argparse
import itertools
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

import linkfinger as fingers
from export_print import DORSAL_DOWN, write_3mf
from linkfinger import lf, pv
import extrahand_cartridge_L3S as drive

HERE = Path(__file__).resolve().parent
POSES = (-10, 0, 30, 60, 90)
CART_PARTS = {"cage_L3S", "servo_STS3215", "crank_L3S", "pusher_L3S", "pusher_clamp_screw", "keeper_screw", "steel_rod_L"}
PART_VOLUME_TOLERANCE = 0.02


def cylinder(axis, center, diameter, length):
    mesh = trimesh.creation.cylinder(radius=diameter / 2, height=length, sections=48)
    if axis == "x":
        mesh.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0]))
    elif axis == "y":
        mesh.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
    mesh.apply_translation(center)
    return mesh


def scene(G, p, angle, show_palm=True, screws=True):
    theta = math.radians(angle)
    ds = lf.kin(theta)["S"][1] - lf.kin(0)["S"][1]
    parts = []
    fixed = ("palm", "mount", "cage_L3S") if show_palm else ("mount", "cage_L3S")
    for comp in fixed:
        for kind, part, body in G.tags[comp]:
            parts.append((f"{comp}/{part}", kind, comp, body.mesh.copy()))
    for k, (a, level) in enumerate(zip(G.angles, drive.LEVELS)):
        station = pv.T_station(a, p["BASE_R"])
        for _, kind, part, mesh in fingers.pose(G, theta):
            mesh.apply_transform(station)
            parts.append((f"finger{k}/{part}", kind, part, mesh))
        for kind, part, body in G.tags[f"drive_L3S_{k}"]:
            mesh = body.mesh.copy()
            if part == "crank_L3S":
                rotation = drive.phi_of(ds) - drive.phi_of(0)
                mesh.apply_transform(trimesh.transformations.rotation_matrix(rotation, [1, 0, 0],
                                                                            point=[0, 0, level]))
            if part == "pusher_L3S":
                mesh.apply_translation([0, 0, ds])
            mesh.apply_transform(station)
            parts.append((f"drive{k}/{part}", kind, part, mesh))
        if screws:
            y = drive.CLAMP_SCREW_Y
            z = drive.CLAMP_SCREW_Z + ds
            x = drive.CLAMP_HEAD_SEAT_X
            head = cylinder("x", (x + drive.CLAMP_HEAD_HEIGHT / 2, y, z),
                            drive.CLAMP_HEAD_D, drive.CLAMP_HEAD_HEIGHT)
            shaft = cylinder("x", (x - 7.99, y, z), 3, 16.02)
            screw = trimesh.boolean.union([head, shaft], engine="manifold")
            screw.apply_transform(station)
            parts.append((f"drive{k}/rod_clamp_screw", "gear", "pusher_clamp_screw", screw))

            slider = lf.kin(theta)["S"][1]
            seat = lf.LF["SLIDER_CLAMP_SEAT"]
            clamp_y = lf.LF["SLIDER_CLAMP_Y"]
            slider_head = cylinder("x", (seat + 1.5, clamp_y, slider), 5.5, 3.0)
            slider_shaft = cylinder("x", (seat - 7.99, clamp_y, slider), 3, 16.02)
            screw = trimesh.boolean.union([slider_head, slider_shaft], engine="manifold")
            screw.apply_transform(station)
            parts.append((f"finger{k}/slider_clamp_screw", "gear", "slider_clamp_screw", screw))

            kx, kz = lf.kin(theta)["K"]
            seat = lf.LF["K_SCREW_SEAT"]
            length = lf.LF["K_SCREW_LENGTH"]
            pin = cylinder("y", (kx, seat + length / 2 - 0.01, kz), 3, length + 0.02)
            head = cylinder("y", (kx, seat - 1.5, kz), 5.5, 3.0)
            screw = trimesh.boolean.union([pin, head], engine="manifold")
            screw.apply_transform(station)
            parts.append((f"finger{k}/K_screw", "gear", "K_screw", screw))
            for i, height in enumerate(drive.guide_heights(k)):
                x, y = drive.GUIDE_FASTENER
                z = height + drive.KEEPER_T
                head = cylinder("z", (x, y, z + 1.5), 5.5, 3)
                shaft = cylinder("z", (x, y, z - 7.99), 3, 16.02)
                screw = trimesh.boolean.union([head, shaft], engine="manifold")
                screw.apply_transform(station)
                parts.append((f"drive{k}/keeper_screw_{i}", "gear", "keeper_screw", screw))
    return parts


def check(G, frames, p):
    failed = False
    for angle in POSES:
        parts = scene(G, p, angle)
        hits = []
        for (a, _, ap, am), (b, _, bp, bm) in itertools.combinations(parts, 2):
            if np.any(am.bounds[1] < bm.bounds[0]) or np.any(bm.bounds[1] < am.bounds[0]):
                continue
            volume = trimesh.boolean.intersection([am, bm], engine="manifold").volume
            if volume > PART_VOLUME_TOLERANCE:
                cartridge = any(part in CART_PARTS or part.startswith("column_keeper_L3S")
                                for part in (ap, bp))
                failed |= cartridge
                hits.append((cartridge, a, b, volume))
        print(f"{angle:4} deg: {sum(hit[0] for hit in hits)} cartridge collisions, "
              f"{sum(not hit[0] for hit in hits)} other contacts")
        for cartridge, a, b, volume in hits:
            print(f"  {'FAIL cartridge' if cartridge else 'contact'}  {a} / {b}: {volume:.3f} mm³")

    interface = pv.interface_checks(G, frames, p, "L3S")
    failed |= bool(interface["lug_sweep_hits"])
    print("Lug sweep:", interface["lug_sweep_hits"] or "PASS (clear)")
    keys_engaged = interface["engagement"] == ["cage_L3S/cage"] * 3
    print(f"{'PASS' if keys_engaged else 'FAIL'} swivel key pitch-point engagement: {interface['engagement']}")
    failed |= not keys_engaged

    # S is monotonic across the stroke, so the endpoints bound the screw head.
    s0 = lf.kin(0)["S"][1]
    end_displacements = [lf.kin(math.radians(angle))["S"][1] - s0 for angle in (90, -10)]
    head_r = drive.CLAMP_HEAD_D / 2
    y_clear = p["WINDOW_W"] / 2 - abs(drive.CLAMP_SCREW_Y) - head_r
    z0, z1 = (drive.CLAMP_SCREW_Z + ds + r for ds, r in zip(end_displacements, (-head_r, head_r)))
    z_clear = p["WINDOW_H"] / 2 - max(p["Z_CPL"] - z0, z1 - p["Z_CPL"])
    for k in range(len(G.angles)):
        print(f"{'PASS' if min(y_clear, z_clear) > 0 else 'FAIL'} clamp window {k}: "
              f"{y_clear:.2f} mm lateral, {z_clear:.2f} mm vertical clearance")
    failed |= min(y_clear, z_clear) <= 0

    cage = G.tags["cage_L3S"][0][2].mesh
    installed = [cage]
    pose = scene(G, p, 0, show_palm=False, screws=False)
    for k, a in enumerate(G.angles):
        # Install from the top tier downward, with the cranks and pushers out.
        # Sweep from the seated pose outward, reversing these steps to install.
        servo = next(body.mesh for _, part, body in G.tags[f"drive_L3S_{k}"] if part == "servo_STS3215")
        station = pv.T_station(a, p["BASE_R"])
        path = [(0, 0, 0), (0, -4, 0), (0, -4, -4), (52, -4, -4)]
        peak = 0.0
        for start, end in zip(path, path[1:]):
            steps = math.ceil(math.dist(start, end) * 2)
            for offset in np.linspace(start, end, steps + 1):
                mesh = servo.copy()
                mesh.apply_translation(offset)
                mesh.apply_transform(station)
                for fixed in installed:
                    if np.any(mesh.bounds[1] < fixed.bounds[0]) or np.any(fixed.bounds[1] < mesh.bounds[0]):
                        continue
                    peak = max(peak, trimesh.boolean.intersection([mesh, fixed], engine="manifold").volume)
        mounted = servo.copy()
        mounted.apply_transform(station)
        installed.append(mounted)
        pass_entry = peak <= PART_VOLUME_TOLERANCE
        failed |= not pass_entry
        print(f"{'PASS' if pass_entry else 'FAIL'} servo {k} insertion: {peak:.3f} mm³ peak overlap")

    cranks = [m for _, _, part, m in pose if part == "crank_L3S"]
    for k, a in enumerate(G.angles):
        # The one-piece pusher enters radially with its drive straight and
        # before the keepers are fitted.
        entry = pv.T_station(a, p["BASE_R"])
        pusher = next(body.mesh for _, part, body in G.tags[f"drive_L3S_{k}"] if part == "pusher_L3S")
        peak_overlap = 0.0
        for offset in range(0, 25):
            mesh = pusher.copy()
            mesh.apply_translation([offset, 0, 0])
            mesh.apply_transform(entry)
            for fixed in installed + cranks:
                if np.any(mesh.bounds[1] < fixed.bounds[0]) or np.any(fixed.bounds[1] < mesh.bounds[0]):
                    continue
                peak_overlap = max(peak_overlap, trimesh.boolean.intersection([mesh, fixed], engine="manifold").volume)
        pass_entry = peak_overlap <= PART_VOLUME_TOLERANCE
        failed |= not pass_entry
        print(f"{'PASS' if pass_entry else 'FAIL'} pusher {k} radial insertion: {peak_overlap:.3f} mm³ peak overlap")
    components = cage.split(only_watertight=False)
    print(f"{'PASS' if len(components) == 1 else 'FAIL'} cage connectivity: {len(components)} shells")
    failed |= len(components) != 1
    for k in range(len(G.angles)):
        for kind, part, body in G.tags[f"drive_L3S_{k}"]:
            if kind == "module":
                continue
            mesh = body.mesh
            if not mesh.is_watertight or len(mesh.split(only_watertight=False)) != 1:
                print(f"FAIL print mesh: station {k} {part} is open or disconnected")
                failed = True
    return not failed


def flat_mesh(mesh, transform, expected_shells=1):
    mesh = mesh.copy()
    mesh.apply_transform(transform)
    mesh.apply_translation(-mesh.bounds[0])
    # Use the 3MF writer’s coordinate precision for the STL as well. Remove
    # faces collapsed by rounding so that both formats preserve the topology.
    mesh.vertices = np.round(mesh.vertices, 4)
    mesh.merge_vertices(digits_vertex=4)
    mesh.update_faces(mesh.nondegenerate_faces())
    mesh.update_faces(mesh.unique_faces())
    mesh.remove_unreferenced_vertices()
    if not mesh.is_watertight or len(mesh.split(only_watertight=False)) != expected_shells:
        raise ValueError(f"Expected {expected_shells} closed print shells after rounding")
    return mesh


def write_plate(output, name, meshes):
    """Pack on the bed with an 8 mm gap, including space for brim and supports."""
    gap, bed = 8, 256
    placed, x, y, row_height = [], gap, gap, 0.0
    for part, mesh in meshes:
        w, d, _ = mesh.extents
        if x + w > bed - gap:
            x, y, row_height = gap, y + row_height + gap, 0
        if x + w > bed - gap or y + d > bed - gap:
            raise ValueError(f"{part} exceeds plate {name}")
        mesh = mesh.copy()
        mesh.apply_translation([x, y, 0])
        placed.append((part, mesh))
        x += w + gap
        row_height = max(row_height, d)
    write_3mf(output / f"{name}.3mf", placed)


def export(G, p):
    output = HERE / "out" / "print" / "L3S"
    output.mkdir(parents=True, exist_ok=True)
    identity = np.eye(4)
    face_down = trimesh.transformations.rotation_matrix(math.pi, [1, 0, 0])
    flat = trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0])
    for name, transform in (("cage_L3S", identity), ("palm", face_down), ("mount", identity)):
        mesh = flat_mesh(G.tags[name][0][2].mesh, transform)
        mesh.export(output / f"{name}.stl")
        write_plate(output, name, [(name, mesh)])

    home = {part: mesh for _, _, part, mesh in fingers.pose(G, 0)}
    rigid = {
        "base_L": flat_mesh(home["base_L"], identity),
        "swivel_gear": flat_mesh(home["swivel_gear"], identity),
        "prox_L": flat_mesh(home["prox_L"], DORSAL_DOWN),
        "dist_L": flat_mesh(home["dist_L"], DORSAL_DOWN),
        "coupler_L": flat_mesh(home["coupler_L"], flat),
        "driver_L": flat_mesh(trimesh.util.concatenate([home["slider_L"], home["drivelink_L"]]),
                              DORSAL_DOWN, expected_shells=2),
    }
    pads = {name: flat_mesh(home[name], DORSAL_DOWN) for name in ("prox_pad_L", "dist_pad_L")}
    for name, mesh in itertools.chain(rigid.items(), pads.items()):
        mesh.export(output / f"{name}.stl")
    moving = []
    for k in range(3):
        for kind, part, body in G.tags[f"drive_L3S_{k}"]:
            if kind == "module":
                continue
            name = f"{part}_{k}"
            mesh = flat_mesh(body.mesh, identity)
            mesh.export(output / f"{name}.stl")
            moving.append((name, mesh))
    write_plate(output, "L3S_moving_parts", moving)
    write_plate(output, "L3S_linkage_fingers", [(f"{name}_{k}", m) for k in range(3) for name, m in rigid.items()])
    write_plate(output, "L3S_pads_TPU", [(f"{name}_{k}", m) for k in range(3) for name, m in pads.items()])

    cam = ((0, 0, -0.045), 0.51, 135, -11)
    close = [part for part in scene(G, p, 0, show_palm=False)
             if part[0].startswith("drive0/") or part[0] in ("finger0/base_L", "finger0/slider_L", "finger0/steel_rod_L")]
    # The legacy checks may also be rendering into preview.OUT.
    previous = pv.OUT
    with TemporaryDirectory(dir=HERE / "out") as scratch:
        try:
            pv.OUT = scratch
            pv.render([
                ("Straight fingers", scene(G, p, 0, show_palm=False), cam),
                ("Closing at 12° proximal", scene(G, p, 12, show_palm=False), cam),
                ("Drive at finger 0", close, ((0, 0.026, -0.030), 0.16, 315, -8)),
            ], HERE / "figures" / "cartridge_L3S.png", "extraHand L3S with FEETECH STS3215 servos", ncols=3)
        finally:
            pv.OUT = previous


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--export", action="store_true", help="write STL, 3MF and render files after checks")
    args = parser.parse_args()
    G, frames, p = pv.build()
    passed = check(G, frames, p)
    if args.export:
        if not passed:
            parser.exit(1, "L3S exports skipped because the CAD checks failed.\n")
        export(G, p)
    return int(not passed)


if __name__ == "__main__":
    raise SystemExit(main())

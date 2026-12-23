"""Print and check the enclosed, field-serviceable L3S shell."""
from pathlib import Path

import numpy as np
import trimesh

import l3s_check as baseline
import preview as pv
from export_print import write_3mf
import extrahand_cartridge_L3S as drive

OUT = Path(__file__).resolve().parent / "out" / "print" / "L3S_Service"
ENGINE = "manifold"
FASTENER_D = 3.4


def box(bounds):
    low, high = np.array(bounds)
    return trimesh.creation.box(bounds=[low, high])


def cylinder(d, lo, hi, xy=(0, 0)):
    solid = trimesh.creation.cylinder(radius=d / 2, height=hi - lo, sections=72)
    solid.apply_translation([*xy, (lo + hi) / 2])
    return solid


def radial_hole(d, x0, x1, y, z):
    return baseline.cylinder("x", ((x0 + x1) / 2, y, z), d, x1 - x0)


def place(mesh, angle, radius):
    result = mesh.copy()
    result.apply_transform(pv.T_station(angle, radius))
    return result


def union(meshes):
    return trimesh.boolean.union(meshes, engine=ENGINE)


def cut(body, cutters):
    return trimesh.boolean.difference([body, *cutters], engine=ENGINE)


def overlap(a, b):
    if np.any(a.bounds[1] < b.bounds[0]) or np.any(b.bounds[1] < a.bounds[0]):
        return 0.0
    return max(0.0, trimesh.boolean.intersection([a, b], engine=ENGINE).volume)


def shell_access(G, p):
    """One hatch per servo, three tool covers, and a replaceable cable entry."""
    main = G.tags["palm"][0][2].mesh.copy()
    radius = p["PALM_D"] / 2
    station = p["BASE_R"]
    floor = p["Z_FLOOR"]
    standoff = radius + 0.22
    angle_ports = 270.0
    motor_y = (-18.4, 10.5)
    covers, holes = {}, []
    metal_clearances = []

    def cover(name, angle, width, height, screws):
        y0, y1 = width
        z0, z1 = height
        skirt = cut(cylinder(2 * (standoff + 2.15), z0, z1),
                    [cylinder(2 * standoff, z0 - 0.1, z1 + 0.1)])
        block = place(box([[-6, y0, z0 - 0.1], [18, y1, z1 + 0.1]]), angle, station)
        skirt = trimesh.boolean.intersection([skirt, block], engine=ENGINE)
        bores = [place(radial_hole(FASTENER_D, -5, 17, y, z), angle, station) for y, z in screws]
        covers[name] = cut(skirt, bores)
        holes.extend(bores)
        # Allow a washer and M3 nut behind each shell screw.
        for y, z in screws:
            r_at_y = (max(0, (radius - p["SHELL_T"])**2 - y*y))**0.5
            seat_x = r_at_y - station
            hardware = radial_hole(6.0, seat_x - 2.6, seat_x + 0.10, y, z)
            metal_clearances.append((name + "_nut", place(hardware, angle, station)))

    for k, (angle, level) in enumerate(zip(G.angles, drive.LEVELS)):
        y0, y1 = motor_y
        lo = level - drive.LONG_END - 5.0
        hi = level + drive.SHORT_END + 0.9
        aperture = box([[-5, y0, lo], [16, y1, hi]])
        holes.append(place(aperture, angle, station))
        screws = [(y, z) for y in (y0 - 3.6, y1 + 3.6) for z in (lo + 8.5, hi - 8.5)]
        cover(f"motor_hatch_{k + 1}", angle, (y0 - 7.4, y1 + 7.4), (lo - 2.2, hi + 2.2), screws)

        z = p["Z_CPL"]
        half_w, half_h = p["WINDOW_W"] / 2, p["WINDOW_H"] / 2
        cover(f"rod_access_cover_{k + 1}", angle, (-half_w - 6.4, half_w + 6.4),
              (z - half_h - 1.35, z + half_h + 1.35), [(-half_w - 3.5, z), (half_w + 3.5, z)])

    port_z = floor + 17.0
    # A raised boot keeps the insert and screw ends outside the crowded
    # bottom bay. Its removable plate takes a split grommet or a measured inlet.
    x0, x1 = radius - station - 2.2, radius - station + 5.1
    entry_width = 14.0
    entry_boot = box([[x0, -entry_width, port_z - 7.3],
                      [x1, entry_width, port_z + 7.3]])
    pocket = box([[-4, -6.35, port_z - 4.0], [x1 + 0.2, 6.35, port_z + 4.0]])
    holes.append(place(pocket, angle_ports, station))
    base_plate = box([[x1 + 0.12, -entry_width, port_z - 7.3],
                      [x1 + 2.75, entry_width, port_z + 7.3]])
    entry_bores = [radial_hole(FASTENER_D, x1 - 0.1, x1 + 3, y, port_z)
                   for y in (-10, 10)]
    entry_bores.append(radial_hole(8.0, x1 - 0.1, x1 + 3, 0, port_z))
    covers["cable_entry_cover"] = place(cut(base_plate, entry_bores), angle_ports, station)
    holes.extend(place(radial_hole(4.1, x1 - 4.1, x1 + 0.2, y, port_z), angle_ports, station)
                 for y in (-10, 10))
    # Parallel ribs use the lug swept clearance between the flexion stations.
    # They end below the coupler interface and above the cable entry.
    ribs = []
    for side in (-1, 1):
        y = sorted([side * 3.2, side * 4.2])
        ribs.append(place(box([[1.6, y[0], floor + 23], [radius - station - 0.45, y[1], -30]]),
                          angle_ports, station))
    # Periodic stops provide tie points while leaving the raceway centre open.
    for z in (floor + 35, floor + 70, floor + 105, -48):
        tabs = []
        for side in (-1, 1):
            y = sorted([side * 3.3, side * 4.3])
            tab = box([[0.7, y[0], z - 2], [2.4, y[1], z + 2]])
            tabs.append(place(tab, angle_ports, station))
        ribs.extend(tabs)

    shell = cut(union([main, place(entry_boot, angle_ports, station), *ribs]), holes)
    return shell, covers, metal_clearances


def validate(G, p, shell, covers, bolts):
    threshold = 0.08
    failed = False
    for d in (-10, 0, 30, 60, 90):
        items = baseline.scene(G, p, d)
        # Finger/palm contact in the closed empty hand is expected and unchanged.
        trial = [(name, mesh) for name, _, part, mesh in items
                 if name.startswith(("drive", "cage")) or part == "steel_rod_L"]
        worst = []
        for name, mesh in trial:
            for cover_name, cover in [("shell", shell), *covers.items(), *bolts]:
                value = overlap(mesh, cover)
                if value > threshold:
                    worst.append((name, cover_name, round(value, 3)))
        failed |= bool(worst)
        print(f"{d:4}° working clearance: {'PASS' if not worst else worst}")

    for k, angle in enumerate(G.angles):
        servo = next(b.mesh for _, part, b in G.tags[f"drive_L3S_{k}"] if part == "servo_STS3215")
        cage = G.tags["cage_L3S"][0][2].mesh
        # This is the validated L3S ingress procedure, now through the open hatch.
        # Remove the crank and free the drive as described in the original build.
        path = [(0, 0, 0), (0, -4, 0), (0, -4, -4), (61, -4, -4)]
        stationary = [shell, cage, *(mesh for name, mesh in covers.items() if name != f"motor_hatch_{k + 1}")]
        worst = 0.0
        for a, b in zip(path, path[1:]):
            for delta in np.linspace(a, b, int(np.linalg.norm(np.subtract(a, b))) * 2 + 1):
                m = servo.copy()
                m.apply_translation(delta)
                m = place(m, angle, p["BASE_R"])
                worst = max(worst, *(overlap(m, item) for item in stationary))
        failed |= worst > threshold
        print(f"Motor {k + 1} ingress through hatch: {'PASS' if worst <= threshold else 'FAIL'} ({worst:.3f} mm³)")

    for name, mesh in [("service_palm", shell), *covers.items()]:
        valid = mesh.is_watertight and len(mesh.split(only_watertight=False)) == 1
        failed |= not valid
        print(f"{name}: {'PASS' if valid else 'FAIL'} mesh integrity")
    if failed:
        raise RuntimeError("L3S service shell did not pass the nominal assembly checks")


def main():
    G, _, p = pv.build()
    shell, covers, bolts = shell_access(G, p)
    validate(G, p, shell, covers, bolts)
    OUT.mkdir(parents=True, exist_ok=True)
    face_down = trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0])
    palm = baseline.flat_mesh(shell, face_down)
    palm.export(OUT / "service_palm.stl")
    baseline.write_plate(OUT, "service_palm", [("service_palm", palm)])
    laid_out = []
    for name, mesh in covers.items():
        angle = (G.angles[int(name.rsplit("_", 1)[1]) - 1] if name != "cable_entry_cover" else 270.0)
        clock = trimesh.transformations.rotation_matrix(np.deg2rad(-angle), [0, 0, 1])
        outward_down = trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0])
        orient = outward_down @ clock if name == "cable_entry_cover" else np.eye(4)
        printable = baseline.flat_mesh(mesh, orient)
        printable.export(OUT / f"{name}.stl")
        laid_out.append((name, printable))
    baseline.write_plate(OUT, "service_hatches", laid_out)
    scene = trimesh.Scene()
    shell.visual.face_colors = [83, 155, 184, 120]
    scene.add_geometry(shell, node_name="palm_and_cable_ribs")
    for name, mesh in covers.items():
        mesh.visual.face_colors = [40, 76, 95, 255]
        scene.add_geometry(mesh, node_name=name)
    for name, _, _, mesh in baseline.scene(G, p, 0, show_palm=False):
        scene.add_geometry(mesh, node_name=name)
    scene.export(OUT / "L3S_Service_assembly.glb")


if __name__ == "__main__":
    main()

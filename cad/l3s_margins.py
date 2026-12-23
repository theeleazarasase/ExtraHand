"""Quasi-static L3S acceptance checks from the four-bar and scotch-yoke geometry."""
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parent / "fusion" / "ExtraHandFusion"))
import extrahand_cartridge_L3S as drive
from extrahand_linkfinger import LF, kin

PROX_TORQUE = 0.35  # N m at the proximal joint
DIST_TORQUE = 0.65 * PROX_TORQUE
SWING_TIME = 0.32


def shear(force, diameter, planes=1):
    return force / (planes * math.pi * diameter**2 / 4)


def measures():
    step = 0.25
    angles = [-10 + step * i for i in range(401)]
    home = kin(0)["S"][1]
    crank_angles, crank_torques, rod_forces, drive_forces, coupler_forces = [], [], [], [], []
    delta = 1e-5
    for angle in angles:
        th = math.radians(angle)
        pose = kin(th)
        before, after = kin(th - delta), kin(th + delta)
        ds = (after["S"][1] - before["S"][1]) / (2 * delta)
        dq = (after["q2"] - before["q2"]) / (2 * delta)
        phi = drive.phi_of(pose["S"][1] - home)

        # Virtual work, with mm converted to m for the slider derivative.
        force = abs((PROX_TORQUE + DIST_TORQUE * dq) * 1000 / ds)
        crank_angles.append(math.degrees(phi))
        crank_torques.append(force * drive.CRANK_R * math.cos(phi) / 1000)
        rod_forces.append(force)

        # Resolve the axial drive-link force into the vertical slider force.
        drive_forces.append(force * LF["L_DRIVE"] / abs(pose["K"][1] - pose["S"][1]))
        # Distal torque divided by the perpendicular coupler moment arm.
        bx, bz = pose["B0"]
        dx, dz = pose["D"]
        px, pz = pose["P2"]
        arm = abs((dx - px) * (bz - dz) - (dz - pz) * (bx - dx)) / pose["L"]
        coupler_forces.append(DIST_TORQUE * 1000 / arm)

    span = round(20 / step)
    fastest = max(abs(a - b) for a, b in zip(crank_angles, crank_angles[span:]))
    mean = lambda samples: (sum(samples) - (samples[0] + samples[-1]) / 2) / (len(samples) - 1)
    return {
        "torque": max(crank_torques), "torque_mean": mean(crank_torques),
        "speed": 2 * fastest / SWING_TIME,
        "rod": max(rod_forces), "rod_mean": mean(rod_forces),
        "rod_stress": shear(max(rod_forces), LF["ROD_D"]),
        "B0": shear(max(coupler_forces), LF["PIN"]),
        "D": shear(max(coupler_forces), LF["PIN"]),
        "K": max(drive_forces) / 5.03,  # M3 tensile-stress area, conservative for transverse shear
        "S": shear(max(drive_forces), LF["SPIN"], planes=2),
        "crank_pin": shear(max(rod_forces), drive.CRANK_PIN),
        "current": len(drive.LEVELS) * drive.STALL_CURRENT,
        "crank_range": (min(crank_angles), max(crank_angles)),
    }


def main():
    m = measures()
    checks = [
        ("Peak crank torque", m["torque"], 0.4 * drive.STALL_TORQUE, "N m"),
        ("Peak crank speed", m["speed"], 0.5 * drive.NO_LOAD_SPEED, "deg/s"),
        ("Rod axial stress", m["rod_stress"], 70, "MPa"),
        ("Printed B0 pin shear", m["B0"], 15, "MPa"),
        ("Printed D pin shear", m["D"], 15, "MPa"),
        ("Printed S pin shear (double shear)", m["S"], 15, "MPa"),
        ("Printed crank pin shear", m["crank_pin"], 15, "MPa"),
        ("Steel K screw shear", m["K"], 100, "MPa"),
        ("Combined stall current", m["current"], 10, "A"),
    ]
    for name, value, limit, unit in checks:
        print(f"{'PASS' if value <= limit else 'FAIL'}  {name}: {value:.3f} {unit} (limit {limit:g} {unit})")
    print(f"Mean crank torque: {m['torque_mean']:.3f} N m")
    print(f"Rod force: {m['rod']:.2f} N peak, {m['rod_mean']:.2f} N stroke mean")
    print(f"Crank range: {m['crank_range'][0]:.2f} to {m['crank_range'][1]:.2f} deg")
    return int(any(value > limit for _, value, limit, _ in checks))


if __name__ == "__main__":
    sys.exit(main())

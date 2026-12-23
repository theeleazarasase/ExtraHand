"""
extraHand — the parameter SEED for the Fusion master model (the same role arm_params.py plays for the arm).

Fusion (cad/fusion/ExtraHandFusion) is the source of truth for geometry. This file only seeds a NEW Fusion design:
  python export_fusion_defaults.py  ->  fusion/ExtraHandFusion/extrahand_defaults.json
Once a design exists, edit values in Fusion (Modify > Change Parameters) and re-run the script.

Hand frame (all mm): origin at the palm-face centre, +z = palm normal (fingers point +z, the mount is at -z),
so the hand bolts onto the arm's tool flange as is and hangs palm-down when the arm points down.
Station frame (fingers and drives): origin on a finger's swivel axis at the palm face, +x radially outward,
+y tangential, +z palm normal. Kinematics match the MuJoCo model sim/extrahand.py
(BASE_R 35, PIN_H 12, links 45/35, swivel +/-40 deg, tendon moment-arm ratio 0.65).

Values marked VERIFY are taken from memory or estimated and must be checked against the part before printing.
"""
import math, re

# (name, expression, unit, comment) — expressions may use earlier names; unit "" = unitless, "deg" = angle
PARAMS = [
    # ── layout ──
    ("PALM_D",      "86 mm",   "mm", "palm diameter (with swivel axes at r = 35 the gear hubs and fingers need 86)"),
    ("BASE_R",      "35 mm",   "mm", "swivel-axis radius (station ring); 35 leaves 1 mm between straight fingers and a 54 mm ball"),
    ("N_STATIONS",  "12",      "",   "indexed finger stations on the ring (every 30 deg): radial 90/210/330 or opposed layouts"),
    ("PLATE_T",     "6 mm",    "mm", "palm face plate; holds the swivel bearings"),
    ("SHELL_T",     "2.5 mm",  "mm", "palm housing wall"),
    ("CLEAR",       "0.3 mm",  "mm", "printed running / fit clearance"),
    # ── finger ──
    ("PIN_H",       "12 mm",   "mm", "flexion pin above the palm face"),
    ("L_PROX",      "45 mm",   "mm", "proximal link, pin to pin"),
    ("L_DIST",      "35 mm",   "mm", "distal link, pin to tip"),
    ("LINK_W",      "14 mm",   "mm", "link width along the pin"),
    ("LINK_T",      "14 mm",   "mm", "link thickness incl. pad (MuJoCo capsule Ø14)"),
    ("PAD_T",       "2 mm",    "mm", "cast silicone pad on the palmar (-x) face"),
    ("TONGUE_W",    "6 mm",    "mm", "knuckle tongue width (between clevis forks)"),
    ("FORK_EXT",    "7 mm",    "mm", "clevis fork reach past a pin"),
    ("PIN_D",       "3 mm",    "mm", "joint pin: M3 x 16 socket-head screw + M3 nut (no drilling: holes are sized to use as printed)"),
    ("PIN_RUN",     "3.5 mm",  "mm", "running hole in each tongue: the joint turns on the screw"),
    ("PIN_CLR",     "3.3 mm",  "mm", "clearance hole in the forks (screw head on the +y fork, nut on the -y fork)"),
    ("NUT_AF",      "5.7 mm",  "mm", "M3 nut pocket across flats (nut 5.5 + 0.2)"),
    ("NUT_T",       "2 mm",    "mm", "nut pocket depth in a finger fork (the 2.4 mm nut stands 0.4 proud; the fork keeps 1.7 mm)"),
    ("TENDON_D",    "1.5 mm",  "mm", "tendon channel for 0.5 mm braided PE"),
    ("ARM_PROX",    "4 mm",    "mm", "tendon moment arm at the proximal pin (palmar offset)"),
    ("R_RATIO",     "0.65",    "",   "distal / proximal tendon moment-arm ratio (same as the sim)"),
    ("ARM_DIST",    "ARM_PROX * R_RATIO", "mm", "tendon moment arm at the distal pin"),
    # ── swivel ──
    ("SHAFT_D",     "5 mm",    "mm", "swivel shaft (hollow, tendon inside)"),
    ("BRG_OD",      "10 mm",   "mm", "MR105ZZ bearing 5x10x4 (VERIFY stock)"),
    ("BRG_W",       "4 mm",    "mm", "bearing width"),
    ("GEAR_MOD",    "0.5 mm",  "mm", "spur gear module"),
    ("GEAR_Z",      "30",      "",   "teeth, finger gear and servo pinion (1:1)"),
    ("GEAR_W",      "4 mm",    "mm", "gear face width"),
    ("SECTOR_DEG",  "70 deg",  "deg", "finger gear is a sector, teeth +/- this about the inward direction (swivel 40 + mesh)"),
    ("HUB_D",       "9 mm",    "mm", "finger gear hub"),
    ("GEAR_L",      "6 mm",    "mm", "gear layer under the palm plate"),
    # ── motors (Dynamixel XL330-M288-T) ──
    ("SERVO_W",     "20 mm",   "mm", "XL330 width (radial in the bay)"),
    ("SERVO_D",     "26 mm",   "mm", "XL330 depth (tangential in the bay)"),
    ("SERVO_H",     "34 mm",   "mm", "XL330 height (along the horn axis)"),
    ("HORN_END",    "10 mm",   "mm", "horn axis to the near end of the body, along D (VERIFY against the Robotis drawing)"),
    ("SPOOL_D",     "10 mm",   "mm", "tendon spool on the flexion servo horn"),
    ("SPOOL_W",     "8 mm",    "mm", "spool height"),
    ("SPOOL_L",     "14 mm",   "mm", "spool layer between the two servo tiers"),
    ("IDLER_D",     "6 mm",    "mm", "idler that turns the tendon from vertical to horizontal"),
    ("FLOOR_T",     "4 mm",    "mm", "cartridge floor"),
    # ── mount (ISO 9409-1-50-4-M6, the arm's tool flange) ──
    ("MOUNT_D",     "PALM_D",  "mm", "mount plate Ø: the full palm Ø, so the clamp screws at IF_R sit outside the arm flange (Ø63)"),
    ("MOUNT_T",     "8 mm",    "mm", "mount plate thickness"),
    ("MOUNT_PCD",   "50 mm",   "mm", "M6 bolt circle"),
    ("SPIGOT_D",    "31.5 mm", "mm", "centring spigot into the flange recess (minus fit clearance in CAD)"),
    ("SPIGOT_H",    "5 mm",    "mm", "spigot height (flange recess is 6 mm)"),
    # ── joint ranges ──
    ("SWIVEL_RANGE", "40 deg", "deg", "swivel +/-"),
    ("PROX_MIN",    "-17 deg", "deg", "proximal hard stop (printed tab on the prox tongue lands on the base bridge); the band holds the finger on it at rest = the sim's spring rest, -0.3 rad"),
    ("FLEX_MAX",    "92 deg",  "deg", "proximal / distal flexion limit"),
    # ── elastic return: an O-ring per joint over dorsal anchor bars (replaces torsion springs) ──
    ("BAND_X",      "LINK_T / 2 + 4 mm", "mm", "outer face of the dorsal anchor bars (band moment arm about 9.5 mm)"),
    ("BAND_Y",      "4.5 mm",  "mm", "anchor side plates reach +/- this; the band runs between them"),
    ("STOP_X",      "5 mm",    "mm", "outer edge of the stop tabs on the prox and dist tongues"),
    # ── derived heights (live expressions) ──
    ("Z_S_TOP",     "-(PLATE_T + GEAR_L)",          "mm", "swivel-servo horn face (tier S top)"),
    ("Z_S_BOT",     "Z_S_TOP - SERVO_H",            "mm", "tier S bottom"),
    ("Z_P_TOP",     "Z_S_BOT - SPOOL_L",            "mm", "flexion-servo horn face (tier P top)"),
    ("Z_P_BOT",     "Z_P_TOP - SERVO_H",            "mm", "tier P bottom"),
    ("Z_FLOOR",     "Z_P_BOT - FLOOR_T - 90 mm",    "mm", "underside of the shared cartridge floor (includes L3S depth)"),
    ("R_HORN",      "BASE_R - GEAR_MOD * GEAR_Z",   "mm", "servo horn radius (gear centre distance)"),
    # ── cartridge interface: identical for A6 / A4 / A3 / A1 (see README "Cartridges") ──
    ("Z_IF",        "Z_S_TOP",                       "mm", "top of the interface plate (the cartridge's top plate); the gear layer is above it"),
    ("IF_T",        "3 mm",    "mm", "interface plate thickness"),
    ("IF_R",        "37 mm",   "mm", "radius of the 3 clamp screws (M3, from below at finger angle + 60), the 2 dowels and the orientation pin"),
    ("LUG_H",       "6 mm",    "mm", "palm clamp lug height above the cartridge floor; it holds the M3 insert"),
    ("LUG_W",       "10 mm",   "mm", "palm clamp lug width (tangential); holds a slide-in M3 nut"),
    ("SCREW_D",     "3 mm",    "mm", "clamp screws M3: mount -> cartridge floor -> palm lug"),
    ("NUT_T_LUG",   "2.6 mm",  "mm", "M3 nut pocket height in a palm lug (nut slides in from the inner face)"),
    ("DOWEL_D",     "3 mm",    "mm", "2 printed Ø3 locating pegs under the palm plate; they locate the interface plate (sets the gear mesh)"),
    ("COUPLER_D",   "5 mm",    "mm", "tendon coupler: keyhole clip on the cartridge leader; the palm tendon ends in a crimp bead that hooks into it"),
    ("COUPLER_L",   "8 mm",    "mm", "coupler length"),
    ("Z_CPL",       "Z_IF - IF_T - 7 mm",            "mm", "coupler centre (fingers open, tendons just taut); reached through the palm windows"),
    ("WINDOW_W",    "12 mm",   "mm", "palm shell window at each finger, for hooking / unhooking the coupler"),
    ("WINDOW_H",    "14 mm",   "mm", "window height, centred on Z_CPL"),
    ("RATCHET_D",   "14 mm",   "mm", "ratchet hub under each spool drum (face ratchet, RATCHET_N teeth; the drum clicks round to take up slack)"),
    ("RATCHET_T",   "2 mm",    "mm", "ratchet hub thickness (the drum above it is SPOOL_W - RATCHET_T)"),
    ("RATCHET_N",   "36",      "",   "ratchet teeth: 10 deg = 0.87 mm of tendon on the Ø10 drum per click"),
    # ── A4: one servo turns all three swivels through a ring gear ──
    ("RING_Z",      "110",     "",   "ring teeth on the finger side = 2 (BASE_R - GEAR_MOD GEAR_Z / 2) / GEAR_MOD; it meshes each sector where the A6 pinion would"),
    ("RING_Z2",     "60",      "",   "ring teeth on the drive side (a second gear on the same part, one layer down)"),
    ("RING_PIN_Z",  "20",      "",   "A4 servo pinion; swivel = (RING_PIN_Z / RING_Z2) (RING_Z / GEAR_Z) servo = 1.22 x servo"),
    ("R_RING_PIN",  "GEAR_MOD * (RING_Z2 + RING_PIN_Z) / 2", "mm", "A4 servo horn radius"),
    ("AXLE_D",      "3 mm",    "mm", "ring axle: an M3 x 10 screw from below, threading itself into the A4 centre boss; the ring turns on its shank"),
    # ── A1: one spool, three tendons through a whiffletree (yoke) ──
    ("YOKE_W",      "6 mm",    "mm", "yoke arm width"),
    ("YOKE_T",      "4 mm",    "mm", "yoke thickness"),
    ("Z_YOKE",      "Z_CPL - COUPLER_L / 2 - 6 mm",  "mm", "yoke top with the fingers open (it travels down ~11 mm to full curl)"),
]

CARTRIDGES = ("A6", "A4", "A3", "A1")    # actuation cartridges (sim/extrahand.py); all share the interface above

FINGER_ANG = (90.0, 210.0, 330.0)        # radial-3 layout, deg (same as the sim); stations k*30 deg

def values(params=PARAMS):
    """Evaluate the expressions in Python (mm / deg / unitless), the way Fusion does."""
    v = {}
    for name, expr, unit, _ in params:
        e = re.sub(r"\b(mm|deg)\b", "", expr)
        v[name] = float(eval(e, {"__builtins__": {}, "math": math}, dict(v)))
    return v

if __name__ == "__main__":
    for k, x in values().items(): print(f"{k:13} {x:9.3f}")

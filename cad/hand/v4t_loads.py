"""Hand checks of the V4T frame. Quasi-static, PETG printed solid enough to use E = 1800, G = 650 MPa. Not FEA."""
import math
F, H = 5.0, 80.0 + 0                      # N sideways at the pad, pad height above the palm
E, G = 1800., 650.; L = 53.0              # palm to floor
top = F * (H + L) / L; bot = F * H / L; print(f"sideways {F} N at one pad: palm blade takes {top:.1f} N, floor rail {bot:.1f} N")
T = F * 40.5; print(f"torque about the palm axis from two such pads: {2*T/1000:.2f} N m (motor cap in the simulations 0.44, STS3215 rated 0.98)")
J = math.pi * (12**4 - 4.3**4) / 32; r = .98e3 * 6 / J; k = G * J / 66; print(f"shaft at the full rated 0.98 N m: {r:.1f} MPa shear, twist {math.degrees(980/k):.2f} deg; at 0.44 N m {math.degrees(440/k):.2f} deg")
b, h = 14.8, 4.2; Lb = 34.; M = top * Lb; print(f"palm blade in plane: {6*M/(h*b*b):.1f} MPa, bends {top*Lb**3/(3*E*h*b**3/12):.3f} mm")
b, h = 25., 4.4; Mz = 588 * 1.0 + 9.81 * .15 * 60; print(f"cradle arm under a full 0.59 N m finger load plus weight: {6*Mz/(b*h*h):.1f} MPa")
f = 980 / (4 * 6.6); print(f"drive cross at 0.98 N m: {f:.0f} N per tooth, {f/(4.2*3.8):.1f} MPa in shear, {f/(4.0*4.2):.1f} MPa bearing")
tilt = .3 / 66; print(f"bearing span 66 mm; 0.02 mm play in each bearing moves a fingertip {.02*2/66*(66+H):.2f} mm")
m = dict(cartridges=4*150, frame=0); W = 9.81 * 1.1; M = W * 130; print(f"hand 1.1 kg held out sideways: {M/1000:.1f} N m at the arm flange, {M/(2*48):.0f} N per wrist screw")

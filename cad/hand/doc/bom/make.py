"""Builds extraHand_BOM.pdf (doc.html first). Prices as of December 22, 2026 unless a row says otherwise."""
import os, re
H = os.path.dirname(os.path.abspath(__file__)); V = os.path.dirname(os.path.dirname(H))
m = open(V + "/doc/make_doc.py").read(); src = open(os.path.expanduser("~/Downloads/Wonder_2.0_Robot/integration_dossier/pcb_guide/pages.py")).read()
CSS = re.search(r'CSS = """(.*?)"""', src, re.S).group(1) + re.search(r'CSS \+= """(.*?)"""', m, re.S).group(1) + "td a{color:#0a5ad6;text-decoration:none} tr.sum td{font-weight:700;border-top:1pt solid #8a94a6} table{break-inside:avoid}"
exec(m[m.index("def fig("):m.index("def diagram")])
A = lambda t, u: f'<a href="{u}">{t}</a>'
AZ = "https://www.amazon.com/dp/"; Z = lambda name, asin: A(f"{name} {asin}", AZ + asin)
NOW = [("MR63ZZ bearings, 10-pack (finger joints)", "2", 15.74, Z("Hilitand", "B07CLJCPWK")), ("MR83ZZ bearings, 10-pack (cranks and links)", "1", 7.99, Z("JIUWU", "B00ZHSR80U")),
 ("Dowel pin kit, 304 stainless, 200 pieces", "2", 19.98, "Juvielich, M2 to M5 assortment"), ("M2.5 button head screw and nut kit, 280 pieces", "1", 9.99, Z("binifiMux", "B09CPDVYB7")),
 ("M4x60 socket screws, 30-pack (center)", "1", 8.49, "BNUOK, 304 stainless"), ("Crank spacers, 3.1 x 5 x 2.5 mm, 10-pack", "1", None, Z("PATIKIL", "B0CQF89S1G"))]
L12 = [("STS3215 12 V servos, 2-pack", "1", 48.99, Z("FEETECH", "B0FMXVR77Y") + " *"), ("12 V 5 A supply with wiring terminal", "1", None, Z("", "B0G48KZQH1")), ("Rocker switches with leads, 10-pack", "1", None, Z("DAESENN", "B0GW7CYYJL")), ("Fuse holders with 5 A fuses, 5-pack", "1", None, Z("SIM&amp;NAT", "B0DT4NCD5V"))]
L4 = [("STS3215 12 V servos, one more 2-pack", "1", 48.99, Z("FEETECH", "B0FMXVR77Y") + " *"), ("6806-2RS bearings, 30x42x7 mm, 2-pack", "1", None, Z("uxcell", "B07TV2HVZ3")), ("6701-2RS bearings, 12x18x4 mm, 10-pack", "1", None, Z("uxcell", "B082PQ8DC2")), ("M4x70 socket screws, 30-pack", "1", 7.64, "BNUOK, same listing as the M4x60"), ("M3x14 socket screws, 20-pack", "1", None, Z("", "B0GFVTPJDV")), ("M3x16 countersunk screws, 80-pack", "1", None, Z("METALLIXITY", "B09Y5NQC54"))]
D = lambda x: "Check" if x is None else f"${x:,.2f}"; tot = lambda L: round(sum(x[2] or 0 for x in L), 2)
def buy(L, name=None):
    s = tbl(["Item", "Buy", "Cost", "Amazon listing"], [[a, q, D(c), l] for a, q, c, l in L])
    return s if not name else s.replace("</table>", f'<tr class="sum"><td>{name}</td><td></td><td>{D(tot(L))}</td><td></td></tr></table>')
h = f'<!doctype html><html><head><meta charset="utf-8"><title>extraHand bill of materials</title><link rel="stylesheet" href="https://cdn.jsdelivr.net/gh/aaaakshat/cm-web-fonts@latest/fonts.css"><style>{CSS}</style></head><body>'
h += f"""<span class="kick">extraHand &#183; Amazon bill of materials &#183; December 22, 2026</span><h1>What to buy</h1><p class="sub">One order for V2 and V3, then the extras for 12 V and V4T</p>
<h2>Buy now: V2 and V3</h2>{buy(NOW, "Total, plus the spacers")}
<p class="small">Before tax. Prices are from December 22, 2026. "Check" means the price still has to be confirmed on the listing.</p>
<h2>Buy later: 12 V</h2>{buy(L12)}
<h2>Buy later: V4T</h2>{buy(L4)}
<p class="small">* Approximate price; confirm it on the listing.</p>
<h2>Already on hand</h2>
{tbl(["Item", "Note"], [["7.4 V STS3215 servos, 12", "V2 needs three loose ones marked C001"], ["12 V STS3215 servos, 2", "With one 2-pack they make the four that V3 needs"], ["Servo cables", "One 15 cm cable per servo"], ["Waveshare servo boards, 4", "One runs any of the hands"], ["Bench supply, M3 screw kits, M4 nuts, PETG", ""], ["TPU", "The pads are designed for 95A"]])}
<div class="pg"></div><h2>Where each pin and screw goes</h2>
{tbl(["Size", "V2", "V3", "V4T", "Where", "From"], [["Dowel 3x16 mm", "9", "12", "12", "Finger joints", "Dowel kits"], ["Dowel 3x10 mm", "3", "4", "4", "Fingertip link", "Dowel kits"], ["Dowel 3x8 mm", "3", "4", "4", "Fingertip link", "Dowel kits"],
["M2.5x14 and nut", "6", "8", "8", "Finger halves", "M2.5 kit"], ["M2.5x6", "3", "4", "4", "Motor housings", "M2.5 kit. Never longer"], ["M2.5x12", "4", "4", "4", "Dock lid", "M2.5 kit"], ["M2.5x4 or x6", "4", "4", "4", "Servo board", "M2.5 kit"],
["M3x8", "3", "4", "4", "Cranks", "M3 kit. Never longer"], ["M3x6 and nut", "6", "8", "8", "Palm", "M3 kit"], ["M4x60 and nut", "1", "1", "", "Center", "BNUOK"], ["M4x70 and nut", "", "", "1", "Center", "BNUOK"],
["M3x20 and nut", "", "", "4", "Motor 5", "M3 kit"], ["M3x14 and nut", "", "", "4", "Floor to shell", "V4T list"], ["M3x16 countersunk", "", "", "4", "Tube to floor", "V4T list"]], (1, 2, 3))}
<h2>7.4 V or 12 V</h2><ul><li><b>7.4 V is enough to start.</b> The simulation caps each finger motor at 0.44 N&#183;m. The 7.4 V servo is rated for 0.49 N&#183;m, the 12 V one for 0.98 N&#183;m.</li>
<li><b>Never mix them on one supply.</b> 12 V will damage a 7.4 V servo.</li><li><b>Bench setting for 7.4 V:</b> 7.4 V with a 3 A limit, and a 23% torque limit on each servo.</li></ul>
<h2>Check when the parts arrive</h2><ul><li><b>Crank spacers.</b> Bevel the end that touches the bearing, so it presses only on the inner ring. At 2.5 mm they sit 0.1 mm over the drawing, inside the 0.25 mm side gap.</li><li><b>M2.5 button heads.</b> They are a close fit in the 4.8 mm recesses. Try one in the first print.</li><li><b>Servo mounting screws.</b> The holes are 2.3 mm. Try the screws packed with the servos first.</li><li><b>Screw lengths</b> come from the CAD and have not been tried in a print.</li></ul></body></html>"""
open(H + "/doc.html", "w").write(h); print("now", tot(NOW), "12V", tot(L12), "V4T", tot(L4))

"""Builds system_and_sim_architecture.html (two pages) for the owner's PDF."""
import sys
from pathlib import Path
out = Path(sys.argv[1])

STYLE = """
      <style>
        .t { font: 700 14.5px -apple-system, Helvetica, Arial, sans-serif; fill: #1f1f1d; text-anchor: middle; }
        .l { font: 12px -apple-system, Helvetica, Arial, sans-serif; fill: #3a3a37; text-anchor: middle; }
        .lab { font: italic 11.5px -apple-system, Helvetica, Arial, sans-serif; fill: #55554f; }
        .box { fill: #ffffff; stroke: #8f8f8a; stroke-width: 1.3; }
        .hbox { fill: #ecece8; stroke: #6f6f6a; stroke-width: 1.5; }
        .obox { fill: #fbf3df; stroke: #b59a5a; stroke-width: 1.3; }
        .solid { stroke: #4a4a46; stroke-width: 1.7; fill: none; }
      </style>"""
MARK = '<marker id="a" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0 0L10 5L0 10z" fill="#4a4a46"/></marker>'

def box(x, y, w, h, title, lines, cls="box"):
    cx = x + w / 2
    ty = y + h / 2 - (24 + 18 * (len(lines) - 1)) / 2 + 5
    s = [f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="9" class="{cls}"/>',
         f'<text x="{cx}" y="{ty}" class="t">{title}</text>']
    s += [f'<text x="{cx}" y="{ty + 22 + i * 18}" class="l">{l}</text>' for i, l in enumerate(lines)]
    return s

def arrow(d):
    return f'<path d="{d}" class="solid" marker-end="url(#a)"/>'

def lab(x, y, text, anchor="start"):
    return f'<text x="{x}" y="{y}" class="lab" text-anchor="{anchor}">{text}</text>'

# ---------- page 1: the system ----------
W, S = 150, 172
c = [60 + i * S for i in range(6)]            # 60 232 404 576 748 920
r1, r2, r3, H = 20, 200, 380, 110
p = []
p += box(c[0], r1, W, H, "Cell plan", ["Rack positions,", "slots, job list"])
p += box(c[1], r1, W, H, "Task controller", ["pick · lift · carry", "lower · release", "next tube"])
p += box(c[2], r1, W, H, "Motion planner", ["Paths, inverse", "kinematics"])
p += box(c[3], r1, W, H, "Arm control", ["Joint position servo,", "gravity compensation,", "gripper open / close"])
p += box(c[4], r1, W, H, "Robot", ["UR5e arm,", "Robotiq 2F-85", "gripper"], "hbox")
p += box(c[5], r1, W, H, "Racks and tubes", ["Six racks,", "15 and 50 mL", "Falcon tubes"], "hbox")
p += box(c[0], r2, c[1] + W - c[0], H, "Guard", ["Lets the task controller continue", "only on an allowed state"])
p += box(c[2], r2, W, H, "Recovery", ["skip · spare slot", "correct · regrasp", "slow down · re-seat", "call the operator"])
p += box(c[3], r2, W, H, "Operator", ["Called when the", "cell cannot recover", "safely"], "obox")
p += box(c[4], r2, W, H, "Robot signals", ["Finger gap,", "gripper force,", "joint efforts"])
p += box(c[5], r2, W, H, "Vision", ["Overhead depth camera:", "slot full or empty,", "cap position,", "rack offset"])
p += box(c[0], r3, c[1] + W - c[0], H, "Memory", ["Every check recorded,", "each record linked to the one before"])
p += box(c[2], r3, W, H, "Evidence fusion", ["Physical evidence first;", "the camera can stop", "a step, never approve one"])
p += box(c[3], r3, c[5] + W - c[3], H, "Eight checks", ["source · grasp · hold · destination", "lower · release · seated · gripper force"])
m1, b1, t2, b2, t3 = r1 + H / 2, r1 + H, r2, r2 + H, r3
m2, m3, g12 = r2 + H / 2, r3 + H / 2, (b1 + t2) / 2
for i in range(5):
    p.append(arrow(f"M{c[i] + W} {m1}H{c[i + 1] - 4}"))
p.append(lab((c[3] + W + c[4]) / 2, r1 - 7, "commands", "middle"))
p.append(arrow(f"M{c[4] + 75} {b1}V{t2 - 4}"))
p.append(arrow(f"M{c[5] + 75} {b1}V{t2 - 4}"))
p.append(lab(c[5] + 83, g12 + 4, "camera view"))
p.append(arrow(f"M{c[4] + 75} {b2}V{t3 - 4}"))
p.append(arrow(f"M{c[5] + 75} {b2}V{t3 - 4}"))
p.append(arrow(f"M{c[3]} {m3}H{c[2] + W + 4}"))
p.append(arrow(f"M{c[2]} {m3}H{c[1] + W + 4}"))
p.append(arrow(f"M{c[0] + 160} {t3}V{b2 + 4}"))
p.append(arrow(f"M{c[1] + W} {m2}H{c[2] - 4}"))
p.append(arrow(f"M{c[2] + W} {m2}H{c[3] - 4}"))
p.append(arrow(f"M{c[1] + 30} {t2}V{b1 + 4}"))
p.append(lab(c[1] + 22, g12 + 4, "continue / halt", "end"))
p.append(arrow(f"M{c[2] + 20} {t2}V{g12 + 8}H{c[1] + 115}V{b1 + 4}"))
p.append(lab(c[1] + 122, g12 - 2, "skip · spare slot", "start"))
p.append(arrow(f"M{c[2] + 105} {t2}V{b1 + 4}"))
p.append(lab(c[2] + 113, g12 - 10, "corrections", "start"))
svg1 = (f'<svg class="sys" viewBox="0 0 1130 510" xmlns="http://www.w3.org/2000/svg" role="img" '
        f'aria-label="System architecture of the tube pick-and-place robot"><defs>{MARK}{STYLE}</defs>\n    '
        + "\n    ".join(p) + "\n  </svg>")

# ---------- page 2: the simulation loop ----------
q = []
q += box(40, 20, 230, 120, "Test cases", ["Each case drawn at random:", "rack placement, tube play,", "fill, friction; injected failures"])
q += box(320, 20, 270, 120, "MuJoCo physics", ["The true state of the robot,", "racks and tubes,", "stepped every 1 ms"], "hbox")
q += box(690, 20, 230, 120, "Robot system", ["The system on page 1:", "it sees only its own sensors", "and sends commands"])
q += box(960, 20, 130, 120, "Scoring", ["Placement error,", "seated, neighbours,", "robot contact"], "obox")
q.append(arrow("M270 80H316"))
q.append(arrow("M590 62H686"))
q.append(lab(640, 54, "sensor readings", "middle"))
q.append(arrow("M690 98H594"))
q.append(lab(640, 116, "commands", "middle"))
q.append('<path d="M455 140V170H1025V144" class="solid" marker-end="url(#a)"/>')
q.append(lab(752, 186, "true positions go only to scoring, never to the robot system", "middle"))
svg2 = (f'<svg class="loop" viewBox="0 0 1130 200" xmlns="http://www.w3.org/2000/svg" role="img" '
        f'aria-label="Simulation loop"><defs>{MARK}{STYLE}</defs>\n    ' + "\n    ".join(q) + "\n  </svg>")

ROWS = [
    ("Robot", "Universal Robots UR5e, six joints, 850&nbsp;mm reach (UR datasheet). Base at the centre of the table. MuJoCo Menagerie model, unmodified."),
    ("Gripper", "Robotiq 2F-85 parallel gripper with 8&nbsp;mm pads, closing on the tube cap. MuJoCo Menagerie model, unmodified."),
    ("15&nbsp;mL tube", "17&nbsp;mm diameter, 120&nbsp;mm long (Corning). Cap 21&nbsp;mm across, 13&nbsp;mm high. Empty tube and cap 7&nbsp;g."),
    ("50&nbsp;mL tube", "30&nbsp;mm diameter, 115&nbsp;mm long (Corning). Cap 34&nbsp;mm across, 15&nbsp;mm high. Empty tube and cap 13&nbsp;g."),
    ("Fill levels", "Empty, half and full, assigned to slots in that repeating order. The liquid is modelled as water, 1&nbsp;g per mL."),
    ("Racks", "Six racks on the table: for each tube size a source, a destination and a spare rack. 15&nbsp;mL racks hold 4&nbsp;×&nbsp;6 tubes at 36&nbsp;mm pitch; 50&nbsp;mL racks hold 3&nbsp;×&nbsp;4 tubes at 50&nbsp;mm pitch. The pitch was sized for the gripper pads. The gripper closes along the rack diagonal, where neighbouring caps are √2 times the pitch apart, so the finger linkage clears them."),
    ("Starting load", "The two source racks are full, 36 tubes in total; the other four racks are empty."),
    ("Simulator", "MuJoCo 3.8.1 on CPU, 1&nbsp;ms timestep."),
]
rows = "\n      ".join(f'<tr><th scope="row">{a}</th><td>{b}</td></tr>' for a, b in ROWS)

html = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>System and simulation architecture</title>
<style>
  @page {{ size: A4 landscape; margin: 12mm 14mm; }}
  * {{ box-sizing: border-box; }}
  body {{ margin: 0; font-family: -apple-system, "Helvetica Neue", Helvetica, Arial, sans-serif; color: #222; }}
  .page {{ page-break-after: always; break-after: page; }}
  .page:last-child {{ page-break-after: auto; break-after: auto; }}
  h1 {{ font-size: 22pt; margin: 0 0 2mm; font-weight: 700; }}
  h2 {{ font-size: 12pt; margin: 4mm 0 1mm; font-weight: 700; }}
  .sub {{ font-size: 11pt; color: #555; margin: 0 0 3mm; }}
  svg.sys {{ height: 150mm; width: auto; max-width: 100%; display: block; margin: 3mm auto 0; }}
  svg.loop {{ height: 44mm; width: auto; max-width: 100%; display: block; margin: 0 auto 3mm; }}
  table {{ width: 100%; border-collapse: collapse; font-size: 9.8pt; line-height: 1.35; }}
  th, td {{ text-align: left; vertical-align: top; padding: 1.7mm 3mm; border-bottom: 0.3mm solid #d6d6d2; }}
  thead th {{ font-size: 8.5pt; text-transform: uppercase; letter-spacing: 0.06em; color: #666; border-bottom: 0.5mm solid #888; }}
  tbody th {{ width: 30mm; font-weight: 600; }}
  .foot {{ font-size: 8.5pt; color: #777; margin-top: 3mm; }}
</style>
</head>
<body>

<section class="page">
  <h1>System architecture</h1>
  <p class="sub">Pick-and-place of capped Falcon tubes between racks.</p>
  {svg1}
</section>

<section class="page">
  <h1>Simulation architecture</h1>
  <p class="sub">Everything here is simulation. The robot system runs inside a physics simulation; the test draws each case and scores it.</p>
  <h2>The simulation loop</h2>
  {svg2}
  <h2>Components of the test: robot, gripper, tubes, racks, simulator</h2>
  <table>
    <thead><tr><th scope="col">Part</th><th scope="col">In the model</th></tr></thead>
    <tbody>
      {rows}
    </tbody>
  </table>
  <p class="foot">Simulation study, December 2026.</p>
</section>

</body>
</html>
"""
out.write_text(html)

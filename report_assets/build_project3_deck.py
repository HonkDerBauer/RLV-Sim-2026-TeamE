# ruff: noqa: E501  (slide text is data; long lines are clearer than wrapped strings)
"""Build the Project 3 presentation (PowerPoint) from report_assets/ figures.

Content follows docs/project3_presentation.md. Needs python-pptx:
    pip install python-pptx
    python report_assets/build_project3_deck.py      ->  report_assets/project3_presentation.pptx
"""

from __future__ import annotations

from pathlib import Path

from PIL import Image
from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_CONNECTOR, MSO_SHAPE
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN
from pptx.oxml.ns import qn
from pptx.util import Inches, Pt

HERE = Path(__file__).resolve().parent
OUT = HERE / "project3_presentation.pptx"

NAVY = RGBColor(0x0F, 0x1B, 0x2D)
NAVY2 = RGBColor(0x1C, 0x2E, 0x4A)
FLAME = RGBColor(0xE8, 0x6A, 0x1C)
ICE = RGBColor(0xE9, 0xEF, 0xF6)
INK = RGBColor(0x1A, 0x22, 0x30)
MUTED = RGBColor(0x5B, 0x67, 0x78)
WHITE = RGBColor(0xFF, 0xFF, 0xFF)
GOOD = RGBColor(0x1E, 0x8C, 0x5A)
BAD = RGBColor(0xC0, 0x39, 0x2B)
LINE = RGBColor(0xC9, 0xD3, 0xDF)
HEAD = "Cambria"
BODY = "Calibri"

prs = Presentation()
prs.slide_width, prs.slide_height = Inches(13.333), Inches(7.5)
BLANK = prs.slide_layouts[6]
SW = 13.333


# ---------------------------------------------------------------- helpers
def _bg(slide, color):
    f = slide.background.fill
    f.solid()
    f.fore_color.rgb = color


def text(slide, x, y, w, h, runs, size=16, color=INK, font=BODY, bold=False, align=PP_ALIGN.LEFT,
         anchor=MSO_ANCHOR.TOP, italic=False):
    """runs: str, or list of paragraphs; a paragraph is str or list of (text, opts) tuples."""
    tb = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = tb.text_frame
    tf.word_wrap = True
    tf.vertical_anchor = anchor
    for side in ("margin_left", "margin_right", "margin_top", "margin_bottom"):
        setattr(tf, side, 0)
    paras = runs if isinstance(runs, list) else [runs]
    for i, para in enumerate(paras):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.alignment = align
        segs = para if isinstance(para, list) else [(para, {})]
        for seg, opt in segs:
            r = p.add_run()
            r.text = seg
            r.font.size = Pt(opt.get("size", size))
            r.font.bold = opt.get("bold", bold)
            r.font.italic = opt.get("italic", italic)
            r.font.name = opt.get("font", font)
            r.font.color.rgb = opt.get("color", color)
    return tb


def bullets(slide, x, y, w, h, items, size=16, color=INK, space=8):
    """items: str or (text-runs list) ; leading '-' = sub bullet."""
    tb = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = tb.text_frame
    tf.word_wrap = True
    for side in ("margin_left", "margin_right", "margin_top", "margin_bottom"):
        setattr(tf, side, 0)
    for i, it in enumerate(items):
        sub = isinstance(it, str) and it.startswith("-")
        segs = [(it.lstrip("- "), {})] if isinstance(it, str) else it
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.space_after = Pt(space)
        pPr = p._p.get_or_add_pPr()
        indent = 0.42 if sub else 0.22
        pPr.set("marL", str(int(Inches(indent))))
        pPr.set("indent", str(int(-Inches(0.22))))
        bu_clr = pPr.makeelement(qn("a:buClr"), {})
        clr = bu_clr.makeelement(qn("a:srgbClr"), {"val": "E86A1C"})
        bu_clr.append(clr)
        pPr.append(bu_clr)
        pPr.append(pPr.makeelement(qn("a:buFont"), {"typeface": "Arial"}))
        pPr.append(pPr.makeelement(qn("a:buChar"), {"char": "–" if sub else "•"}))
        for seg, opt in segs:
            r = p.add_run()
            r.text = seg
            r.font.size = Pt(opt.get("size", size - 2 if sub else size))
            r.font.bold = opt.get("bold", False)
            r.font.italic = opt.get("italic", False)
            r.font.name = BODY
            r.font.color.rgb = opt.get("color", MUTED if sub else color)
    return tb


def box(slide, x, y, w, h, fill, line=None, shape=MSO_SHAPE.ROUNDED_RECTANGLE, radius=0.08):
    s = slide.shapes.add_shape(shape, Inches(x), Inches(y), Inches(w), Inches(h))
    s.fill.solid()
    s.fill.fore_color.rgb = fill
    if line is None:
        s.line.fill.background()
    else:
        s.line.color.rgb = line
        s.line.width = Pt(1)
    if shape == MSO_SHAPE.ROUNDED_RECTANGLE:
        s.adjustments[0] = radius
    s.shadow.inherit = False
    return s


def picture(slide, name, x, y, w, h):
    """Fit report_assets/<name> inside the box, centred, aspect kept."""
    path = HERE / name
    iw, ih = Image.open(path).size
    scale = min(w / iw, h / ih)
    pw, ph = iw * scale, ih * scale
    return slide.shapes.add_picture(str(path), Inches(x + (w - pw) / 2), Inches(y + (h - ph) / 2),
                                    Inches(pw), Inches(ph))


def content_slide(chip, title, notes=""):
    s = prs.slides.add_slide(BLANK)
    _bg(s, WHITE)
    # chip motif: section tag in a flame pill above the title
    c = box(s, 0.6, 0.38, 0.22 + 0.105 * len(chip), 0.32, FLAME, radius=0.5)
    tf = c.text_frame
    tf.margin_left = tf.margin_right = Inches(0.08)
    tf.margin_top = tf.margin_bottom = 0
    p = tf.paragraphs[0]
    p.alignment = PP_ALIGN.CENTER
    r = p.add_run()
    r.text = chip.upper()
    r.font.size, r.font.bold, r.font.name, r.font.color.rgb = Pt(11), True, BODY, WHITE
    text(s, 0.6, 0.8, SW - 1.2, 0.8, title, size=32, font=HEAD, bold=True, color=NAVY)
    n = len(prs.slides)
    text(s, SW - 1.4, 7.0, 0.8, 0.3, str(n), size=11, color=MUTED, align=PP_ALIGN.RIGHT)
    text(s, 0.6, 7.0, 6, 0.3, "Team E · Project 3 · Guidance", size=11, color=MUTED)
    if notes:
        s.notes_slide.notes_text_frame.text = notes
    return s


def table(slide, x, y, w, rows, col_w=None, size=13, row_h=0.36, highlight=None, first_bold=True,
          left=False):
    """rows[0] = header. highlight: {(r,c): RGBColor} text color overrides (bold)."""
    highlight = highlight or {}
    nr, nc = len(rows), len(rows[0])
    gt = slide.shapes.add_table(nr, nc, Inches(x), Inches(y), Inches(w), Inches(row_h * nr))
    tbl = gt.table
    tblPr = tbl._tbl.tblPr
    style = tblPr.find(qn("a:tableStyleId"))
    if style is None:
        style = tblPr.makeelement(qn("a:tableStyleId"), {})
        tblPr.append(style)
    style.text = "{5940675A-B579-460E-94D1-54222C63F5DA}"  # "No Style, Table Grid" -> we paint it
    col_w = col_w or [w / nc] * nc
    for j, cw in enumerate(col_w):
        tbl.columns[j].width = Inches(cw)
    for i in range(nr):
        tbl.rows[i].height = Inches(row_h)
        for j in range(nc):
            cell = tbl.cell(i, j)
            cell.margin_left = cell.margin_right = Inches(0.08)
            cell.margin_top = cell.margin_bottom = Inches(0.03)
            cell.vertical_anchor = MSO_ANCHOR.MIDDLE
            cell.fill.solid()
            cell.fill.fore_color.rgb = NAVY if i == 0 else (ICE if i % 2 == 0 else WHITE)
            tf = cell.text_frame
            tf.word_wrap = True
            p = tf.paragraphs[0]
            p.alignment = PP_ALIGN.LEFT if (j == 0 or left) else PP_ALIGN.CENTER
            r = p.add_run()
            r.text = str(rows[i][j])
            r.font.name = BODY
            r.font.size = Pt(size)
            hl = highlight.get((i, j))
            r.font.bold = i == 0 or (first_bold and j == 0) or hl is not None
            r.font.color.rgb = WHITE if i == 0 else (hl or INK)
            # thin horizontal rules only
            tcPr = cell._tc.get_or_add_tcPr()
            for tag in ("a:lnL", "a:lnR", "a:lnT", "a:lnB"):
                ln = tcPr.makeelement(qn(tag), {"w": "6350" if tag in ("a:lnB",) else "0"})
                if tag == "a:lnB":
                    sf = ln.makeelement(qn("a:solidFill"), {})
                    sf.append(sf.makeelement(qn("a:srgbClr"), {"val": "C9D3DF"}))
                    ln.append(sf)
                else:
                    ln.append(ln.makeelement(qn("a:noFill"), {}))
                tcPr.append(ln)
    return gt


def stat(slide, x, y, w, big, label, color=FLAME, big_size=40, dark=False):
    text(slide, x, y, w, 0.75, big, size=big_size, font=HEAD, bold=True, color=color)
    text(slide, x, y + 0.8, w, 0.6, label, size=13, color=ICE if dark else MUTED)


def arrow(slide, x1, y1, x2, y2, color=MUTED, width=1.75, dash=False):
    c = slide.shapes.add_connector(MSO_CONNECTOR.STRAIGHT, Inches(x1), Inches(y1), Inches(x2),
                                   Inches(y2))
    c.line.color.rgb = color
    c.line.width = Pt(width)
    ln = c.line._get_or_add_ln()
    if dash:
        ln.append(ln.makeelement(qn("a:prstDash"), {"val": "dash"}))
    ln.append(ln.makeelement(qn("a:tailEnd"), {"type": "triangle", "w": "med", "len": "med"}))
    return c


def node(slide, x, y, w, h, title, sub="", fill=WHITE, line=LINE, tcolor=NAVY, scolor=MUTED):
    b = box(slide, x, y, w, h, fill, line=line)
    text(slide, x + 0.1, y + 0.1, w - 0.2, h - 0.2,
         [[(title, {"bold": True, "size": 15, "color": tcolor})]] +
         ([[(sub, {"size": 11, "color": scolor})]] if sub else []),
         align=PP_ALIGN.CENTER, anchor=MSO_ANCHOR.MIDDLE)
    return b


# ---------------------------------------------------------------- 1 title
s = prs.slides.add_slide(BLANK)
_bg(s, NAVY)
text(s, 0.8, 0.9, 8, 0.4, "RLV GNC 2026 · PROJECT 3", size=14, bold=True, color=FLAME)
text(s, 0.8, 1.5, 8.2, 2.2, "Landing guidance from the estimated state", size=44, font=HEAD,
     bold=True, color=WHITE)
text(s, 0.8, 3.65, 7.8, 1.2,
     "ZEM/ZEV feedback vs. lossless-convex optimal powered descent (LCvx / SCvx) "
     "on a Falcon 9-class first stage", size=18, color=ICE)
text(s, 0.8, 6.3, 8, 0.4, "Team E — Jonas · Jiwon Bae · Emillien", size=16, color=ICE)
qb = box(s, 9.2, 1.3, 3.5, 4.6, NAVY2)
text(s, 9.5, 1.6, 2.9, 0.4, "KEY QUESTION", size=12, bold=True, color=FLAME)
text(s, 9.5, 2.05, 2.9, 2.0,
     "Can guidance drive the vehicle safely and accurately from its estimated state to the "
     "terminal condition?", size=16, italic=True, color=WHITE)
text(s, 9.5, 4.3, 2.9, 0.4, "ANSWER", size=12, bold=True, color=FLAME)
text(s, 9.5, 4.7, 2.9, 1.1,
     "Yes — 6 of 6 laws land soft in every nominal ESKF run.", size=16, bold=True, color=WHITE)
s.notes_slide.notes_text_frame.text = (
    "30 s. Key question from the brief. 6-DOF simulator and ESKF from Project 2, two guidance "
    "families. One-line answer: yes, all six configurations land soft in every nominal run from "
    "the ESKF estimate. The hard parts are the throttle floor (no hover) and the 1-2 s attitude lag.")

# ---------------------------------------------------------------- 2 formulation
s = content_slide("Formulation", "3-DOF powered descent with a throttle floor",
                  "1 min. Point-mass model in the pad NED frame. Touchdown limits. The key physical "
                  "fact: minimum thrust over mass exceeds g, so the booster cannot hover; once lit it "
                  "burns continuously to touchdown. This drives ignition timing and the landing gate.")
bullets(s, 0.6, 1.85, 6.6, 4.8, [
    [("Dynamics  ", {"bold": True}), ("ṙ = v,   v̇ = g + T/m,   ṁ = −‖T‖ / (Isp g₀)", {})],
    [("Target  ", {"bold": True}), ("r_f = 0,  v_f = 0 on the pad", {})],
    [("Soft touchdown  ", {"bold": True}), ("sink ≤ 2 m/s, lateral ≤ 1 m/s, tilt ≤ 5°, miss ≤ 10 m", {})],
    [("Constraints", {"bold": True})],
    "- 301 kN ≤ ‖T‖ ≤ 890 kN (one engine, sea level)",
    "- tilt ≤ 15°,  glide slope ≥ 20°,  m ≥ m_dry",
    "- throttle rate ≤ 981 kN/s",
    [("Scenario  ", {"bold": True}), ("300 m up, 25 m/s down, 29.5 t (≈ 3.7 t usable propellant)", {})],
], size=17)
card = box(s, 7.75, 1.85, 5.0, 4.7, NAVY)
text(s, 8.1, 2.15, 4.3, 0.4, "THE FACT THAT SHAPES EVERYTHING", size=12, bold=True, color=FLAME)
text(s, 8.1, 2.65, 4.3, 1.0, [[("T_min / m ≈ 10.2", {"color": WHITE}),
                              ("  >  ", {"color": FLAME}),
                              ("g = 9.81", {"color": WHITE})]],
     size=24, font=HEAD, bold=True)
text(s, 8.1, 3.3, 4.3, 0.5, "both in m/s²", size=14, color=ICE)
text(s, 8.1, 3.95, 4.3, 2.0, [
    [("The booster cannot hover.", {"bold": True, "color": WHITE})],
    [("Once lit, the engine must burn continuously to touchdown — so ignition timing and the "
      "last metres decide propellant and landing quality.", {"color": ICE})]], size=15)

# ---------------------------------------------------------------- 3 architecture
s = content_slide("Architecture", "Guidance sees only the estimate",
                  "1 min. Closed loop. Truth lives left of the dashed boundary. Guidance gets only "
                  "x-hat and nominal constants; faults, wind, density dispersion are truth-only. "
                  "Test: very different true states with the same x-hat give bit-identical guidance and "
                  "actuator commands for ZEM/ZEV, LCvx and SCvx. The audit found one leak (allocation "
                  "read the true density dispersion) and fixed it. Mass is not filtered: x-hat.m = truth "
                  "+ bias, swept ±1/3/6 %.")
# truth zone
tz = box(s, 0.6, 1.85, 3.3, 3.0, ICE, radius=0.05)
text(s, 0.75, 1.95, 3.0, 0.3, "TRUTH ONLY", size=11, bold=True, color=MUTED)
node(s, 0.9, 2.35, 2.7, 0.95, "6-DOF plant", "faults · wind · density dispersion")
node(s, 0.9, 3.6, 2.7, 0.95, "Sensors", "IMU 100 Hz · GNSS 10 Hz · radar 20 Hz")
arrow(s, 2.25, 3.3, 2.25, 3.6)
# boundary
bl = s.shapes.add_connector(MSO_CONNECTOR.STRAIGHT, Inches(4.25), Inches(1.75), Inches(4.25),
                            Inches(5.0))
bl.line.color.rgb = FLAME
bl.line.width = Pt(2)
bl.line._get_or_add_ln().append(bl.line._get_or_add_ln().makeelement(qn("a:prstDash"),
                                                                     {"val": "dash"}))
text(s, 4.35, 1.75, 1.6, 0.3, "truth boundary", size=11, italic=True, color=FLAME)
node(s, 4.6, 3.6, 2.2, 0.95, "ESKF", "Project 2 filter")
arrow(s, 3.6, 4.07, 4.6, 4.07)
node(s, 7.3, 3.6, 2.4, 0.95, "Guidance", "1 Hz solve · 50 Hz track", fill=NAVY, line=NAVY,
     tcolor=WHITE, scolor=ICE)
arrow(s, 6.8, 4.07, 7.3, 4.07, color=FLAME, width=2.5)
text(s, 6.82, 3.55, 0.5, 0.3, "x̂", size=16, bold=True, color=FLAME, align=PP_ALIGN.CENTER)
node(s, 10.2, 3.6, 2.5, 0.95, "Attitude PD + allocation", "thrust vector → gimbal, throttle")
arrow(s, 9.7, 4.07, 10.2, 4.07)
# loop back to plant
arrow(s, 11.45, 3.6, 11.45, 2.82, width=1.75)
arrow(s, 11.45, 2.82, 3.6, 2.82, width=1.75)
text(s, 7.3, 2.45, 3.5, 0.3, "commands", size=11, italic=True, color=MUTED, align=PP_ALIGN.CENTER)
# evidence cards
for i, (h, b) in enumerate([
    ("Bit-identical test", "Different true states, same x̂ → identical guidance and actuator "
                           "commands (ZEM/ZEV, LCvx, SCvx)."),
    ("One leak found, fixed", "Allocation read the true density dispersion; now uses the nominal "
                              "atmosphere."),
    ("Stated assumption", "Mass is not filtered: x̂.m = truth + bias, swept ±1 / 3 / 6 %."),
]):
    x = 0.6 + i * 4.1
    box(s, x, 5.2, 3.8, 1.55, ICE, radius=0.06)
    text(s, x + 0.25, 5.35, 3.3, 1.3, [[(h, {"bold": True, "color": NAVY, "size": 15})],
                                       [(b, {"size": 13, "color": INK})]])

# ---------------------------------------------------------------- 4 ZEM/ZEV
s = content_slide("ZEM/ZEV", "ZEM/ZEV: energy-optimal feedback in closed form",
                  "1.5 min. Energy-optimal control gives linear-in-time acceleration and this closed "
                  "form; gravity compensation sits inside ZEM and ZEV. Time-to-go is either the "
                  "committed t_f or the energy-optimal t_go from a quartic, re-solved each tick. "
                  "Ignition: coast until the latest time a margined open-loop profile still fits. "
                  "Saturation keeps the vertical channel first. Lateral thrust means body tilt, so a "
                  "lateral gain floor of 8 s. The 5° ignition planning cone lights earlier for a "
                  "lateral divert: dispersion soft 3/12 to 11/12.")
eq = box(s, 0.6, 1.85, 6.0, 1.25, NAVY)
text(s, 0.8, 1.95, 5.6, 1.05, "a = 6·ZEM / t_go²  −  2·ZEV / t_go", size=26, font=HEAD, bold=True,
     color=WHITE, align=PP_ALIGN.CENTER, anchor=MSO_ANCHOR.MIDDLE)
bullets(s, 0.6, 3.35, 6.0, 3.5, [
    [("ZEM = r_f − (r + v t + ½ g t²),  ZEV = v_f − (v + g t)", {"italic": True})],
    "- gravity compensation lives inside ZEM/ZEV",
    [("t_go: ", {"bold": True}), ("committed t_f, or energy-optimal (quartic t·P′ − 3P = 0)", {})],
    [("Ignition: ", {"bold": True}), ("latest time a profile still fits [1.1 T_min, 0.85 T_max]", {})],
    [("Saturation ", {"bold": True}), ("with vertical priority; lateral gain floor 8 s", {})],
    [("5° planning cone: ", {"bold": True}), ("dispersion soft ", {}),
     ("3/12 → 11/12", {"bold": True, "color": GOOD})],
], size=15, space=6)
picture(s, "guidance_zemzev.png", 6.9, 1.8, 5.85, 5.0)

# ---------------------------------------------------------------- 5 LCvx
s = content_slide("Optimization", "LCvx: fuel-optimal descent as a convex SOCP",
                  "1.5 min. Change of variables u = T/m, slack sigma, z = ln m makes it a second-order "
                  "cone program. Lossless: at the optimum the norm of u equals sigma, bang-bang. "
                  "ZOH-exact on 20 nodes, minimize fuel. Every solve is post-checked. Required baseline: "
                  "fixed t_f = 18 s from x-hat, lands soft 5/5, miss 0.7 m. Stretch goals on the right.")
bullets(s, 0.6, 1.85, 6.9, 4.9, [
    [("Variables ", {"bold": True}), ("u = T/m,  σ ≥ ‖u‖,  z = ln m  →  SOCP", {})],
    [("Lossless relaxation: ", {"bold": True}), ("optimal ‖u‖ = σ (bang-bang thrust)", {})],
    [("Discretisation: ", {"bold": True}), ("ZOH-exact, N = 20 nodes; minimise Σ σ·Δt (fuel)", {})],
    [("Constraints: ", {"bold": True}), ("hard r_N, v_N; tilt, glide slope, throttle rate, upright final node", {})],
    [("Safety: ", {"bold": True}), ("every solve post-checked (relaxation gap, bounds); Clarabel / QOCO", {})],
    [("Required baseline: ", {"bold": True}), ("fixed t_f = 18 s from x̂ → ", {}),
     ("5/5 soft, miss 0.7 m", {"bold": True, "color": GOOD})],
], size=16, space=10)
box(s, 7.9, 1.85, 4.85, 4.9, ICE, radius=0.05)
text(s, 8.2, 2.05, 4.3, 0.4, "STRETCH GOALS DONE", size=12, bold=True, color=FLAME)
for i, (h, b) in enumerate([
    ("Free final time", "golden-section search over t_f"),
    ("Aerodynamic drag", "template continuation + SCvx with trust region"),
    ("Replanning", "1 Hz re-solve from x̂ (tested, off by default)"),
    ("Monte Carlo", "792-run seeded robustness campaign"),
    ("Extra constraints", "tilt, glide slope, mass, throttle rate"),
]):
    y = 2.55 + i * 0.82
    c = box(s, 8.2, y + 0.05, 0.42, 0.42, FLAME, shape=MSO_SHAPE.OVAL)
    text(s, 8.2, y + 0.05, 0.42, 0.42, "✓", size=15, bold=True, color=WHITE, align=PP_ALIGN.CENTER,
         anchor=MSO_ANCHOR.MIDDLE)
    text(s, 8.8, y, 3.8, 0.75, [[(h, {"bold": True, "color": NAVY, "size": 15})],
                                [(b, {"size": 12, "color": MUTED})]])

# ---------------------------------------------------------------- 6 ignition insight
s = content_slide("Design insight 1", "Ignition timing dominates propellant use",
                  "45 s. Same LCvx solver, only the ignition policy differs. With a throttle floor "
                  "above hover, igniting early means a long burn at the floor. Latest-feasible ignition "
                  "saves 46 % and matches ZEM/ZEV.")
stat(s, 0.6, 2.0, 4.0, "2382 kg", "LCvx, first-feasible ignition", color=MUTED)
stat(s, 0.6, 3.5, 4.0, "1288 kg", "LCvx, latest-feasible ignition")
stat(s, 0.6, 5.0, 4.0, "−46 %", "same solver, only the ignition policy changes", color=GOOD,
     big_size=48)
text(s, 0.6, 6.4, 4.2, 0.5, "ZEM/ZEV for reference: 1269 kg", size=14, italic=True, color=MUTED)
picture(s, "guidance_thrust.png", 5.0, 1.75, 7.75, 5.15)

# ---------------------------------------------------------------- 7 landing gate
s = content_slide("Design insight 2", "A landing gate fixes the last three metres",
                  "1 min. A law aiming for v = 0 at h = 0 ends on a hard braking arc: 0.1 m altitude "
                  "error becomes up to 2 m/s touchdown error, and a plan clock expiring 1 m up cuts the "
                  "engine. Fix: aim 3 m above the pad, then a minimum-thrust velocity profile down to "
                  "1 m/s. Fixed-t_f LCvx nominal goes from 1/5 to 5/5. Honest trade-off: about 140 kg "
                  "and some lateral performance under dispersion.")
bullets(s, 0.6, 1.85, 5.0, 3.2, [
    [("Problem: ", {"bold": True}), ("aiming for v = 0 at h = 0 ends on a hard braking arc", {})],
    "- 0.1 m altitude error → up to 2 m/s touchdown error",
    "- plan clock expiring 1 m up cuts the engine",
    [("Fix: ", {"bold": True}), ("aim 3 m above the pad, then", {})],
], size=16, space=6)
box(s, 0.6, 4.3, 5.0, 0.8, ICE, radius=0.1)
text(s, 0.6, 4.3, 5.0, 0.8, "v_ref(h) = √(v_td² + 2 a_min h)  →  1 m/s", size=18, font=HEAD,
     bold=True, color=NAVY, align=PP_ALIGN.CENTER, anchor=MSO_ANCHOR.MIDDLE)
stat(s, 0.6, 5.35, 5.0, "1/5 → 5/5", "fixed-t_f LCvx nominal soft landings", color=GOOD,
     big_size=36)
G = GOOD
table(s, 6.0, 1.95, 6.75, [
    ["without → with gate", "ZEM/ZEV", "LCvx fixed", "LCvx early", "LCvx late", "SCvx"],
    ["Nominal (5)", "3 → 5", "1 → 5", "1 → 5", "5 → 5", "5 → 5"],
    ["Thrust −15 % (5)", "2 → 5", "0 → 5", "0 → 3", "0 → 0", "0 → 0"],
    ["IC dispersion (24)", "23 → 17", "19 → 15", "13 → 17", "4 → 3", "5 → 0"],
    ["Propellant [kg]", "1121 → 1269", "2388 → 2546", "2257 → 2382", "1150 → 1288", "1148 → 1286"],
], col_w=[1.65, 1.02, 1.02, 1.02, 1.02, 1.02], size=12, row_h=0.55,
    highlight={(1, 2): G, (1, 1): G, (1, 3): G, (2, 1): G, (2, 2): G, (3, 1): BAD, (3, 5): BAD})
text(s, 6.0, 5.0, 6.75, 1.2, [
    [("Honest trade-off: ", {"bold": True, "color": NAVY}),
     ("the gate costs ≈ 140 kg and some lateral performance under IC dispersion.", {})]], size=14)

# ---------------------------------------------------------------- 8 nominal
s = content_slide("Results · nominal", "All six laws land soft from the ESKF estimate",
                  "1 min. Five noise seeds per law, ESKF in the loop. LCvx fixed t_f is the most "
                  "accurate at 0.7 m. Late-ignition laws and ZEM/ZEV use about half the propellant of "
                  "early ignition. Constraints held; navigation error at the guidance input small.")
table(s, 0.6, 1.95, 7.3, [
    ["Law (5 seeds, ESKF)", "Soft", "Miss [m]", "|v| [m/s]", "Prop. [kg]", "Ign. [s]"],
    ["ZEM/ZEV, committed t_f", "5/5", "1.94", "1.36", "1269", "3.4"],
    ["ZEM/ZEV, optimal t_go", "5/5", "2.01", "1.20", "1195", "3.4"],
    ["LCvx, fixed t_f (baseline)", "5/5", "0.70", "1.38", "2546", "0.0"],
    ["LCvx, free t_f, early", "5/5", "0.77", "1.30", "2382", "0.0"],
    ["LCvx, free t_f, late", "5/5", "1.68", "1.39", "1288", "3.0"],
    ["SCvx, late", "5/5", "1.68", "1.39", "1286", "3.0"],
], col_w=[2.6, 0.75, 0.95, 1.0, 1.05, 0.95], size=13, row_h=0.5,
    highlight={(3, 2): GOOD, (2, 4): GOOD})
bullets(s, 0.6, 5.7, 7.3, 1.2, [
    "Constraints held: thrust in bounds, tilt ≤ 2.1°, glide slope ≥ 38°",
    "Nav error at guidance input < 0.82 m, < 0.26 m/s after the first second",
], size=14, space=4)
picture(s, "guidance_trajectory.png", 8.2, 1.75, 4.55, 5.15)

# ---------------------------------------------------------------- 9 robustness
s = content_slide("Verification", "Robustness: 792 seeded 6-DOF runs",
                  "1.5 min. 6 laws x 22 cases; 5 seeds per case, 24 IC draws, 8 wind draws, 13 minutes. "
                  "Navigation faults are handled by all laws when the NIS gate is on. Thrust loss: "
                  "ZEM/ZEV and fixed-t_f LCvx. Realistic actuators: only late-ignition convex laws. "
                  "Dispersion failures are almost all lateral speed above 1 m/s; misses stay small.")
R, Gd = BAD, GOOD
table(s, 0.6, 1.85, 8.1, [
    ["Soft rate", "ZEM", "ZEM opt", "LCvx fix", "LCvx early", "LCvx late", "SCvx"],
    ["IC dispersion (24)", "71 %", "58 %", "62 %", "71 %", "12 %", "0 %"],
    ["GNSS outage / IMU bias / prior", "100 %", "100 %", "100 %", "100 %", "100 %", "100 %"],
    ["GNSS outlier: raw / NIS-gated", "100/100", "100/100", "0/100", "40/100", "100*/100", "100*/100"],
    ["Thrust −15 %", "100 %", "0 %", "100 %", "60 %", "0 %", "0 %"],
    ["Mass estimate +3 % / −3 %", "100/100", "100/80", "0/100", "0/100", "80/100", "100/100"],
    ["Realistic actuators", "0 %", "0 %", "0 %", "0 %", "100 %", "100 %"],
    ["Dryden wind (8)", "100 %", "100 %", "100 %", "100 %", "75 %", "62 %"],
    ["GNC delay 40 ms", "100 %", "100 %", "100 %", "100 %", "100 %", "100 %"],
], col_w=[2.55, 0.85, 0.9, 0.9, 0.95, 0.95, 1.0], size=12, row_h=0.47,
    highlight={(1, 1): Gd, (1, 4): Gd, (1, 6): R, (3, 3): R, (4, 1): Gd, (4, 3): Gd,
               (5, 3): R, (5, 4): R, (6, 5): Gd, (6, 6): Gd, (6, 1): R, (6, 2): R, (6, 3): R,
               (6, 4): R, (4, 2): R, (4, 5): R, (4, 6): R})
text(s, 0.6, 6.2, 8.1, 0.6, "* late-ignition laws land before the outlier at 12 s.", size=11,
     color=MUTED)
box(s, 9.05, 1.85, 3.7, 4.8, NAVY)
text(s, 9.35, 2.1, 3.1, 0.4, "WHAT FAILS", size=12, bold=True, color=FLAME)
text(s, 9.35, 2.55, 3.1, 4.0, [
    [("Lateral speed > 1 m/s", {"bold": True, "color": WHITE, "size": 18})],
    [("causes almost all dispersion failures — the 1–2 s attitude lag limits lateral "
      "corrections.", {"color": ICE})],
    [(" ", {"size": 8})],
    [("Misses stay small", {"bold": True, "color": WHITE, "size": 18})],
    [("worst 4.5 m (ZEM/ZEV), 1.9 m (LCvx fixed).", {"color": ICE})],
    [(" ", {"size": 8})],
    [("Committed plans break", {"bold": True, "color": WHITE, "size": 18})],
    [("on mass overestimates and ungated outliers.", {"color": ICE})],
], size=14)

# ---------------------------------------------------------------- 10 sensitivity
s = content_slide("Verification", "Sensitivity: feedback tolerates model error, plans do not",
                  "1 min. Thrust loss: ZEM/ZEV and LCvx fixed t_f soft up to 15 %, late-ignition laws up "
                  "to 10 %, nothing at 25 %. Mass estimate: ZEM/ZEV soft from -6 to +3 %. Early-ignition "
                  "LCvx fails any overestimate; at -6 % fixed-t_f LCvx finds no feasible plan, never "
                  "ignites and hits at 77 m/s: the clearest example of solver infeasibility without a "
                  "fallback.")
picture(s, "guidance_sensitivity.png", 0.6, 1.75, 6.9, 5.15)
text(s, 7.9, 1.9, 4.85, 0.4, "THRUST LOSS", size=12, bold=True, color=FLAME)
bullets(s, 7.9, 2.3, 4.85, 1.8, [
    [("ZEM/ZEV, LCvx fixed t_f: soft up to ", {}), ("15 %", {"bold": True})],
    "Late-ignition laws: up to 10 %",
    "At 25 % no law lands (ignition margins used up)",
], size=15, space=4)
text(s, 7.9, 3.9, 4.85, 0.4, "MASS-ESTIMATE ERROR", size=12, bold=True, color=FLAME)
bullets(s, 7.9, 4.3, 4.85, 1.2, [
    "ZEM/ZEV: soft from −6 % to +3 %",
    "Early-ignition LCvx fails any overestimate (+1 %)",
], size=15, space=4)
box(s, 7.9, 5.45, 4.85, 1.35, ICE, radius=0.08)
text(s, 8.1, 5.55, 4.45, 1.15, [
    [("−6 % mass → no feasible plan", {"bold": True, "color": BAD})],
    [("fixed-t_f LCvx never ignites and hits at 77 m/s", {})]], size=15, anchor=MSO_ANCHOR.MIDDLE)

# ---------------------------------------------------------------- 11 whole flight
s = content_slide("Whole flight", "Liftoff to droneship: all three laws land soft",
                  "1 min. One continuous run: ascent, MECO 135 s, separation 140 s, flip, 3-engine "
                  "entry burn, aero descent, landing burn, truth navigation. From the 12 km / 670 m/s "
                  "handover a single-engine vacuum plan needs about 24 km to stop, so every convex "
                  "solve was infeasible. Fix: 3-engine brake with 25 % headroom, like Falcon 9. Robust "
                  "to handoff 2.5/3.0/3.5 km. Open point: with ESKF the whole flight lands hard or "
                  "crashes although position/velocity errors are tiny; not yet isolated.")
picture(s, "guidance_full_flight.png", 0.6, 1.75, 6.3, 5.15)
table(s, 7.2, 1.9, 5.55, [
    ["Landing guidance", "Miss [m]", "|v| [m/s]", "Left [kg]"],
    ["ZEM/ZEV (3-0-1)", "4.3", "0.59", "8790"],
    ["LCvx (3-0-3-1)", "2.9", "0.99", "10002"],
    ["SCvx (3-0-3-1)", "1.0", "1.05", "10421"],
], col_w=[2.1, 1.1, 1.15, 1.2], size=13, row_h=0.45, highlight={(3, 1): GOOD, (3, 3): GOOD})
bullets(s, 7.2, 3.95, 5.55, 2.1, [
    [("Single-engine convex plans are infeasible ", {"bold": True}),
     ("from 12 km / 670 m/s (≈ 24 km to stop without drag) → no ignition, impact at 244 m/s", {})],
    [("Fix: 3-engine brake ", {"bold": True}),
     ("with 25 % headroom, like Falcon 9; soft for handoff at 2.5 / 3.0 / 3.5 km", {})],
], size=14, space=6)
box(s, 7.2, 6.05, 5.55, 0.8, ICE, radius=0.1)
text(s, 7.4, 6.05, 5.15, 0.8, [[("Open point: ", {"bold": True, "color": BAD}),
                               ("with ESKF navigation the whole flight is not yet soft "
                                "(cause not isolated).", {})]], size=13, anchor=MSO_ANCHOR.MIDDLE)

# ---------------------------------------------------------------- 11b optimization before landing
s = content_slide("Whole flight", "Optimization before the landing: robust, not cheaper",
                  "1 min. Ascent and entry were open-loop / heuristic. New: (1) SCvx entry guidance, "
                  "free final time with drag, plans one 3-engine burn and the engine-off descent to "
                  "12 km under heating, q and handover-speed limits, aiming the drag-ballistic impact "
                  "point; re-solved every 2 s. (2) Optimized open-loop ascent: SLSQP shooting on the "
                  "6-DOF, same staging state, 640 kg less ascent propellant. Landing stays ZEM/ZEV from "
                  "12 km. SCvx entry rides the heating limit and avoids the heuristic's second heating "
                  "peak, but uses 550 kg more. Its value is robustness: density -10 % crashes the "
                  "heuristic, SCvx touches down 7.9 m off. Thrust -2 % in the open-loop ascent: 30-38 "
                  "km range error, no entry burn can add range -> argument for closed-loop ascent.")
picture(s, "guidance_entry_opt.png", 0.6, 1.75, 6.5, 5.15)
table(s, 7.4, 1.9, 5.35, [
    ["Nominal flight", "Class", "Miss [m]", "Left [kg]"],
    ["Heuristic entry", "soft", "4.0", "8868"],
    ["SCvx entry", "soft", "4.2", "8292"],
    ["Opt. ascent + SCvx", "hard*", "7.1", "8570"],
], col_w=[2.05, 0.95, 1.1, 1.25], size=12, row_h=0.4, highlight={(3, 1): BAD})
text(s, 7.4, 3.55, 5.35, 0.3, "* lateral touchdown speed 1.10 m/s (limit 1.0)", size=11,
     color=MUTED)
table(s, 7.4, 3.95, 5.35, [
    ["Dispersion", "Heuristic", "SCvx entry"],
    ["Density −10 %", "crash, 1 km", "hard, 7.9 m"],
    ["Density +10 %", "hard, 12.3 m", "hard, 7.4 m"],
    ["Thrust −2 %", "crash, 38 km", "crash, 30 km"],
], col_w=[1.75, 1.75, 1.85], size=12, row_h=0.4,
    highlight={(1, 1): BAD, (1, 2): GOOD, (2, 2): GOOD, (3, 1): BAD, (3, 2): BAD})
box(s, 7.4, 5.75, 5.35, 1.1, ICE, radius=0.08)
text(s, 7.6, 5.8, 4.95, 1.0, [
    [("Thrust −2 % during the open-loop ascent ", {"bold": True, "color": NAVY}),
     ("moves the impact point 30–38 km; retro thrust cannot add range → the ascent needs "
      "closed-loop guidance.", {})]], size=13, anchor=MSO_ANCHOR.MIDDLE)

# ---------------------------------------------------------------- 12 compute
s = content_slide("Computation", "Computation time: microseconds vs. a full second",
                  "45 s. ZEM/ZEV is a closed form, below 1.5 ms even at p95. One LCvx SOCP is 13 ms; "
                  "free t_f needs many solves per tick. SCvx with up to 12 subproblems can exceed the "
                  "1 s guidance period: 1.3 s worst case.")
stat(s, 0.6, 1.95, 3.0, "< 1.5 ms", "ZEM/ZEV per call (p95)", color=GOOD)
stat(s, 3.9, 1.95, 3.0, "13 ms", "one LCvx SOCP (median)", color=NAVY)
stat(s, 7.2, 1.95, 3.0, "1.3 s", "SCvx worst tick > 1 s period", color=BAD)
table(s, 0.6, 3.6, 6.4, [
    ["Law", "Per call (med / p95)", "Per 1 Hz tick"],
    ["ZEM/ZEV committed", "0.24 / 1.5 ms", "every 20 ms"],
    ["ZEM/ZEV optimal t_go", "3.1 / 3.9 ms", "every 20 ms"],
    ["LCvx (Clarabel, N=20)", "13 / 19 ms", "52 … 620 ms"],
    ["SCvx (≤ 12 QOCO)", "39 / 74 ms", "0.85 … 1.3 s"],
], col_w=[2.3, 2.05, 2.05], size=13, row_h=0.5, highlight={(4, 2): BAD})
picture(s, "guidance_compute.png", 7.2, 3.55, 5.55, 3.3)

# ---------------------------------------------------------------- 13 comparison
s = content_slide("Comparison", "Two families, complementary strengths",
                  "1 min. ZEM/ZEV wins on robustness, compute and never being infeasible. LCvx wins on "
                  "accuracy, exact constraints and, with the 3-engine brake, whole-flight propellant. "
                  "Fuel optimality per solve does not mean least fuel: the ignition policy decides.")
table(s, 0.6, 1.9, 12.15, [
    ["", "ZEM/ZEV", "LCvx / SCvx"],
    ["Optimality", "energy-optimal; 1269 kg", "fuel-optimal per solve; 1288–2546 kg (set by ignition)"],
    ["Accuracy", "1.9 m", "0.7 m (fixed t_f)"],
    ["Model mismatch", "robust: thrust −15 %, mass −6 … +3 %", "committed plan: mass errors break it"],
    ["Constraints", "heuristic (saturation, cone); no glide slope", "exact in the plan"],
    ["Compute", "< 1.5 ms", "13–39 ms per solve, up to 1.3 s per tick"],
    ["Infeasibility", "never — it saturates", "no plan → no ignition"],
    ["Whole flight", "single engine; drag absorbed by feedback", "needs 3-engine brake, then less propellant"],
], col_w=[2.15, 4.7, 5.3], size=14, row_h=0.56,
    highlight={(3, 1): GOOD, (5, 1): GOOD, (6, 1): GOOD, (2, 2): GOOD, (4, 2): GOOD, (7, 2): GOOD,
               (3, 2): BAD, (6, 2): BAD})

# ---------------------------------------------------------------- 14 what fails on a real RLV
s = content_slide("Final question", "Which assumptions would fail on a real RLV?",
                  "1 min. Six assumptions, each with the evidence from our runs and the fix. The first "
                  "one causes most of our failures: we assume the thrust direction is tracked ideally, "
                  "but the attitude loop lags 1-2 s.")
items = [
    ("Ideal thrust-direction tracking", "1–2 s attitude lag → lateral-speed failures",
     "slew limits in the plan, 6-DOF SCvx"),
    ("Hover / terminal reachability", "engine cut 1 m up, hard braking arcs",
     "landing gate + min-thrust profile (done)"),
    ("Known thrust and mass", "> 20 % thrust loss fatal; LCvx breaks on mass overestimate",
     "online T/m from accelerometers"),
    ("Committed plan, no fallback", "−6 % mass → no ignition, 77 m/s impact",
     "keep ZEM/ZEV as fallback"),
    ("Clean navigation", "ungated GNSS outlier 0/5, gated 5/5",
     "NIS gating, radar priority near ground"),
    ("Compute is free", "SCvx tick 1.3 s > 1 s period",
     "warm starts, bounded iterations, tables"),
]
for i, (h, ev, fix) in enumerate(items):
    col, row = i % 3, i // 3
    x, y = 0.6 + col * 4.12, 1.85 + row * 2.5
    box(s, x, y, 3.9, 2.3, ICE, radius=0.06)
    c = box(s, x + 0.2, y + 0.2, 0.45, 0.45, NAVY, shape=MSO_SHAPE.OVAL)
    text(s, x + 0.2, y + 0.2, 0.45, 0.45, str(i + 1), size=15, bold=True, color=WHITE,
         align=PP_ALIGN.CENTER, anchor=MSO_ANCHOR.MIDDLE)
    text(s, x + 0.8, y + 0.2, 2.95, 0.6, h, size=15, bold=True, color=NAVY,
         anchor=MSO_ANCHOR.MIDDLE)
    text(s, x + 0.2, y + 0.9, 3.5, 1.35, [
        [(ev, {"color": INK})],
        [(" ", {"size": 6})],
        [("→ " + fix, {"color": FLAME, "bold": True})]], size=15)

# ---------------------------------------------------------------- 15 redesign (dark)
s = prs.slides.add_slide(BLANK)
_bg(s, NAVY)
text(s, 0.6, 0.45, 8, 0.4, "REDESIGN", size=13, bold=True, color=FLAME)
text(s, 0.6, 0.85, 12, 0.9, "A hybrid: optimize slowly, track fast, fall back safely", size=32,
     font=HEAD, bold=True, color=WHITE)
for i, (h, rate, b) in enumerate([
    ("Convex optimization", "low rate", "ignition time + fuel-optimal reference with exact constraints"),
    ("ZEM/ZEV-type feedback", "50 Hz", "tracks the reference; takes over when a solve is infeasible or late"),
    ("Gated terminal phase", "last 3 m", "minimum-thrust profile to 1 m/s touchdown"),
]):
    x = 0.6 + i * 4.2
    box(s, x, 2.2, 3.7, 2.6, NAVY2)
    text(s, x + 0.3, 2.45, 3.1, 0.4, rate.upper(), size=12, bold=True, color=FLAME)
    text(s, x + 0.3, 2.85, 3.1, 0.6, h, size=20, font=HEAD, bold=True, color=WHITE)
    text(s, x + 0.3, 3.55, 3.1, 1.2, b, size=15, color=ICE)
    if i < 2:
        arrow(s, x + 3.75, 3.5, x + 4.15, 3.5, color=FLAME, width=2.5)
text(s, 0.6, 5.3, 12.1, 0.4, "HAND-OFF TO PROJECT 4", size=12, bold=True, color=FLAME)
text(s, 0.6, 5.7, 12.1, 1.0,
     "Guidance interface is ready: Command = thrust vector + attitude reference + rate feed-forward. "
     "Project 4 should raise attitude bandwidth and add thrust tracking — the main cause of our "
     "remaining failures.", size=16, color=ICE)
text(s, 0.6, 6.85, 6, 0.4, "Thank you — questions?", size=16, bold=True, color=WHITE)
s.notes_slide.notes_text_frame.text = (
    "1.5 min with previous slide. Hybrid redesign. Closing 15 s: interface ready for Project 4; raise "
    "attitude bandwidth and add thrust tracking.")

# ---------------------------------------------------------------- 16 backup Q&A
s = content_slide("Backup", "Backup: likely questions",
                  "Backup only, not presented.")
table(s, 0.6, 1.85, 12.15, [
    ["Question", "Short answer"],
    ["Why is LCvx not more fuel-efficient?", "Ignition timing. With matched late ignition and 15 % headroom LCvx used 1072 kg vs ZEM/ZEV 1142 kg (no gate)."],
    ["Is the relaxation really lossless?", "Theory (Açıkmeşe & Ploen) says yes; every solution is post-checked for the gap ‖u‖ − σ."],
    ["Does guidance use truth anywhere?", "No — bit-identical-commands test. Mass = truth + bias, stated and swept ±6 %."],
    ["Why not replan?", "Implemented; at 1 Hz it lowered the dispersion soft rate (fixed t_f 79 % → 4/12). Cause not isolated, so off."],
    ["Why only 10/10/15 m dispersion?", "One engine at 15° tilt gives ≈ 3 m/s² lateral; a 50 m divert from 300 m is outside its authority."],
    ["Gravity mismatch?", "Planner uses surface gravity; over 300 m Δg/g ≈ 1e-4."],
    ["Real Falcon 9?", "Uses single- or three-engine landing burns; our whole-flight convex result needs the 3-engine brake."],
], col_w=[3.6, 8.55], size=13, row_h=0.6, left=True)

prs.save(OUT)
print(OUT)

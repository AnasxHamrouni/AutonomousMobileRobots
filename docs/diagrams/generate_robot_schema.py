#!/usr/bin/env python3
"""Generate high-fidelity robot power/CAN wiring schematic matching source wiring."""

from PIL import Image, ImageDraw, ImageFont

W, H = 2400, 1600
img = Image.new("RGB", (W, H), "#FAFBFC")
d = ImageDraw.Draw(img)

FONT_DIR = "/usr/share/fonts/truetype/dejavu/"
font_title = ImageFont.truetype(FONT_DIR + "DejaVuSans-Bold.ttf", 36)
font_sub = ImageFont.truetype(FONT_DIR + "DejaVuSans.ttf", 18)
font_box = ImageFont.truetype(FONT_DIR + "DejaVuSans-Bold.ttf", 16)
font_term = ImageFont.truetype(FONT_DIR + "DejaVuSans.ttf", 13)
font_note = ImageFont.truetype(FONT_DIR + "DejaVuSans.ttf", 12)
font_legend = ImageFont.truetype(FONT_DIR + "DejaVuSans.ttf", 14)
font_small = ImageFont.truetype(FONT_DIR + "DejaVuSans.ttf", 11)

C = {
    "red": "#C62828",
    "black": "#212121",
    "blue": "#1565C0",
    "brown": "#6D4C41",
    "ac_blue": "#0277BD",
    "pe": "#2E7D32",
    "green": "#2E7D32",
    "purple": "#6A1B9A",
    "gray": "#757575",
    "box": "#263238",
    "fill": "#FFFFFF",
    "fill_alt": "#EEF2F6",
    "junc": "#000000",
    "title": "#102A43",
    "note_bg": "#FFF8E1",
}


def rounded_rect(xy, r, outline, fill, width=2):
    d.rounded_rectangle(xy, radius=r, outline=outline, fill=fill, width=width)


def text_center(xy, text, font, fill):
    bbox = d.textbbox((0, 0), text, font=font)
    tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
    d.text((xy[0] - tw / 2, xy[1] - th / 2), text, font=font, fill=fill)


def draw_box(x, y, w, h, title, subtitle=None, terminals=None, title_color=None):
    rounded_rect([x, y, x + w, y + h], 8, C["box"], C["fill"], 2)
    d.rectangle([x + 1, y + 1, x + w - 1, y + 34], fill=C["fill_alt"])
    d.line([x, y + 34, x + w, y + 34], fill=C["box"], width=1)
    text_center((x + w / 2, y + 17), title, font_box, title_color or C["box"])
    if subtitle:
        text_center((x + w / 2, y + 50), subtitle, font_small, C["gray"])
    pins = {}
    if terminals:
        for side, name, frac in terminals:
            if side == "l":
                px, py = x, y + h * frac
                d.ellipse(
                    [px - 6, py - 6, px + 6, py + 6],
                    fill="#ECEFF1",
                    outline=C["box"],
                    width=2,
                )
                d.text((px + 12, py - 8), name, font=font_term, fill=C["box"])
            elif side == "r":
                px, py = x + w, y + h * frac
                d.ellipse(
                    [px - 6, py - 6, px + 6, py + 6],
                    fill="#ECEFF1",
                    outline=C["box"],
                    width=2,
                )
                bbox = d.textbbox((0, 0), name, font=font_term)
                tw = bbox[2] - bbox[0]
                d.text((px - 14 - tw, py - 8), name, font=font_term, fill=C["box"])
            pins[name] = (int(px), int(py))
    return pins


def wire(points, color, width=3, dashed=False):
    pts = [(int(p[0]), int(p[1])) for p in points]
    if dashed:
        for i in range(len(pts) - 1):
            x1, y1 = pts[i]
            x2, y2 = pts[i + 1]
            length = max(((x2 - x1) ** 2 + (y2 - y1) ** 2) ** 0.5, 1)
            segs = max(int(length / 12), 1)
            for s in range(segs):
                if s % 2 == 0:
                    t0, t1 = s / segs, min((s + 1) / segs, 1.0)
                    d.line(
                        [
                            (x1 + (x2 - x1) * t0, y1 + (y2 - y1) * t0),
                            (x1 + (x2 - x1) * t1, y1 + (y2 - y1) * t1),
                        ],
                        fill=color,
                        width=width,
                    )
    else:
        d.line(pts, fill=color, width=width, joint="curve")


def junction(xy, r=7):
    d.ellipse(
        [xy[0] - r, xy[1] - r, xy[0] + r, xy[1] + r],
        fill=C["junc"],
        outline=C["junc"],
    )


def label(xy, text, fill=C["gray"]):
    d.text(xy, text, font=font_small, fill=fill)


# Title
text_center((W / 2, 36), "Robot Power & CAN Wiring Schematic", font_title, C["title"])
text_center(
    (W / 2, 72),
    "High-fidelity redraw — identical wiring to hand-drawn source (components rearranged only)",
    font_sub,
    C["gray"],
)

# ========== LAYOUT (spacious to avoid wire-through-box) ==========
# Row: IEC | PSU | (gap for buses) | E-stop | Relay | Actuators
# Below: Buck | Pi

iec = draw_box(
    50,
    130,
    210,
    170,
    "IEC AC Inlet",
    "+ Rocker Switch",
    [("r", "L", 0.38), ("r", "N", 0.55), ("r", "PE", 0.72)],
)

psu = draw_box(
    360,
    110,
    280,
    230,
    "Mean Well LRS-350-24",
    "AC/DC PSU  24V  14.6A max",
    [
        ("l", "L", 0.32),
        ("l", "N", 0.48),
        ("l", "PE/GND", 0.64),
        ("r", "+V", 0.38),
        ("r", "-V", 0.62),
    ],
)

# E-stop placed ABOVE the mid bus area, clear of vertical buses
estop = draw_box(
    900,
    110,
    210,
    150,
    "E-stop (Mushroom)",
    None,
    [("l", "A", 0.55), ("r", "B", 0.55)],
)
d.text((900, 270), "E-stop contact type / logic", font=font_note, fill="#EF6C00")
d.text((900, 286), "state still to verify.", font=font_note, fill="#EF6C00")

relay = draw_box(
    1220,
    100,
    250,
    250,
    "Relay Module",
    "BESTEP HL-51",
    [
        ("l", "VCC", 0.30),
        ("l", "GND", 0.45),
        ("l", "IN1", 0.60),
        ("r", "NO", 0.38),
        ("r", "COM", 0.62),
    ],
)

shoulder = draw_box(
    1700,
    90,
    300,
    200,
    "Shoulder Actuator",
    "integrated drive — model unknown",
    [
        ("l", "+", 0.32),
        ("l", "0 V", 0.50),
        ("r", "CAN0-H", 0.38),
        ("r", "CAN0-L", 0.58),
    ],
)
d.text((1712, 138), "24V V+ direct", font=font_small, fill=C["red"])

elbow = draw_box(
    1700,
    360,
    300,
    200,
    "Elbow Actuator",
    "integrated drive — model unknown",
    [
        ("l", "+", 0.32),
        ("l", "0 V", 0.50),
        ("r", "CAN1-H", 0.38),
        ("r", "CAN1-L", 0.58),
    ],
)
d.text((1712, 408), "24V V+ direct", font=font_small, fill=C["red"])

buck = draw_box(
    360,
    450,
    280,
    200,
    "Adj. DC-DC Buck Converter",
    "V-ADJ / I-ADJ",
    [
        ("l", "IN+", 0.36),
        ("l", "IN-", 0.55),
        ("r", "OUT+", 0.36),
        ("r", "OUT-", 0.55),
    ],
)
d.text((360, 660), "output voltage NOT YET MEASURED.", font=font_note, fill="#EF6C00")

pi = draw_box(
    900,
    720,
    340,
    230,
    "Raspberry Pi 4",
    "+ dual MCP2515 CAN HAT",
    [
        ("l", "5V (USB-C)", 0.32),
        ("l", "GND", 0.50),
        ("r", "CAN1 H", 0.30),
        ("r", "CAN1 L", 0.45),
        ("r", "CAN0 H", 0.68),
        ("r", "CAN0 L", 0.82),
    ],
)

# Chassis earth
cx, cy = 160, 420
d.line([(cx, cy - 28), (cx, cy)], fill=C["pe"], width=3)
d.line([(cx - 30, cy), (cx + 30, cy)], fill=C["pe"], width=3)
d.line([(cx - 20, cy + 10), (cx + 20, cy + 10)], fill=C["pe"], width=3)
d.line([(cx - 10, cy + 20), (cx + 10, cy + 20)], fill=C["pe"], width=3)
text_center((cx, cy + 42), "Chassis / Frame", font_term, C["pe"])

# ========== BUS JUNCTIONS (in clear corridor between PSU and E-stop/Relay) ==========
# Vertical bus rails at x=720 (+24V) and x=760 (GND) — clear of boxes
BUS24_X = 720
BUSGND_X = 780

J24 = (BUS24_X, psu["+V"][1])
JGND = (BUSGND_X, 380)  # main ground junction

# Switched actuator ground junction (right of relay, clear)
JACTGND = (1580, relay["COM"][1])

# ========== AC WIRES ==========
wire(
    [iec["L"], (320, iec["L"][1]), (320, psu["L"][1]), psu["L"]],
    C["brown"],
    3,
)
label((268, iec["L"][1] - 16), "L (Brown)", C["brown"])

wire(
    [iec["N"], (300, iec["N"][1]), (300, psu["N"][1]), psu["N"]],
    C["ac_blue"],
    3,
)
label((268, iec["N"][1] + 8), "N (Blue)", C["ac_blue"])

pe_x = 280
wire(
    [iec["PE"], (pe_x, iec["PE"][1]), (pe_x, psu["PE/GND"][1]), psu["PE/GND"]],
    C["pe"],
    3,
    dashed=True,
)
junction((pe_x, psu["PE/GND"][1]))
wire(
    [(pe_x, psu["PE/GND"][1]), (pe_x, cy - 28), (cx, cy - 28)],
    C["pe"],
    3,
    dashed=True,
)
label((175, 300), "PE (Green/Yellow)", C["pe"])

# ========== +24V BUS ==========
# PSU +V → J24
wire([psu["+V"], J24], C["red"], 4)
junction(J24)
label((BUS24_X + 10, J24[1] - 20), "+24V bus", C["red"])

# Vertical +24V spine down past E-stop (E-stop is at x=900+, spine at 720 — clear)
# Branch to Relay VCC: go UP above E-stop then right into VCC (avoid through-box)
vcc_route_y = 70
wire(
    [
        J24,
        (BUS24_X, vcc_route_y),
        (relay["VCC"][0] - 40, vcc_route_y),
        (relay["VCC"][0] - 40, relay["VCC"][1]),
        relay["VCC"],
    ],
    C["red"],
    3,
)
junction((BUS24_X, vcc_route_y))

# Branch to Shoulder +
wire([J24, (BUS24_X, shoulder["+"][1]), (shoulder["+"][0], shoulder["+"][1])], C["red"], 3)
junction((BUS24_X, shoulder["+"][1]))

# Branch to Elbow +
wire(
    [(BUS24_X, shoulder["+"][1]), (BUS24_X, elbow["+"][1]), elbow["+"]],
    C["red"],
    3,
)
junction((BUS24_X, elbow["+"][1]))

# Branch to Buck IN+ (down the spine then left into buck)
wire(
    [J24, (BUS24_X, buck["IN+"][1]), buck["IN+"]],
    C["red"],
    3,
)
junction((BUS24_X, buck["IN+"][1]))

# ========== GND BUS ==========
# PSU -V → right to BUSGND_X, then down to JGND
wire([psu["-V"], (BUSGND_X, psu["-V"][1]), JGND], C["black"], 4)
junction((BUSGND_X, psu["-V"][1]))
junction(JGND)
label((BUSGND_X + 12, JGND[1] + 10), "GND bus", C["black"])

# Buck IN-
wire([JGND, (BUSGND_X, buck["IN-"][1]), buck["IN-"]], C["black"], 3)
junction((BUSGND_X, buck["IN-"][1]))

# Relay GND — route below E-stop (E-stop bottom ~260), above relay mid
# Path: JGND → up along BUSGND to below estop → right under estop → into GND
gnd_to_relay_y = 300  # below E-stop box (ends ~260)
wire(
    [
        JGND,
        (BUSGND_X, gnd_to_relay_y),
        (relay["GND"][0] - 30, gnd_to_relay_y),
        (relay["GND"][0] - 30, relay["GND"][1]),
        relay["GND"],
    ],
    C["black"],
    3,
)
junction((BUSGND_X, gnd_to_relay_y))

# Relay NO ← PSU -V (same ground). Route ABOVE everything then down to NO on right.
no_top_y = 55
no_right_x = relay["NO"][0] + 50
wire(
    [
        (BUSGND_X, gnd_to_relay_y),
        (BUSGND_X, no_top_y),
        (no_right_x, no_top_y),
        (no_right_x, relay["NO"][1]),
        relay["NO"],
    ],
    C["black"],
    3,
)
junction((BUSGND_X, no_top_y))
label((no_right_x + 8, relay["NO"][1] - 16), "NO ← PSU −V", C["black"])

# E-stop A ← GND bus only (black). Horizontal from BUSGND at estop A height.
wire(
    [(BUSGND_X, estop["A"][1]), estop["A"]],
    C["black"],
    3,
)
junction((BUSGND_X, estop["A"][1]))
# Connect that junction down to JGND spine (already on BUSGND_X vertical)
# Ensure vertical continuity: BUSGND already has wire from psu -V through JGND.
# Add segment if needed between estop A height and gnd_to_relay_y / JGND
wire([(BUSGND_X, estop["A"][1]), (BUSGND_X, gnd_to_relay_y)], C["black"], 3)

# Second black from E-stop body to GND (as in source)
estop_gnd2 = (1005, 260)
wire([estop_gnd2, (estop_gnd2[0], gnd_to_relay_y), (BUSGND_X, gnd_to_relay_y)], C["black"], 2)
junction(estop_gnd2)
label((1015, 248), "2nd GND", C["black"])

# ========== E-stop B → Relay IN1 (blue only) ==========
wire(
    [
        estop["B"],
        (estop["B"][0] + 30, estop["B"][1]),
        (estop["B"][0] + 30, relay["IN1"][1]),
        relay["IN1"],
    ],
    C["blue"],
    3,
)
label((1125, relay["IN1"][1] - 18), "E-stop → IN1", C["blue"])

# ========== Relay COM → actuator 0V ==========
wire([relay["COM"], JACTGND], C["black"], 4)
junction(JACTGND)
wire([JACTGND, (JACTGND[0], shoulder["0 V"][1]), shoulder["0 V"]], C["black"], 3)
junction((JACTGND[0], shoulder["0 V"][1]))
wire(
    [(JACTGND[0], shoulder["0 V"][1]), (JACTGND[0], elbow["0 V"][1]), elbow["0 V"]],
    C["black"],
    3,
)
junction((JACTGND[0], elbow["0 V"][1]))
label((1485, JACTGND[1] + 14), "switched 0V", C["black"])

# Annotation
rounded_rect([1220, 370, 1560, 440], 6, "#FFB74D", C["note_bg"], 1)
d.text((1232, 380), "Relay low-side cut:", font=font_term, fill="#E65100")
d.text((1232, 400), "NO tied to PSU −V; COM feeds", font=font_small, fill="#E65100")
d.text((1232, 416), "actuator 0 V returns only.", font=font_small, fill="#E65100")

# ========== Buck OUT → Pi ==========
wire(
    [
        buck["OUT+"],
        (buck["OUT+"][0] + 80, buck["OUT+"][1]),
        (buck["OUT+"][0] + 80, pi["5V (USB-C)"][1]),
        pi["5V (USB-C)"],
    ],
    C["red"],
    3,
)
wire(
    [
        buck["OUT-"],
        (buck["OUT-"][0] + 100, buck["OUT-"][1]),
        (buck["OUT-"][0] + 100, pi["GND"][1]),
        pi["GND"],
    ],
    C["black"],
    3,
)
label((700, 700), "5V to Pi", C["red"])

# ========== CAN1 ==========
can_x = 2080
wire(
    [pi["CAN1 H"], (can_x, pi["CAN1 H"][1]), (can_x, elbow["CAN1-H"][1]), elbow["CAN1-H"]],
    C["green"],
    3,
)
wire(
    [
        pi["CAN1 L"],
        (can_x + 22, pi["CAN1 L"][1]),
        (can_x + 22, elbow["CAN1-L"][1]),
        elbow["CAN1-L"],
    ],
    C["purple"],
    3,
)
label((2090, 560), "CAN1  H=green  L=purple", C["green"])

# CAN0 disconnected
wire(
    [shoulder["CAN0-H"], (shoulder["CAN0-H"][0] + 55, shoulder["CAN0-H"][1])],
    C["gray"],
    2,
    dashed=True,
)
wire(
    [shoulder["CAN0-L"], (shoulder["CAN0-L"][0] + 55, shoulder["CAN0-L"][1])],
    C["gray"],
    2,
    dashed=True,
)
d.text((2060, 145), "CAN0 currently", font=font_note, fill=C["gray"])
d.text((2060, 162), "disconnected", font=font_note, fill=C["gray"])

wire([pi["CAN0 H"], (pi["CAN0 H"][0] + 45, pi["CAN0 H"][1])], C["gray"], 2, dashed=True)
wire([pi["CAN0 L"], (pi["CAN0 L"][0] + 45, pi["CAN0 L"][1])], C["gray"], 2, dashed=True)
d.text((1260, 900), "unused / NC", font=font_note, fill=C["gray"])

# ========== LEGEND + SUMMARY ==========
lx, ly = 50, 1100
rounded_rect([lx, ly, lx + 700, ly + 320], 10, C["box"], C["fill"], 2)
d.text((lx + 20, ly + 16), "Legend", font=font_box, fill=C["box"])
items = [
    (C["red"], "Red — +24V DC unswitched (PSU +V)"),
    (C["black"], "Black — Ground / 0V (actuators via relay COM)"),
    (C["blue"], "Blue — E-stop contact B → Relay IN1"),
    (C["brown"], "Brown — AC Line (L)"),
    (C["ac_blue"], "Blue — AC Neutral (N)"),
    (C["pe"], "Green/Yellow dashed — AC PE + Chassis"),
    (C["green"], "Green — CAN H"),
    (C["purple"], "Purple — CAN L"),
    (C["gray"], "Dashed gray — CAN0 disconnected"),
]
for i, (col, txt) in enumerate(items):
    yy = ly + 52 + i * 26
    d.line([(lx + 24, yy + 8), (lx + 72, yy + 8)], fill=col, width=4)
    d.text((lx + 88, yy), txt, font=font_legend, fill=C["box"])

sx, sy = 800, 1100
rounded_rect([sx, sy, sx + 1000, sy + 320], 10, C["box"], C["fill"], 2)
d.text((sx + 20, sy + 16), "Exact connections (source-faithful)", font=font_box, fill=C["box"])
summary = [
    "1. PSU +V → Shoulder +, Elbow +, Relay VCC, Buck IN+",
    "2. PSU −V → Buck IN−, Relay GND, Relay NO, E-stop A, E-stop 2nd GND",
    "3. E-stop B → Relay IN1 (blue only)",
    "4. Relay COM → Shoulder 0 V and Elbow 0 V (switched ground / low-side cut)",
    "5. Buck OUT+ / OUT− → Pi 5V (USB-C) / GND",
    "6. Pi CAN1 H/L → Elbow CAN1-H/L; Shoulder CAN0 open",
    "7. IEC L/N/PE → PSU L/N/PE; PE also → Chassis/Frame",
]
for i, line in enumerate(summary):
    d.text((sx + 20, sy + 55 + i * 32), line, font=font_legend, fill=C["box"])

d.text(
    (50, H - 36),
    "No wires added, removed, or electrically changed from the hand-drawn source — "
    "component placement and routing rearranged for clarity only.",
    font=font_small,
    fill=C["gray"],
)

out1 = "/opt/cursor/artifacts/assets/robot-circuit-schema.png"
out2 = "/workspace/docs/diagrams/robot-circuit-schema.png"
img.save(out1, "PNG")
img.save(out2, "PNG")
print("Saved", out1)
print("Saved", out2)
print("Size", img.size)

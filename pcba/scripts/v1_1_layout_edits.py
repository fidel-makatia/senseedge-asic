"""SenseEdge node board v1.0 -> v1.1 layout edits (KiCad 10 pcbnew API).

Fixes:
  1. UART crossed TX-to-TX: Caravel ser_tx (mprj_io[6]) -> ESP32 RXD0 (pin 30),
     ESP32 TXD0 (pin 31) -> Caravel ser_rx (mprj_io[5]).
  2. USB-C D+/D- routed to ESP32-C3 GPIO19/GPIO18 (pins 27/26, native USB).
  3. BOOT button (SW2) on ESP32 GPIO9; 10k pull-ups on strapping pins GPIO8 (R10)
     and GPIO2 (R11).
  4. Housekeeping-SPI programming header J4 (2x3, 2.54 mm): 3V3, GND,
     mprj_io[1] SDO, mprj_io[2] SDI, mprj_io[3] CSB, mprj_io[4] SCK.
  5. Accelerometer AC coupling: C22 1 uF in series, R12/R13 100k bias to mid-supply
     at the ADC input (high-pass corner 3.2 Hz); sensor-side node renamed ACC_X.
  7. Silkscreen logo "SenseEdge" renamed "SenseEdge2" (identifies a v1.1 board).
  6. J3 (2-pin header in series with the 3.3 V regulator output) replaced by a
     bridged solder jumper JP1 (cut to measure current).

Usage (KiCad 10's bundled Python; FPLIB = KiCad's footprints directory):
  python3 v1_1_layout_edits.py <v1.0 board>.kicad_pcb <out>.kicad_pcb <FPLIB>
Applied to the v1.0 board (git history) it reproduces SenseEdge_AI.kicad_pcb v1.1.
"""
import sys
import pcbnew
from pcbnew import FromMM as M, ToMM

SRC, DST, FPLIB = sys.argv[1], sys.argv[2], sys.argv[3]
b = pcbnew.LoadBoard(SRC)
F, B = pcbnew.F_Cu, pcbnew.B_Cu
V = lambda x, y: pcbnew.VECTOR2I(M(x), M(y))
log = []
TRACKS = list(b.Tracks())
doomed = []


def net(name):
    n = b.FindNet(name)
    if n is None:
        n = pcbnew.NETINFO_ITEM(b, name)
        b.Add(n)
        log.append(f"net + {name}")
    return n


def fp(ref):
    return [f for f in b.GetFootprints() if f.GetReference() == ref][0]


def pad(ref, num):
    return [p for p in fp(ref).Pads() if p.GetNumber() == num][0]


def ppos(ref, num):
    p = pad(ref, num).GetPosition()
    return (ToMM(p.x), ToMM(p.y))


def close(a, b_, tol=0.012):
    return abs(a[0] - b_[0]) < tol and abs(a[1] - b_[1]) < tol


def del_track(netname, a, b_, layer=None):
    hits = []
    for t in TRACKS:
        if t.GetClass() == "PCB_VIA" or t.GetNetname() != netname:
            continue
        s = (ToMM(t.GetStart().x), ToMM(t.GetStart().y))
        e = (ToMM(t.GetEnd().x), ToMM(t.GetEnd().y))
        if (close(s, a) and close(e, b_)) or (close(s, b_) and close(e, a)):
            if layer is None or t.GetLayer() == layer:
                hits.append(t)
    assert len(hits) == 1, (netname, a, b_, len(hits))
    doomed.append(hits[0])
    log.append(f"del trk {netname} {a}->{b_}")


def del_via(netname, at):
    hits = [t for t in TRACKS if t.GetClass() == "PCB_VIA" and t.GetNetname() == netname
            and close((ToMM(t.GetPosition().x), ToMM(t.GetPosition().y)), at)]
    assert len(hits) == 1, (netname, at, len(hits))
    doomed.append(hits[0])
    log.append(f"del via {netname} {at}")


def path(netname, pts, w, layer):
    n = net(netname)
    for a, c in zip(pts, pts[1:]):
        t = pcbnew.PCB_TRACK(b)
        t.SetStart(V(*a)); t.SetEnd(V(*c)); t.SetWidth(M(w)); t.SetLayer(layer); t.SetNet(n)
        b.Add(t)
    log.append(f"trk {netname} {'F' if layer == F else 'B'} {pts}")


def via(netname, at, d=0.45, drill=0.3):
    v = pcbnew.PCB_VIA(b)
    v.SetPosition(V(*at)); v.SetViaType(pcbnew.VIATYPE_THROUGH)
    v.SetLayerPair(F, B)
    try:
        v.SetWidth(M(d))
    except TypeError:
        v.SetWidth(F, M(d))
    v.SetDrill(M(drill)); v.SetNet(net(netname))
    b.Add(v)
    log.append(f"via {netname} {at}")


def place(lib, name, ref, value, at, rot, nets_by_num=None, bom=True):
    f = pcbnew.FootprintLoad(f"{FPLIB}/{lib}.pretty", name)
    assert f, name
    f.SetReference(ref); f.SetValue(value)
    b.Add(f)
    f.SetPosition(V(*at)); f.SetOrientationDegrees(rot)
    if not bom:
        f.SetAttributes(f.GetAttributes() | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
    if nets_by_num:
        for p in f.Pads():
            if p.GetNumber() in nets_by_num:
                p.SetNet(net(nets_by_num[p.GetNumber()]))
    log.append(f"place {ref} {name} {value} at {at} rot {rot}: " +
               ", ".join(f"{p.GetNumber()}@({ToMM(p.GetPosition().x):.3f},{ToMM(p.GetPosition().y):.3f})={p.GetNetname()}" for p in f.Pads()))
    return f


def silk(text, at, size=0.8, rot=0):
    t = pcbnew.PCB_TEXT(b)
    t.SetText(text); t.SetPosition(V(*at)); t.SetLayer(pcbnew.F_SilkS)
    t.SetTextSize(pcbnew.VECTOR2I(M(size), M(size))); t.SetTextThickness(M(0.12))
    t.SetTextAngleDegrees(rot)
    b.Add(t)


# ---------------------------------------------------------------- 1. UART
assert ppos("U1", "30") == ppos("U1", "30")
del_track("mprj_io[5]", (168.313, 106.591), (168.313, 105.322))
del_track("mprj_io[5]", (167.297, 107.607), (168.313, 106.591))
del_track("mprj_io[5]", (167.107, 107.607), (167.297, 107.607))
del_via("mprj_io[5]", (167.297, 107.607))
del_track("mprj_io[6]", (169.113, 105.322), (169.158, 105.367))
del_track("mprj_io[6]", (169.158, 108.071), (169.158, 105.367))
del_track("mprj_io[6]", (169.158, 108.071), (169.202, 108.115))
for num, netname in (("30", "mprj_io[6]"), ("31", "mprj_io[5]")):
    pad("U1", num).SetNet(net(netname))
# Caravel TX (mprj_io[6]) via (169.202,108.115) -> ESP32 RXD0 pin 30
path("mprj_io[6]", [(169.202, 108.115), (168.313, 107.226), ppos("U1", "30")], 0.25, F)
# Caravel RX (mprj_io[5]) bottom diagonal extended, new via, -> ESP32 TXD0 pin 31
path("mprj_io[5]", [(167.107, 107.607), (169.0, 109.5), (170.4, 109.5)], 0.25, B)
via("mprj_io[5]", (170.4, 109.5))
path("mprj_io[5]", [(170.4, 109.5), (170.4, 107.187), (169.113, 105.9), ppos("U1", "31")], 0.25, F)

# ---------------------------------------------------------------- 2. USB D+/D-
for num in ("A6", "B6"):
    pad("J2", num).SetNet(net("USB_DP"))
for num in ("A7", "B7"):
    pad("J2", num).SetNet(net("USB_DN"))
pad("U1", "27").SetNet(net("USB_DP"))   # GPIO19 = USB_D+
pad("U1", "26").SetNet(net("USB_DN"))   # GPIO18 = USB_D-
W = 0.2
# connector fan-out (top)
path("USB_DN", [(124.2, 109.86), (125.45, 109.86), (125.45, 110.94)], W, F)          # B7
path("USB_DN", [(124.2, 110.94), (125.45, 110.94), (125.95, 110.44), (126.95, 110.44)], W, F)  # A7
via("USB_DN", (126.95, 110.44))
path("USB_DP", [(124.2, 110.403), (124.85, 110.403)], W, F)                           # A6
via("USB_DP", (124.85, 110.403))
path("USB_DP", [(124.2, 111.45), (126.1, 111.45)], W, F)                              # B6
via("USB_DP", (126.1, 111.45))
# bottom run to the ESP32
path("USB_DP", [(124.85, 110.403), (126.1, 111.45)], W, B)
path("USB_DP", [(126.1, 111.45), (126.5, 111.85), (126.5, 119.8), (167.913, 119.8), (167.913, 113.3)], W, B)
path("USB_DN", [(126.95, 110.44), (127.3, 110.79), (127.3, 119.0), (167.113, 119.0), (167.113, 114.0)], W, B)
via("USB_DP", (167.913, 113.3))
via("USB_DN", (167.113, 114.0))
# ESP32 end (top)
path("USB_DP", [ppos("U1", "27"), (165.913, 106.0), (167.913, 108.0), (167.913, 113.3)], W, F)
path("USB_DN", [ppos("U1", "26"), (165.113, 106.25), (167.113, 108.25), (167.113, 114.0)], W, F)

# ---------------------------------------------------------------- 3. BOOT + strapping pull-ups
place("Button_Switch_SMD", "SW_SPST_B3U-1000P", "SW2", "B3U-1000P", (160.5, 107.3), 0,
      {"1": "GND", "2": "NetR3_2"})
sw2 = {p.GetNumber(): (ToMM(p.GetPosition().x), ToMM(p.GetPosition().y)) for p in fp("SW2").Pads()}
assert abs(sw2["2"][0] - 162.2) < 0.01, sw2
path("NetR3_2", [sw2["2"], (162.2, 103.422)], 0.25, F)
place("Resistor_SMD", "R_0402_1005Metric", "R10", "RC0402FR-0710KL", (161.9, 102.4), 0,
      {"1": "3V3", "2": "ESP_IO8"})
pad("U1", "22").SetNet(net("ESP_IO8"))
path("ESP_IO8", [ppos("R10", "2"), (162.63, 102.622), ppos("U1", "22")], 0.2, F)
path("3V3", [ppos("R10", "1"), (159.677, 102.4)], 0.25, F)
place("Resistor_SMD", "R_0402_1005Metric", "R11", "RC0402FR-0710KL", (169.4, 89.3), 0,
      {"1": "ESP_IO2", "2": "3V3"})
pad("U1", "5").SetNet(net("ESP_IO2"))
path("ESP_IO2", [ppos("R11", "1"), (168.695, 89.7), (168.695, 91.9), (169.113, 92.32), ppos("U1", "5")], 0.2, F)
path("3V3", [ppos("R11", "2"), (169.7, 90.3)], 0.25, F)

# ---------------------------------------------------------------- 4. programming header J4
j4 = place("Connector_PinHeader_2.54mm", "PinHeader_2x03_P2.54mm_Vertical", "J4", "61300621121",
           (129.0, 89.74), 90)
want = {(129.0, 89.74): "3V3", (129.0, 87.2): "GND",
        (131.54, 87.2): "GPIO4", (134.08, 87.2): "GPIO3",
        (131.54, 89.74): "mprj_io[2]", (134.08, 89.74): "mprj_io[1]"}
got = {}
for p in j4.Pads():
    xy = (round(ToMM(p.GetPosition().x), 2), round(ToMM(p.GetPosition().y), 2))
    match = [k for k in want if close(k, xy, 0.02)]
    assert len(match) == 1, (p.GetNumber(), xy)
    p.SetNet(net(want[match[0]]))
    got[p.GetNumber()] = (xy, want[match[0]])
log.append(f"J4 pins: {sorted(got.items())}")
path("3V3", [(129.0, 89.74), (129.0, 94.544)], 0.3, F)
via("mprj_io[1]", (141.1, 96.304))
path("mprj_io[1]", [(141.1, 96.304), (141.1, 91.0), (139.85, 89.74), (134.08, 89.74)], 0.25, B)
via("mprj_io[2]", (141.05, 98.844))
path("mprj_io[2]", [(141.05, 98.844), (140.3, 98.094), (140.3, 91.4), (140.0, 91.1), (131.54, 91.1), (131.54, 89.74)], 0.25, B)
path("GPIO3", [(134.08, 87.2), (156.75, 87.2), (156.75, 101.3), (157.9, 102.45), (157.9, 104.05), (158.28, 104.432)], 0.25, B)
path("GPIO4", [(131.54, 87.2), (131.54, 85.6), (157.4, 85.6), (157.4, 100.876), (158.407, 100.876)], 0.25, B)

# ---------------------------------------------------------------- 5. AC coupling
acc = net("ACC_X")
pad("R2", "1").SetNet(acc)
pad("C8", "2").SetNet(acc)
for a, c in (((126.164, 97.193), (126.314, 97.043)), ((126.314, 97.043), (126.314, 96.363)),
             ((126.314, 96.363), (127.008, 95.669)), ((127.008, 95.669), (127.038, 95.669))):
    hits = [t for t in TRACKS if t.GetClass() != "PCB_VIA" and t.GetNetname() == "INP" and
            ((close((ToMM(t.GetStart().x), ToMM(t.GetStart().y)), a) and close((ToMM(t.GetEnd().x), ToMM(t.GetEnd().y)), c)) or
             (close((ToMM(t.GetStart().x), ToMM(t.GetStart().y)), c) and close((ToMM(t.GetEnd().x), ToMM(t.GetEnd().y)), a)))]
    assert len(hits) == 1, (a, c)
    hits[0].SetNet(acc)
del_track("INP", (126.164, 97.193), (133.49, 97.193))
place("Capacitor_SMD", "C_0603_1608Metric", "C22", "CL10B105KO8NNNC", (130.0, 97.193), 0,
      {"1": "ACC_X", "2": "INP"})
path("ACC_X", [(126.164, 97.193), ppos("C22", "1")], 0.4, F)
path("INP", [ppos("C22", "2"), (133.49, 97.193)], 0.4, F)
r12 = place("Resistor_SMD", "R_0402_1005Metric", "R12", "RC0402FR-07100KL", (133.0, 96.0), 90)
top, bot = sorted(r12.Pads(), key=lambda p: p.GetPosition().y)
top.SetNet(net("3V3")); bot.SetNet(net("INP"))
path("3V3", [(ToMM(top.GetPosition().x), ToMM(top.GetPosition().y)), (133.0, 94.544)], 0.25, F)
path("INP", [(ToMM(bot.GetPosition().x), ToMM(bot.GetPosition().y)), (133.0, 97.193)], 0.25, F)
r13 = place("Resistor_SMD", "R_0402_1005Metric", "R13", "RC0402FR-07100KL", (132.1, 98.25), 90)
top, bot = sorted(r13.Pads(), key=lambda p: p.GetPosition().y)
top.SetNet(net("INP")); bot.SetNet(net("GND"))
path("INP", [(ToMM(top.GetPosition().x), ToMM(top.GetPosition().y)), (132.1, 97.193)], 0.25, F)

# ---------------------------------------------------------------- 6. J3 -> bridged solder jumper JP1
doomed.append(fp("J3")); log.append("del J3")
jp = place("Jumper", "SolderJumper-2_P1.3mm_Bridged_RoundedPad1.0x1.5mm", "JP1", "3V3 link (cut to measure)",
           (135.801, 110.02), 90, bom=False)
up, dn = sorted(jp.Pads(), key=lambda p: p.GetPosition().y)
up.SetNet(net("3V3")); dn.SetNet(net("NetC19_2"))
path("3V3", [(135.801, 108.75), (ToMM(up.GetPosition().x), ToMM(up.GetPosition().y))], 0.4, F)
path("NetC19_2", [(135.801, 111.29), (ToMM(dn.GetPosition().x), ToMM(dn.GetPosition().y))], 0.4, F)

# ---------------------------------------------------------------- silkscreen
# J4 legend: columns x=129.0 / 131.54 / 134.08, rows y=87.2 (top) / 89.74 (bottom)
silk("GND", (126.2, 87.2), 0.8); silk("3V3", (126.2, 89.74), 0.8)
silk("SCK CSB", (138.4, 87.2), 0.8); silk("SDI SDO", (138.4, 89.74), 0.8)
silk("BOOT", (160.5, 107.3), 0.75, 90)          # between SW2's pads
silk("v1.1", (143.5, 87.6), 0.8)
# board marking: "SenseEdge" logo text -> "SenseEdge2" so a v1.1 board is identifiable on sight
logo = [d for d in b.GetDrawings() if d.GetClass() == "PCB_TEXT" and d.GetText() == "SenseEdge"]
assert len(logo) == 1, len(logo)
logo[0].SetText("SenseEdge2")
log.append("silk SenseEdge -> SenseEdge2")
for ref in ("R10", "R11", "R12", "R13", "C22", "SW2"):
    fp(ref).Reference().SetVisible(False)
fp("C6").SetValue("CL05B332KA5VPNC")   # was blank; part per the v1.0 pick-and-place
fp("R1").Reference().SetPosition(V(167.3, 89.1))
fp("J4").Reference().SetPosition(V(141.3, 88.6))
fp("C11").Reference().SetPosition(V(134.0, 93.0))

for item in doomed:
    b.Remove(item)
pcbnew.ZONE_FILLER(b).Fill(b.Zones())
b.Save(DST)
print("\n".join(log))

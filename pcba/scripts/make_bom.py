"""Write the SenseEdge node BOM from the layout (the authoritative source).

Usage (KiCad 10's bundled Python): python3 make_bom.py SenseEdge_AI.kicad_pcb senseedge_bom.csv
"""
import sys, csv, re, collections
import pcbnew

PARTS = {  # MPN (footprint Value) -> (manufacturer, description)
    "Edge AI PM v1": ("ChipFoundry (CI2605 shuttle)", "SenseEdge Caravel ASIC, QFN-64 9x9 mm"),
    "ADXL326BCPZ-RL7": ("Analog Devices", "Accelerometer, 3-axis analog, +/-16 g, LFCSP-16 4x4 mm"),
    "MCP3201T-CI/SN": ("Microchip", "ADC, 12-bit, 100 kS/s, SPI, SOIC-8"),
    "ESP32-C3-MINI-1-N4": ("Espressif", "Wi-Fi/BLE module, ESP32-C3, 4 MB flash"),
    "W25Q32JVSSIQ": ("Winbond", "SPI NOR flash, 32 Mbit, SOIC-8 208 mil"),
    "ECS-2520S33-200-FN-TR": ("ECS Inc.", "Oscillator, 20 MHz, 3.3 V CMOS, 2.5x2.0 mm"),
    "AP2112K-3.3TRG1": ("Diodes Inc.", "LDO, 3.3 V, 600 mA, SOT-23-5"),
    "MIC5232-1.8YD5": ("Microchip", "LDO, 1.8 V, TSOT-23-5"),
    "UJ20-C-H-G-SMT-1-P16-TR": ("Same Sky (CUI)", "USB-C receptacle, USB 2.0, 16-pin SMT"),
    "1825910-6": ("TE Connectivity", "Tactile switch, 6x6 mm THT (RESET)"),
    "B3U-1000P": ("Omron", "Tactile switch, 3.0x2.5 mm SMD (BOOT, ESP32 GPIO9)"),
    "61300621121": ("Wurth Elektronik", "Pin header, 2x3, 2.54 mm, THT (housekeeping SPI)"),
    "APTF1616LSEKJ3ZGKQBC": ("Kingbright", "LED, RGB, 1.6x1.6 mm"),
    "RC0402FR-075K1L": ("Yageo", "Resistor 5.1 kOhm 1% 0402 (USB-C CC pull-down)"),
    "RC0402FR-07100RL": ("Yageo", "Resistor 100 Ohm 1% 0402"),
    "RC0402FR-0710KL": ("Yageo", "Resistor 10 kOhm 1% 0402 (ESP32 strapping pull-up)"),
    "RC0402FR-07100KL": ("Yageo", "Resistor 100 kOhm 1% 0402 (ADC input bias)"),
    "CRGCQ0603J10K": ("TE Connectivity", "Resistor 10 kOhm 5% 0603"),
    "RC0603FR-07330RL": ("Yageo", "Resistor 330 Ohm 1% 0603 (LED)"),
    "CL10E104KC8VPNC": ("Samsung", "Capacitor 100 nF 100 V X8L 0603"),
    "0402B104K160CT": ("Walsin", "Capacitor 100 nF 16 V X7R 0402"),
    "CL05B332KA5VPNC": ("Samsung", "Capacitor 3.3 nF 25 V X7R 0402 (accelerometer bandwidth)"),
    "C0805X103K1GECAUTO": ("KEMET", "Capacitor 10 nF 100 V C0G 0805"),
    "GRM155R61A106ME11D": ("Murata", "Capacitor 10 uF 10 V X5R 0402"),
    "CL10B105KO8NNNC": ("Samsung", "Capacitor 1 uF 16 V X7R 0603 (accelerometer AC coupling)"),
}
b = pcbnew.LoadBoard(sys.argv[1])
groups = collections.OrderedDict()
for f in b.GetFootprints():
    ref = f.GetReference()
    if not ref or f.GetAttributes() & pcbnew.FP_EXCLUDE_FROM_BOM:
        continue
    key = (f.GetValue(), f.GetFPID().GetLibItemName().wx_str())
    groups.setdefault(key, []).append(ref)
nat = lambda r: (re.sub(r"\d", "", r), int(re.sub(r"\D", "", r) or 0))
rows = []
for (val, fpn), refs in groups.items():
    assert val in PARTS, f"no BOM entry for {val} ({refs})"
    mfr, desc = PARTS[val]
    refs.sort(key=nat)
    rows.append((nat(refs[0]), [" ".join(refs), len(refs), mfr, val, fpn, desc]))
rows.sort()
with open(sys.argv[2], "w", newline="") as fh:
    w = csv.writer(fh)
    w.writerow(["References", "Quantity", "Manufacturer", "MPN", "Footprint", "Description"])
    for _, r in rows:
        w.writerow(r)
print(sum(r[1] for _, r in rows), "parts in", len(rows), "lines")

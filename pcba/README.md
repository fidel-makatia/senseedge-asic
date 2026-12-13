# SenseEdge PCBA Design

Compact sensor node PCB for the SenseEdge predictive maintenance system.

**Current revision: v1.1** (December 2026). `SenseEdge_AI.kicad_pcb` is the
authoritative design; the BOM, pick-and-place and fabrication files in
`fab_v1.1/` are generated from it. v1.0 (the Altium-generated outputs in
`gerbers/`, `drills/`, `assembly/`) had a crossed UART and no way to program
either processor in circuit; see `PCB_AUDIT.md` for what changed and why.

**How to tell the boards apart:** a v1.1 board reads **SenseEdge2** (bottom-left)
and **v1.1** (next to J4) on the top silkscreen; a v1.0 board reads
**SenseEdge** and has no J4 header.

**Already built a v1.0 board?** See [plan_b_v1_0/README.md](plan_b_v1_0/README.md): ESP32 bridge firmware with the UART swap done in software, Wi-Fi console and updates, and the bodge points for programming Caravel and the ESP32.

`senseedge.kicad_sch` and `schematic_connections.md` predate the layout and
are **not** in sync with it (the schematic still shows an ADXL1002).

## Board Specifications

| Parameter | Value |
|---|---|
| Dimensions | 65.0 mm x 41.6 mm (chamfered corners) |
| Layers | 2-layer FR4, 1.6 mm, GND pour on both layers |
| Copper | 1 oz (35 um) |
| Surface Finish | HASL or ENIG |
| Min Trace/Space | 0.2 mm / 0.2 mm |
| Vias | 0.45 mm pad / 0.3 mm drill (signal) |
| Mounting | 4x M3 through-holes at corners |

## Component Reference Designators

| Ref | Part | Package | Description |
|---|---|---|---|
| U3 | Caravel ASIC (SenseEdge) | QFN-64 | FFT + NN inference engine |
| U2 | ADXL326BCPZ-RL7 | 16-LFCSP (4x4mm) | 3-axis ±16g analog accelerometer (X axis used) |
| J1 | MCP3201T-CI/SN | SOIC-8 | 12-bit SPI ADC |
| U1 | ESP32-C3-MINI-1-N4 | Module | Wi-Fi/BLE, USB 2.0 device |
| U4 | W25Q32JVSSIQ | SOIC-8 | 32 Mbit SPI flash (Caravel boot) |
| Y1 | ECS-2520S33-200-FN-TR | 2.5x2.0mm | 20 MHz CMOS oscillator |
| U6 | AP2112K-3.3TRG1 | SOT-23-5 | 3.3V LDO regulator |
| U5 | MIC5232-1.8YD5 | TSOT-23-5 | 1.8V LDO regulator |
| J2 | UJ20-C-H-G-SMT-1-P16-TR | SMD | USB-C: 5 V power + USB 2.0 data to the ESP32 |
| J4 | 61300621121 | 2x3 2.54 mm THT | Caravel housekeeping-SPI programming header (v1.1) |
| JP1 | solder jumper, bridged | PCB | 3.3 V regulator output to the 3.3 V rail (v1.1, replaces J3) |
| SW1 | 1825910-6 | 6x6mm | RESET (Caravel resetb) |
| SW2 | B3U-1000P | 3.0x2.5mm SMD | BOOT (ESP32 GPIO9 to GND) (v1.1) |
| D1 | APTF1616LSEKJ3ZGKQBC | 1616 | RGB LED (status/alarm) |

## Signal Path

```
ADXL326 X (U2) -> R2 100R / C8 3.3nF -> C22 1uF -> MCP3201 IN+ (J1) -> [SPI] -> Caravel (U3)
                  (bandwidth ~1.5 kHz)   (AC coupling;  R12/R13 100k            mprj_io[0:2]
                                          bias IN+ to 1.65 V, HP 3.2 Hz)             |
                                                                  UART mprj_io[5:6]  v
                                                                   ESP32-C3 (U1) -> Wi-Fi/BLE
```

The AC coupling (v1.1) removes the accelerometer's zero-g offset and any
gravity component and centres the ADC input at mid-scale (1.65 V, ratiometric
with VREF = 3.3 V). Rev. A silicon credits a DC term to the high band and wraps
samples beyond ±1024 codes of mid-scale, so the signal must arrive centred.

## Power

- **USB-C** (J2) provides 5V input (5.1 kΩ CC pull-downs: power sink)
- **AP2112K-3.3** (U6) -> **JP1** -> 3.3V rail for ADC, accelerometer, ESP32, and Caravel VDDIO/VDDA.
  JP1 is bridged in copper; cut the bridge to insert an ammeter, re-bridge with solder.
- **MIC5232-1.8** (U5) regulates the 3.3V rail to 1.8V for the Caravel core and user-area supplies

## Clock

- **ECS-2520S33-200-FN-TR** (Y1) — 20 MHz CMOS oscillator → U3 clock input (no load caps needed)

## Communication

| Link | Caravel | ESP32-C3 |
|---|---|---|
| UART, Caravel to ESP32 | mprj_io[6] `ser_tx` (U3.25) | RXD0, pin 30 |
| UART, ESP32 to Caravel | mprj_io[5] `ser_rx` (U3.23) | TXD0, pin 31 |
| USB 2.0 FS (v1.1) | — | GPIO19 D+ (pin 27), GPIO18 D− (pin 26) to J2 A6/B6, A7/B7 |

- **Alarm GPIO** (mprj_io[3]) drives RGB LED (D1) via R6
- **Status GPIO** (mprj_io[4]) drives RGB LED (D1) via R5
- ESP32 strapping: GPIO9 10 kΩ pull-up (R3) + BOOT button SW2; GPIO8 (R10) and
  GPIO2 (R11) 10 kΩ pull-ups (v1.1; both float otherwise).

## Programming

**ESP32-C3 (U1)** — over USB-C, through the chip's built-in USB-Serial/JTAG
(`esptool.py --chip esp32c3 --port <usb-cdc port> write_flash ...`). If the port
does not enumerate (e.g. application firmware reassigned GPIO18/19), hold
**SW2 BOOT**, plug in USB (or press reset), release.

**Caravel boot flash (U4)** — through the housekeeping SPI on **J4**, with an
FT232H-class adapter and the Caravel flash tools (`caravel_hkflash.py`).
J4 pinout (top view, pin 1 = square pad, bottom-left):

| | col 1 | col 2 | col 3 |
|---|---|---|---|
| top row | 2: GND | 4: SCK (mprj_io[4]) | 6: CSB (mprj_io[3]) |
| bottom row | 1: 3V3 | 3: SDI (mprj_io[2]) | 5: SDO (mprj_io[1]) |

SDI/SDO are named from Caravel's side (SDI = into Caravel). The same pads carry
the ADC CS/SCLK and the LED drives during normal operation; the ADC and LEDs
are harmless loads during programming. The application firmware later hands
mprj_io[0:4] to the user project and disables the housekeeping SPI (silicon
test plan), so reflashing a board that is already running depends on the pads
returning to their housekeeping defaults while SW1 holds the chip in reset:
check this once at bring-up (`TESTPROTOCOL.md`, Stage 1b) before relying on it.

## Connectors

| Ref | Part | Purpose |
|---|---|---|
| J2 | UJ20-C-H-G-SMT-1-P16-TR | USB-C power input (5V) and ESP32 USB data |
| J4 | 61300621121 | Caravel housekeeping SPI (flash programming) |

## Assembly Notes

1. Solder QFN-64 (U3 — Caravel ASIC) first using reflow or hot air
2. Place remaining SMD components (U1, U2, U4, U5, U6, J1, SW2)
3. Reflow all SMD components
4. Hand-solder through-hole parts: SW1, J4 (J2 is SMD with through-hole shell pegs)
5. JP1 needs no part (bridged in copper)
6. Clean flux residue before conformal coating

## Estimated BOM Cost

| Quantity | Total BOM |
|---|---|
| 1 unit | ~$24.20 (v1.0 estimate) |
| 100 units | ~$13.15 (v1.0 estimate) |

(Excludes Caravel ASIC — sponsored by ChipFoundry.) v1.1 adds SW2, J4, C22 and
four resistors; re-quote from `senseedge_bom.csv` before ordering.

## Output Files

| Path | Contents |
|---|---|
| `senseedge_bom.csv` | v1.1 BOM, generated from the layout by `scripts/make_bom.py` |
| `fab_v1.1/gerbers/`, `fab_v1.1/drill/` | v1.1 Gerbers (with job file) and Excellon drill + drill map (KiCad 10.0.8) |
| `fab_v1.1/SenseEdge_v1.1_fab.zip` | Gerbers + drill in one archive for the board house |
| `fab_v1.1/assembly/` | v1.1 pick-and-place (mm, origin = board lower-left) and BOM |
| `fab_v1.1/preview_*.png` | Copper + silkscreen renders |
| `scripts/v1_1_layout_edits.py` | The v1.0 -> v1.1 layout edits as a pcbnew script (reviewable record of the change) |
| `gerbers/`, `drills/`, `assembly/` | **v1.0** outputs (Altium), kept as the record of the first build — do not order from them |

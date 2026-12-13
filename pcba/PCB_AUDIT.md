# SenseEdge PCBA — audit

## v1.1 re-audit (December 2026) — supersedes the v1.0 verdict below

The July verdict ("will work") was reached partly against the BOM, not the
copper. Checking the netlist extracted from `SenseEdge_AI.kicad_pcb` against
the part datasheets found two defects that stop the v1.0 node from working
and one that breaks the analog assumptions of Rev. A silicon. All are fixed in
v1.1; the edits are recorded as a script in `scripts/v1_1_layout_edits.py`.

| # | v1.0 defect (layout) | Consequence | v1.1 fix |
|---|---|---|---|
| 1 | UART crossed: Caravel `ser_tx` (mprj_io[6]) on ESP32 **TXD0** (pin 31), `ser_rx` (mprj_io[5]) on **RXD0** (pin 30) | Two outputs drive each other; no data in either direction | mprj_io[6] -> RXD0 (pin 30), TXD0 (pin 31) -> mprj_io[5]. (On a v1.0 board: swap the pins in ESP32 firmware with `uart_set_pin`, TX = GPIO20, RX = GPIO21.) |
| 2a | USB-C D+/D− not connected; ESP32 UART0 goes only to Caravel; GPIO9 pulled up with no button | ESP32 cannot be programmed in circuit | J2 A6/B6 -> GPIO19 (D+), A7/B7 -> GPIO18 (D−), USB-Serial/JTAG; BOOT button SW2 on GPIO9; 10 kΩ pull-ups on strapping pins GPIO8 (R10) and GPIO2 (R11), which floated |
| 2b | Caravel housekeeping SPI pads (mprj_io[1:4]) go only to the ADC and LEDs, no header | Caravel boot flash cannot be programmed in circuit; without firmware the ADC pads are never configured | J4 2x3 header: 3V3, GND, SDO/SDI/CSB/SCK |
| 3 | Accelerometer DC-coupled to the ADC | Rev. A credits DC to the high band and wraps beyond ±1024 codes; the ADXL326 zero-g output may sit off mid-supply, plus gravity on the measured axis | C22 1 µF in series, R12/R13 100 kΩ bias at the ADC input (1.65 V, ratiometric with VREF); high-pass 3.2 Hz |
| 4 | J3 2-pin header in series with the 3.3 V regulator output, no shunt in the BOM | Board dead unless a jumper is fitted | JP1 bridged solder jumper (cut to measure current) |

Also corrected: `senseedge_bom.csv` regenerated from the layout (the old BOM
listed an ADXL1002, AP2112K-1.8, a 25 MHz crystal with load caps, an M12
connector and designators that matched nothing on the board); C6 value filled
in; board dimensions in `README.md` (65.0 x 41.6 mm, not 45 x 35 mm).

**Checks on v1.1:** KiCad 10.0.8 DRC — 0 unconnected items, no new errors or
warnings against v1.0 except one cosmetic silkscreen overlap (BOOT label inside
SW2's outline). The one remaining error is inherited from the ESP32 module
footprint (two unnumbered centre-pad segments 0 mm apart, no net) and is
inside the module's own land pattern. Every changed net was listed pad by pad
before and after the edit.

**Not verified (check before ordering):**
- **Caravel QFN-64 pinout.** The footprint `senseedge_chip` is custom; its pin
  order matches `schematic_connections.md`, but nothing in the repositories
  traces it to ChipFoundry's package drawing for CI2605. A wrong pin order
  would outweigh everything above.
- MIC5232 output capacitance: the 1.8 V rail has 100 nF ceramics only; compare
  with the datasheet's minimum output capacitor for stability.
- AP2112K input: 100 nF on VBUS only; consider bulk capacitance for the
  ESP32's Wi-Fi current bursts.
- D1 polarity: its common pin is tied to GND (common cathode assumed); confirm
  for APTF1616LSEKJ3ZGKQBC.
- USB D+/D− have no ESD protection and run 0.2 mm, single-ended spacing, on
  the bottom layer across the board — acceptable for 12 Mb/s full speed on a
  lab node.

---

## v1.0 audit (July 2026)

Reviewed against the Caravel electrical contract and the design files in this
folder. **Verdict: the board as laid out in `SenseEdge_AI.kicad_pcb` will
work** — power, reset, boot flash, clock, and the analog sense chain are all
electrically correct. There is **one must-fix documentation hazard** (the BOM
and two markdown notes disagree with the layout on the clock and the
accelerometer part); assemble to the **layout**, not the stale BOM text.
*(Superseded: see the v1.1 re-audit above.)*

### Will it work? — yes, with the reconciliations below

| Subsystem | Status | Notes |
|---|---|---|
| 3.3 V rail (AP2112K-3.3) | OK | feeds vdda/vddio/analog; 600 mA ≫ need |
| 1.8 V rail (AP2112K-1.8) | OK | feeds vccd core; separate LDO, good *(the layout has a MIC5232-1.8)* |
| Decoupling | OK | 100 nF per Caravel power pin + 10 µF bulk per rail |
| Reset (RESETB) | OK | 10 kΩ pull-up + 100 nF + button = valid POR |
| Boot flash (W25Q32) | OK | on flash_csb/clk/io0/io1 — Caravel boots from it |
| Clock | **MUST VERIFY** | layout = 20 MHz **active oscillator** (correct); BOM/notes say 25 MHz **crystal** (wrong — see below) |
| Sense chain | OK (verify part) | analog accel → anti-alias RC → MCP3201 ADC → SPI → mprj_io[0/1/2] |
| USB-C power | OK | 5.1 kΩ CC1/CC2 pulldowns = compliant power sink |
| EPAD | OK | thermal pad to ground plane with vias |

### MUST-FIX #1 — clock: active oscillator, not a crystal, at 20 MHz

Caravel's `clock` pin is a **CMOS clock input**; it has **no on-chip crystal
oscillator (Pierce) amplifier**. A bare 2-pin crystal + load caps on that pin
**will not oscillate and the chip will not run.** It must be driven by an
**active oscillator**.

- The **PCB layout is correct**: it places `ECS-2520S33-200-FN-TR`, a 20 MHz
  CMOS oscillator. Assemble this part.
- The **BOM (`senseedge_bom.csv`) is wrong**: it lists `Y1 = ABM3B-25.000MHZ`
  (a 25 MHz passive crystal) with 22 pF load caps `C11/C12`. Populating that
  bricks the clock. It is also **25 MHz > the 20 MHz static-timing sign-off**,
  so even an active 25 MHz part would risk setup violations.
  *(Fixed in v1.1: BOM regenerated from the layout.)*
- `schematic_connections.md` is internally contradictory (pin 2 text says the
  20 MHz ECS oscillator; a later note says "Y1 (25 MHz) crystal + 22 pF").

**Action:** confirm the assembly BOM populates the **ECS-2520S33-200 (20 MHz
oscillator)**; delete `C11/C12` 22 pF load-cap entries if the footprint is the
3-pad oscillator; drive `clock` at **≤ 20 MHz**.

### MUST-FIX #2 — accelerometer part number is inconsistent

The docs name three different accelerometers: `ADXL1002` (±50 g, BOM),
`ADXL326` (±16 g, schematic_connections U2), `ADXL1002` again elsewhere. All
are analog-output MEMS and electrically drop into the same ADC front end, but
the **sensitivity (mV/g) and full-scale differ**, which changes the feature
scaling the NN was trained on. **Action:** pick one part, confirm its
sensitivity, and match the feature-extraction assumptions / retraining to it.
*(v1.1: the layout's ADXL326BCPZ-RL7 is the part; the BOM now agrees. The
KiCad schematic still shows an ADXL1002.)*

### MUST-FIX #3 — reference-designator drift between documents

`senseedge_bom.csv` and `schematic_connections.md` assign U1/U2/U3/J1 to
different components (e.g. Caravel is `U1` in the BOM but `U3` in the
connections doc; the ADC is `U2` in the BOM but `J1` in the connections doc).
This will confuse an assembly house. **Action:** regenerate the BOM and the
connections table from the single authoritative `SenseEdge_AI.kicad_pcb` so
all three agree, before releasing to assembly. *(v1.1: BOM regenerated.)*

### Lower-priority checks

- Anti-alias RC (100 Ω + 100 nF ≈ 16 kHz corner) is fine for a ≤ few-kHz
  vibration band at ≤ 100 kSPS; confirm it matches your target band.
  *(The layout has 3.3 nF, not 100 nF, with the ADXL326's internal 32 kΩ:
  bandwidth ≈ 1.5 kHz.)*
- Confirm the ADC `VREF = 3.3 V` matches the accelerometer's output swing so
  the full code range is used.
- Confirm `mprj_io` mapping on the board matches the RTL pin plan
  (`io[0]`=MISO in, `io[1]`=SPI_CLK out, `io[2]`=CS out, `io[3]`=ALARM,
  `io[4]`=STATUS) — the RTL drives exactly these.

See `TESTPROTOCOL.md` for the ordered bring-up and functional test sequence.

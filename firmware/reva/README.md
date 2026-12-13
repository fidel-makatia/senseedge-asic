# SenseEdge firmware for Rev. A silicon

`senseedge_reva_fw.c` is the management-core firmware for the **taped-out chip** (Rev. A,
RTL commit `87b075d`). Use it on every board, v1.0 or v1.1, that carries a Rev. A part.
`firmware/senseedge_fw.c` is for the corrected RTL (Rev. B, FPGA) and does **not** work on Rev. A.

## What the chip does and what the firmware does

| Stage | Rev. A hardware | Firmware |
|---|---|---|
| ADC capture | Works, but stores `2*(code-2048) + B1`: gain 2, wraps when the code is 1024 or more from mid-scale | Halves the bins |
| 64-point FFT | Correct | Reads the 32 bins over Wishbone every window |
| 8 features | One cycle late: index j gets bin j+1, bin 1 is lost, DC lands in the high band | Recomputes the designed features from the bins (`reva_classifier.h`) |
| 8-16-4 network | Unprogrammable (22 of 212 weights reachable) | Runs the network in C with the trained weights |
| Alarm | Acts on the meaningless hardware class | Runs `alarm_logic.v`'s rule in C and drives the alarm pad (3) and LED (4) itself |

The chip still paces everything: the firmware waits for the chip's decision flag, reads the bins
and classifies before the next window's FFT starts (one window, 2240 (D+1) clocks later: 28 ms at
the default D = 249). The pipeline is never paused. An overrun check after each read discards a
window if an FFT started during the read.

## Verification (no silicon yet)

`verilog/dv/reva_fw/run_reva_check.py` simulates the taped-out RTL in iverilog with a testbench
(`tb_reva_bus.v`) that drives Wishbone in the same sequence as this firmware. It checks:

- the capture, FFT and chip-feature models against the RTL, window by window;
- the C classifier (host build of `reva_classifier.h`) against `verilog/dv/audit/ref_models.py`
  (`features`, `nn_infer`, `alarm_model`), bit for bit;
- the decisions on Rev. A against the corrected Rev. B chain on replay recordings.

The results are in `verilog/dv/reva_fw/reva_check.json` and summarised below.

**RTL (254 windows: 96 synthetic corner cases, 158 replay windows, read over the bus):**
zero mismatches in the capture model, the bins, and the chip's own features. Zero overruns.

**Firmware arithmetic:** the host build of `reva_classifier.h` equals `ref_models.py` bit for bit
(features, hidden and output accumulators, class, confidence, alarm) in all three modes:
DC kept, DC dropped, and no gain compensation.

**Decisions on the replay recordings, Rev. A firmware vs the corrected Rev. B chain**
(all windows; the weights trained for each set; DC kept):

| Recording | Windows | Wrap on Rev. A | Agreement, no-wrap windows | Agreement, all | Accuracy Rev. B | Accuracy Rev. A |
|---|---|---|---|---|---|---|
| MaFaulDa, D = 249 | 343,376 | 25.2 % | 99.2 % | 94.2 % | 70.2 % | 66.7 % |
| CWRU, D = 249 | 14,234 | 15.9 % | 99.4 % | 87.9 % | 71.5 % | 62.0 % |
| MaFaulDa, half-swing input | 343,376 | 5.6 % | | 98.7 % | 70.2 % | **70.2 %** |
| CWRU, half-swing input | 14,234 | 3.5 % | | 96.7 % | 71.5 % | **69.1 %** |

Reading the table:

- **When the input stays inside codes 1024–3071 (1.65 V ± 0.825 V at the ADC), the firmware
  classifier is Rev. B to within 1 %.** The small residue comes from the halving and from the
  stray B1 bit in the Rev. A sample.
- **All the loss is wrap.** The recordings were scaled so the healthy signal reaches 512 codes,
  and loud fault windows go past 1024 codes, which Rev. A folds over.
- **Halving the analog swing before the ADC** (and building with `REVA_FLAGS=REVA_NO_GAIN_COMP`,
  or sending `g`) makes Rev. A see what Rev. B sees at full swing. That recovers the accuracy.
  The remaining wraps are samples that were already clipped at the ADC rails in the recordings.
- **Dropping the DC bin costs 3–6 % agreement on these recordings**, because the weights were
  trained with it. Use it only on the v1.0 board, where the accelerometer's static offset reaches
  the ADC.

The firmware itself was cross-compiled for rv32i (no warnings, about 6 KB of code, no multiply or
divide helpers). It has **not** run in the Caravel co-simulation, because that environment is no
longer on this machine. The register sequence it uses is the one the testbench checks.

## Build and options

Build it like `senseedge_fw.c` (Caravel `firmware_apis.h`, rv32i). Compile-time options (`-D`):

| Option | Default | Meaning |
|---|---|---|
| `SE_WEIGHTS_HEADER`, `SE_WEIGHTS`, `SE_WEIGHTS_NAME` | `ml/records/mafaulda_d249_weights.h` | Weight set (any `ml/records/*_weights.h`) |
| `ADC_CLK_DIVIDER` | 249 | Must match the divider the weights were trained for |
| `ALARM_THRESHOLD`, `ALARM_FAULT_COUNT` | 100, 3 | As in the FPGA replays |
| `REVA_FLAGS` | 0 (keep DC, halve bins) | `REVA_SKIP_DC` for v1.0 boards (DC-coupled accelerometer); `REVA_NO_GAIN_COMP` when the analog swing is halved; both can be combined with `\|` |
| `BOOT_HOLD_LOOPS` | 400000 | Length of the flash window after reset (a few seconds; not measured) |

## Pads and reflashing

Pads 0-2 go to the ADC (user project), 3 = alarm and 4 = LED (management outputs), 5/6 = UART at
19200 baud (20 MHz clock).

For `BOOT_HOLD_LOOPS` after reset, pads 1-4 stay at their reset modes and the housekeeping SPI
stays on. **To reflash, start the flash programmer within that window after power-up or reset.**
After it, the firmware turns the housekeeping SPI off, because pad 3 is both the alarm output and the
housekeeping CSB. The banner says `flash window open` when the window starts and `running` when it
closes.

## UART

```
SenseEdge Rev.A firmware: firmware classifier, weights mafaulda_d249
flash window open (housekeeping SPI enabled)
running: div 249, alarm 100/3, DC bin kept, bins halved
CLASS:HEALTHY CONF:212 ALARM:0
```

The line format matches `senseedge_fw.c`, so host tools work unchanged. Commands (one letter,
then Enter, sent through the ESP32 bridge):

| Command | Action |
|---|---|
| `c` | Classify (default) |
| `r` | Raw: adds `BINS` (32 chip bins), `HWF` (the chip's own features) and `FWF` (firmware features). At 19200 baud this prints only every few windows |
| `q` | Quiet: print only alarm changes |
| `f` | Free run: pipeline on, nothing read (for power measurement) |
| `z` | Toggle dropping the DC bin |
| `g` | Toggle the gain compensation (off for a half-swing input) |
| `d<dec>` | Set the ADC divider |
| `p<hex>` | Peek a word |
| `w<hex> <hex>` | Poke a word |
| `s` | Window, overrun and timeout counts |
| `h` | Help |

A classify line takes about 18 ms at 19200 baud. Below D ≈ 160 (2240 (D+1) clocks = 18 ms) the window is shorter than
that, so the firmware classifies a subset of windows. It always takes the newest one, and the
alarm counts consecutive *classified* windows.

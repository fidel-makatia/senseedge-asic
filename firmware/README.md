# SenseEdge Firmware

RISC-V firmware for the Caravel management core that controls the SenseEdge hardware pipeline.

## Files

| File | Description |
|---|---|
| `senseedge_fw.c` | Main firmware: GPIO init, weight loading, pipeline control, UART output |
| `senseedge_regs.h` | Register map definitions matching `wb_interface.v` |
| `nn_weights.h` | Pre-trained INT8 neural network weights (212 parameters) |
| `reva/` | **Firmware for the taped-out Rev. A chip**: reads the FFT bins and runs features, network and alarm in software (the Rev. A network cannot be programmed). Use it on every board with a Rev. A part |
| `esp32_bridge/` | ESP32-C3 firmware (ESP-IDF): Caravel UART (19200 8N1) to Wi-Fi TCP port 3333 and USB-Serial/JTAG, with Wi-Fi OTA. Builds for board v1.0 (UART pins swapped) or v1.1 |
| `caravel_release_uart/` | Plan B for v1.0 boards: Caravel image that sets pads 5/6 to inputs so the ESP32 can be flashed over UART0 |

## Firmware Flow

1. **Configure GPIOs** for SPI ADC, alarm output, status LED, hardware UART
2. **Load 212 NN weights** as 53 words via Wishbone and read every word back
3. **Set ADC clock divider** and alarm thresholds
4. **Enable hardware pipeline** (SPI → FFT → Features → NN → Alarm)
5. **Poll for results** and transmit classification via UART to ESP32

## UART Protocol

Results are sent on the management core's hardware UART (TX on pad 6, RX on pad 5, default baud divider). The ESP32's RX must be wired to pad 6:
```
CLASS:HEALTHY CONF:230 ALARM:0
CLASS:BEARING_WEAR CONF:185 ALARM:0
CLASS:BEARING_WEAR CONF:192 ALARM:1
*** ALARM: Fault detected! ***
```

## Building

The firmware is compiled using the Caravel RISC-V toolchain as part of the cocotb test flow:
```bash
cf verify senseedge_wb
```

## Updating Weights

To load new weights from a retrained model:
```bash
cd ../ml
python3 train_senseedge.py
python3 export_weights.py
```
This regenerates `nn_weights.h` with updated INT8 weights.

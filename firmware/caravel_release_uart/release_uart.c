// SPDX-License-Identifier: Apache-2.0
// SenseEdge v1.0 board, plan B: Caravel image that RELEASES the UART pads.
//
// Load this into Caravel's SPI flash (housekeeping SPI) before flashing the ESP32 over its
// UART0 on a v1.0 board. Caravel powers up with pad 5 as a management OUTPUT
// (verilog/rtl/user_defines.v, USER_CONFIG_GPIO_5_INIT) and pad 6 as a management input. Both are
// wired to ESP32 UART0 (GPIO20/GPIO21). This image turns both pads into plain inputs, so neither
// fights the USB-UART adapter or the ESP32 ROM loader.
//
// It leaves pads 1..4 at their reset modes and does NOT disable the housekeeping SPI. The board
// can therefore be reflashed afterwards without holding anything in reset.
//
// Once the pads are released, Caravel's management GPIO pin toggles slowly (visible on a scope or a
// meter). That shows the image is running.
//
// Built like the production firmware (same firmware_apis.h calls as firmware/senseedge_fw.c).
// Not simulated: the Caravel co-simulation environment is not on this machine any more.

#include <firmware_apis.h>

void main(void)
{
    ManagmentGpio_outputEnable();
    ManagmentGpio_write(0);

    GPIOs_configure(5, GPIO_MODE_MGMT_STD_INPUT_NOPULL);
    GPIOs_configure(6, GPIO_MODE_MGMT_STD_INPUT_NOPULL);
    GPIOs_loadConfigs();

    for (;;) {
        ManagmentGpio_write(1);
        for (volatile int i = 0; i < 200000; i++) {}
        ManagmentGpio_write(0);
        for (volatile int i = 0; i < 200000; i++) {}
    }
}

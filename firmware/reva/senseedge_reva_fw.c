// SPDX-License-Identifier: Apache-2.0
// SenseEdge firmware for Rev. A silicon (the taped-out RTL, commit 87b075d).
//
// The Rev. A network cannot be programmed (its weight decoder reaches 22 of 212 parameters),
// so this firmware lets the chip acquire and transform, reads the 32 FFT bins of every window
// over Wishbone, and classifies in software (reva_classifier.h). Do not use
// firmware/senseedge_fw.c on Rev. A: it relies on the hardware network.
//
// Pads (same board wiring as senseedge_fw.c):
//   0 ADC DOUT (user in)  1 ADC CLK (user out)  2 ADC CS (user out)
//   3 alarm (management output, driven by this firmware, not by the chip's alarm block)
//   4 status LED (management output: on while running and not in alarm)
//   5 UART RX  6 UART TX  (management UART; 19200 baud at 20 MHz)
// Pads 1-4 are also the housekeeping SPI that programs the flash. They stay at their reset
// modes, with the housekeeping SPI enabled, for BOOT_HOLD_LOOPS after reset, so the flash can be
// reprogrammed by starting the programmer within that window after power-up or reset. Then the
// firmware disables the housekeeping SPI (the alarm pad doubles as its CSB) and takes the pads.
//
// UART output, one line per window, the same format as senseedge_fw.c:
//   CLASS:<name> CONF:<n> ALARM:<0|1>
// Commands (one letter, then Enter): c classify (default), r raw (adds BINS/HWF/FWF lines),
//   q quiet (classify, print only alarm changes), f free run (pipeline on, nothing read; for power
//   measurement), z toggle dropping the DC bin, g toggle the gain compensation (off when the
//   analog swing into the ADC is halved, see firmware/reva/README.md), d<dec> set the ADC divider, p<hex> peek a word, w<hex> <hex> poke a word,
//   s statistics, h help.

#include <firmware_apis.h>
#include "../senseedge_regs.h"
#include "reva_classifier.h"

#ifndef SE_WEIGHTS_HEADER
#define SE_WEIGHTS_HEADER "../../ml/records/mafaulda_d249_weights.h"
#define SE_WEIGHTS        weights_mafaulda_d249
#define SE_WEIGHTS_NAME   "mafaulda_d249"
#endif
#include SE_WEIGHTS_HEADER

#ifndef ADC_CLK_DIVIDER
#define ADC_CLK_DIVIDER   249     // f_s = f_clk / (35 (D+1)): 2.29 kS/s at 20 MHz; what the weights expect
#endif
#ifndef ALARM_THRESHOLD
#define ALARM_THRESHOLD   100     // as in the FPGA replays
#endif
#ifndef ALARM_FAULT_COUNT
#define ALARM_FAULT_COUNT 3
#endif
// Bin 0 (DC): keep it on the v1.1 board (AC-coupled input, like the recordings the weights were
// trained on); drop it on the v1.0 board, which couples the accelerometer's static offset straight
// into the ADC: build with -DREVA_FLAGS=REVA_SKIP_DC, or send 'z' at run time.
#ifndef REVA_FLAGS
#define REVA_FLAGS        0
#endif
#ifndef BOOT_HOLD_LOOPS
#define BOOT_HOLD_LOOPS   400000  // a few seconds with the core executing from flash; not measured
#endif
#ifndef TIMEOUT_POLLS
#define TIMEOUT_POLLS     2000000
#endif

#define PAD_ALARM 3
#define PAD_LED   4
#define PAD_TX    6

static const char *const class_names[4] = { "HEALTHY", "BEARING_WEAR", "IMBALANCE", "MISALIGNMENT" };

// ---------------------------------------------------------------- UART

static void puts_(const char *s) { while (*s) UART_sendChar(*s++); }

static void put_dec(uint32_t v)
{
    static const uint32_t p10[10] = { 1000000000u, 100000000u, 10000000u, 1000000u, 100000u,
                                      10000u, 1000u, 100u, 10u, 1u };
    int started = 0;
    for (int i = 0; i < 10; i++) {
        char d = '0';
        while (v >= p10[i]) { v -= p10[i]; d++; }
        if (d != '0' || started || i == 9) { UART_sendChar(d); started = 1; }
    }
}

static void put_hex(uint32_t v)
{
    for (int s = 28; s >= 0; s -= 4)
        UART_sendChar("0123456789ABCDEF"[(v >> s) & 0xF]);
}

static int rx_ready(void) { return uart_rxempty_read() == 0; }

static char rx_get(void)
{
    char c = reg_uart_data;
    UART_popChar();
    return c;
}

// ---------------------------------------------------------------- pads

static uint32_t pad_state;

static void pads_write(int alarm, int led)
{
    pad_state = (1u << PAD_TX) | ((uint32_t)(alarm != 0) << PAD_ALARM) | ((uint32_t)(led != 0) << PAD_LED);
    GPIOs_writeLow(pad_state);
}

// ---------------------------------------------------------------- command line

static char line[32];
static int line_len;

static const char *parse_hex(const char *s, uint32_t *v)
{
    uint32_t r = 0;
    while (*s == ' ') s++;
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) s += 2;
    for (;; s++) {
        char c = *s;
        if (c >= '0' && c <= '9') r = (r << 4) | (uint32_t)(c - '0');
        else if (c >= 'a' && c <= 'f') r = (r << 4) | (uint32_t)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') r = (r << 4) | (uint32_t)(c - 'A' + 10);
        else break;
    }
    *v = r;
    return s;
}

static uint32_t parse_dec(const char *s)
{
    uint32_t r = 0;
    while (*s == ' ') s++;
    for (; *s >= '0' && *s <= '9'; s++)
        r = (r << 3) + (r << 1) + (uint32_t)(*s - '0');
    return r;
}

enum { MODE_CLASSIFY, MODE_RAW, MODE_QUIET, MODE_FREE };
static int mode = MODE_CLASSIFY;
static uint32_t n_windows, n_overruns, n_timeouts;
static uint32_t reva_flags;   // set in main: no initialised .data needed

static void help(void)
{
    puts_("cmds: c classify | r raw | q quiet | f free-run | z DC bin on/off | g gain comp on/off | d<dec> divider | p<hex> peek | "
          "w<hex> <hex> poke | s stats | h help\r\n");
}

static void stats(void)
{
    puts_("STATS windows:"); put_dec(n_windows);
    puts_(" overruns:"); put_dec(n_overruns);
    puts_(" timeouts:"); put_dec(n_timeouts);
    puts_(" div:"); put_dec(SE_READ(SE_CLK_DIV) & 0xFFFF);
    puts_("\r\n");
}

static void command(const char *s)
{
    uint32_t a, v;
    switch (s[0]) {
    case 'c': mode = MODE_CLASSIFY; puts_("MODE classify\r\n"); break;
    case 'r': mode = MODE_RAW; puts_("MODE raw\r\n"); break;
    case 'q': mode = MODE_QUIET; puts_("MODE quiet\r\n"); break;
    case 'f': mode = MODE_FREE; puts_("MODE free-run\r\n"); break;
    case 'z':
        reva_flags ^= REVA_SKIP_DC;
        puts_((reva_flags & REVA_SKIP_DC) ? "DC bin dropped\r\n" : "DC bin kept\r\n");
        break;
    case 'g':
        reva_flags ^= REVA_NO_GAIN_COMP;
        puts_((reva_flags & REVA_NO_GAIN_COMP) ? "bins used as read (half-swing input)\r\n"
                                               : "bins halved (full-swing input)\r\n");
        break;
    case 'd':
        v = parse_dec(s + 1);
        if (v > 0xFFFF) { puts_("ERR divider\r\n"); break; }
        SE_WRITE(SE_CLK_DIV, v);
        puts_("DIV "); put_dec(v); puts_("\r\n");
        break;
    case 'p':
        parse_hex(s + 1, &a);
        puts_("PEEK "); put_hex(a); puts_(" "); put_hex(*(volatile uint32_t *)(a & ~3u)); puts_("\r\n");
        break;
    case 'w':
        s = parse_hex(s + 1, &a);
        parse_hex(s, &v);
        *(volatile uint32_t *)(a & ~3u) = v;
        puts_("POKE "); put_hex(a); puts_(" "); put_hex(v); puts_("\r\n");
        break;
    case 's': stats(); break;
    case 'h': case '?': help(); break;
    default: if (s[0]) puts_("ERR ?\r\n"); break;
    }
}

static void poll_uart(void)
{
    while (rx_ready()) {
        char c = rx_get();
        if (c == '\r' || c == '\n') {
            line[line_len] = 0;
            if (line_len) command(line);
            line_len = 0;
        } else if (line_len < (int)sizeof line - 1) {
            line[line_len++] = c;
        }
    }
}

// ---------------------------------------------------------------- main

void main(void)
{
    static uint16_t bins[32], mag[32];
    static uint8_t hwf[8], fwf[8];
    static int32_t logits[4];
    reva_alarm_t al = { 0, 0, ALARM_THRESHOLD, ALARM_FAULT_COUNT };
    reva_flags = REVA_FLAGS;

    ManagmentGpio_outputEnable();
    ManagmentGpio_write(0);

    // UART pads first, so the ESP32 bridge hears the banner and pad 5 stops being an output.
    GPIOs_configure(5, GPIO_MODE_MGMT_STD_INPUT_NOPULL);
    GPIOs_configure(6, GPIO_MODE_MGMT_STD_OUTPUT);
    GPIOs_loadConfigs();
    UART_enableTX(1);
    UART_enableRX(1);
    puts_("\r\nSenseEdge Rev.A firmware: firmware classifier, weights " SE_WEIGHTS_NAME "\r\n");
    puts_("flash window open (housekeeping SPI enabled)\r\n");

    for (volatile uint32_t i = 0; i < BOOT_HOLD_LOOPS; i++) {}

    // Take pads 0-4. The housekeeping SPI goes off first: pad 3 is its CSB and becomes the alarm.
    enableHkSpi(0);
    GPIOs_configure(0, GPIO_MODE_USER_STD_INPUT_NOPULL);
    GPIOs_configure(1, GPIO_MODE_USER_STD_OUTPUT);
    GPIOs_configure(2, GPIO_MODE_USER_STD_OUTPUT);
    GPIOs_configure(PAD_ALARM, GPIO_MODE_MGMT_STD_OUTPUT);
    GPIOs_configure(PAD_LED, GPIO_MODE_MGMT_STD_OUTPUT);
    GPIOs_loadConfigs();
    pads_write(0, 0);
    User_enableIF();
    ManagmentGpio_write(1);

    // The chip's own alarm block acts on the garbage hardware class: give it the strictest
    // setting. Its pad output is not connected (pad 3 is under management control).
    SE_WRITE(SE_CLK_DIV, ADC_CLK_DIVIDER);
    SE_WRITE(SE_ALARM_CFG, ALARM_CFG(255, 15));
    SE_WRITE(SE_IRQ_FLAGS, 0x7);
    SE_WRITE(SE_CTRL, 0x1);
    pads_write(0, 1);

    puts_("running: div "); put_dec(ADC_CLK_DIVIDER);
    puts_(", alarm "); put_dec(ALARM_THRESHOLD); puts_("/"); put_dec(ALARM_FAULT_COUNT);
    puts_((reva_flags & REVA_SKIP_DC) ? ", DC bin dropped" : ", DC bin kept");
    puts_((reva_flags & REVA_NO_GAIN_COMP) ? ", half-swing input\r\n" : ", bins halved\r\n");
    help();

    int last_alarm = 0;
    for (;;) {
        uint32_t flags = 0, polls = 0;
        while (!(flags & IRQ_CLASS_DONE)) {
            poll_uart();
            flags = SE_READ(SE_IRQ_FLAGS);
            if (++polls > TIMEOUT_POLLS) {
                n_timeouts++;
                puts_("WARN: no window from the chip\r\n");
                polls = 0;
            }
        }
        SE_WRITE(SE_IRQ_FLAGS, IRQ_CLASS_DONE);
        n_windows++;
        if (mode == MODE_FREE)
            continue;

        // The bins stay put until the next window's FFT starts, one window period after this
        // flag (2240 (D+1) clocks). Read them, then check that no FFT ran meanwhile.
        SE_WRITE(SE_FFT_DATA, 0);
        for (int k = 0; k < 32; k++)
            bins[k] = (uint16_t)SE_READ(SE_FFT_DATA);
        if (mode == MODE_RAW) {
            SE_WRITE(SE_FEATURE_DATA, 0);
            for (int k = 0; k < 8; k++)
                hwf[k] = (uint8_t)SE_READ(SE_FEATURE_DATA);
        }
        uint32_t st = SE_READ(SE_STATUS), fl = SE_READ(SE_IRQ_FLAGS);
        if ((st & (STATUS_FFT_BUSY | STATUS_FE_BUSY | STATUS_NN_BUSY)) || (fl & IRQ_CLASS_DONE)) {
            n_overruns++;
            puts_("WARN: overrun, window skipped\r\n");
            continue;
        }

        reva_prepare(bins, mag, reva_flags);
        reva_features(mag, fwf);
        uint8_t conf;
        int cls = reva_nn(fwf, SE_WEIGHTS, &conf, logits);
        int alarm = reva_alarm_step(&al, cls, conf);
        pads_write(alarm, !alarm);

        if (mode == MODE_RAW) {
            puts_("BINS");
            for (int k = 0; k < 32; k++) { UART_sendChar(' '); put_dec(bins[k]); }
            puts_("\r\nHWF");
            for (int k = 0; k < 8; k++) { UART_sendChar(' '); put_dec(hwf[k]); }
            puts_("\r\nFWF");
            for (int k = 0; k < 8; k++) { UART_sendChar(' '); put_dec(fwf[k]); }
            puts_("\r\n");
        }
        if (mode != MODE_QUIET || alarm != last_alarm) {
            puts_("CLASS:"); puts_(class_names[cls]);
            puts_(" CONF:"); put_dec(conf);
            puts_(" ALARM:"); UART_sendChar(alarm ? '1' : '0');
            puts_("\r\n");
        }
        if (alarm && !last_alarm)
            puts_("*** ALARM: Fault detected! ***\r\n");
        last_alarm = alarm;
        ManagmentGpio_write(n_windows & 1);
    }
}

// Host build of firmware/reva/reva_classifier.h for run_reva_check.py.
// stdin: line 1 = threshold n_consec p0..p211; then one window per line: flags b0..b31.
// stdout per window: f0..f7 class conf l0 l1 l2 l3 alarm
#include <stdio.h>
#include "../../../firmware/reva/reva_classifier.h"

int main(void)
{
    int th, nc, v;
    int8_t p[212];
    if (scanf("%d %d", &th, &nc) != 2) return 1;
    for (int i = 0; i < 212; i++) { if (scanf("%d", &v) != 1) return 1; p[i] = (int8_t)v; }
    reva_alarm_t al = { 0, 0, (uint8_t)th, (uint8_t)nc };
    unsigned flags;
    while (scanf("%u", &flags) == 1) {
        uint16_t bins[32], mag[32]; uint8_t f[8], conf; int32_t lg[4];
        for (int k = 0; k < 32; k++) { if (scanf("%d", &v) != 1) return 1; bins[k] = (uint16_t)v; }
        reva_prepare(bins, mag, flags);
        reva_features(mag, f);
        int cls = reva_nn(f, p, &conf, lg);
        int a = reva_alarm_step(&al, cls, conf);
        for (int k = 0; k < 8; k++) printf("%d ", f[k]);
        printf("%d %d %d %d %d %d %d\n", cls, conf, lg[0], lg[1], lg[2], lg[3], a);
    }
    return 0;
}

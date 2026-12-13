#!/usr/bin/env python3
"""Check the Rev. A firmware classifier (firmware/reva/) against the taped-out RTL and the golden models.

  1. Simulate the taped-out RTL (git commit 87b075d) with iverilog, driven over Wishbone the way the
     firmware drives it (tb_reva_bus.v), on synthetic windows and replay records.
  2. Check, window by window, the models this firmware relies on:
       capture_a   the samples stored by the Rev. A capture
       fft64       the 32 bins read over the bus            (ref_models.fft64 on those samples)
       features_a  the 8 features the chip computes itself (raw mode prints them as HWF)
     and that the firmware's overrun check never fired.
  3. Run the host build of reva_classifier.h on every bin vector the bus returned and require it to
     equal ref_models.features / nn_infer / alarm_model bit for bit.
  4. On replay records, compare firmware decisions on Rev. A with the corrected chain (Rev. B):
     overall, on windows that stay in the Rev. A input range (codes 1024..3071) and on those that
     do not, with and without the DC bin, and with the analog swing halved.

Usage: python3 run_reva_check.py [--windows N] [--records N]
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO / "verilog/dv/audit"))
from ref_models import fft64, features, nn_infer, alarm_model, capture  # noqa: E402

REV_A = "87b075d"
RTL = ["defines", "spi_adc_if", "fft_engine", "feature_extract", "nn_engine", "alarm_logic",
       "wb_interface", "senseedge_top"]
BUILD = HERE / "build"
SKIP_DC, NO_GAIN = 1, 2


def capture_a(code):
    """Rev. A spi_adc_if.v: sample_buf <= sign_extend(shift_reg[11:0]); shift_reg[12:1] is the code
    and shift_reg[0] is B1 of the LSB-first repeat."""
    v = ((int(code) << 1) | ((int(code) >> 1) & 1)) & 0xFFF
    return v - 4096 if v & 0x800 else v


def features_a(mag):
    """Rev. A feature_extract.v, from its cycle timing: the accumulators run one cycle behind the
    scan with a registered valid, so index 0 is never accumulated (bin 1 is lost), index j = 1..30
    receives bin j+1, and index 31 receives bin 0 (DC lands in the high band, the centroid weight
    31 and the peak search)."""
    return features([0] + list(mag[2:32]) + [mag[0]])


def fft64_batch(x):
    """ref_models.fft64 on many windows at once (int64 numpy, same wraps and shifts).
    Checked against fft64 window by window in main()."""
    from ref_models import TW_RE, TW_IM, bitrev6, wrap
    x = np.asarray(x, np.int64)
    br = [bitrev6(i) for i in range(64)]
    re, im = x[:, br].copy(), np.zeros_like(x)
    for st in range(6):
        half = 1 << st
        for grp in range(64 >> (st + 1)):
            for j in range(half):
                p_, q = grp * 2 * half + j, grp * 2 * half + j + half
                wr, wi = TW_RE[j * (32 >> st)], TW_IM[j * (32 >> st)]
                tr = wrap((re[:, q] * wr - im[:, q] * wi) >> 14, 24)
                ti = wrap((re[:, q] * wi + im[:, q] * wr) >> 14, 24)
                ar, ai = re[:, p_].copy(), im[:, p_].copy()
                re[:, p_], im[:, p_] = wrap(ar + tr, 24), wrap(ai + ti, 24)
                re[:, q], im[:, q] = wrap(ar - tr, 24), wrap(ai - ti, 24)
    a_ = np.where(re[:, :32] < 0, (-re[:, :32]) & 0xFFFFFF, re[:, :32])
    b_ = np.where(im[:, :32] < 0, (-im[:, :32]) & 0xFFFFFF, im[:, :32])
    mx = np.where(a_ > b_, a_, b_)
    mn = np.where(a_ > b_, b_, a_)
    return np.where((mx >> 16) != 0, 0xFFFF, (mx + ((mn & 0xFFFF) >> 1)) & 0xFFFF)


def capture_a_batch(c):
    c = np.asarray(c, np.int64)
    v = ((c << 1) | ((c >> 1) & 1)) & 0xFFF
    return np.where(v & 0x800, v - 4096, v)


def features_batch(mag):
    """ref_models.features on many windows."""
    mag = np.asarray(mag, np.int64)
    def sat24(v):
        v = v & 0xFFFFFF
        return np.where((v >> 16) != 0, 255, (v >> 8) & 0xFF)
    pk = np.argmax(mag, axis=1)
    total = mag.sum(1) & 0xFFFFFF
    wsum = (mag * np.arange(32)).sum(1) & 0xFFFFFFFF
    return np.stack([sat24(mag[:, 1:5].sum(1)), sat24(mag[:, 5:11].sum(1)), sat24(mag[:, 11:21].sum(1)),
                     sat24(mag[:, 21:32].sum(1)), (pk << 3) & 0xFF, (mag[np.arange(len(mag)), pk] >> 8) & 0xFF,
                     np.where(total == 0, 0, (wsum >> 16) & 0xFF), sat24(total)], 1)


def nn_batch(x, params):
    """ref_models.nn_infer on many windows: class only."""
    from ref_models import unpack, wrap
    W1, b1, W2, b2 = unpack(params)
    hid = np.maximum(wrap(x @ W1.T + b1, 16), 0)
    out = wrap(hid @ W2.T + b2, 24)
    return np.argmax(out, axis=1)


def load_weights(name):
    return np.load(REPO / f"ml/records/{name}_weights.npz")["all_weights"].astype(int)


def stimulus(rng, n_synth, recs):
    """List of 64-code windows: synthetic corner cases, then replay windows."""
    t = np.arange(64)
    wins = []
    for i in range(n_synth):
        kind = i % 6
        if kind == 0:   # one tone, amplitude inside the Rev. A range
            w = 2048 + rng.integers(-60, 60) + rng.integers(50, 1000) * np.sin(2 * np.pi * rng.integers(1, 32) * t / 64 + rng.random() * 6)
        elif kind == 1:  # three tones plus noise plus offset
            w = 2048 + rng.integers(-300, 300) + sum(rng.integers(20, 300) * np.sin(2 * np.pi * rng.integers(1, 32) * t / 64 + rng.random() * 6) for _ in range(3)) + rng.normal(0, 20, 64)
        elif kind == 2:  # large tone: wraps on Rev. A
            w = 2048 + rng.integers(1100, 2000) * np.sin(2 * np.pi * rng.integers(1, 32) * t / 64)
        elif kind == 3:  # random codes over the full range
            w = rng.integers(0, 4096, 64)
        elif kind == 4:  # constant
            w = np.full(64, rng.integers(0, 4096))
        else:            # alternating
            a = rng.integers(0, 2048)
            w = np.where(t % 2 == 0, 2048 + a, 2048 - a)
        wins.append(np.clip(np.rint(w), 0, 4095).astype(int))
    return np.array(wins + list(recs), dtype=int)


def simulate(codes, div, gap):
    BUILD.mkdir(exist_ok=True)
    rtl_dir = BUILD / "rtl_reva"
    rtl_dir.mkdir(exist_ok=True)
    files = []
    for f in RTL:
        src = subprocess.run(["git", "-C", str(REPO), "show", f"{REV_A}:verilog/rtl/{f}.v"],
                             check=True, capture_output=True, text=True).stdout
        (rtl_dir / f"{f}.v").write_text(src)
        files.append(str(rtl_dir / f"{f}.v"))
    (BUILD / "codes.hex").write_text("\n".join(f"{c:03x}" for c in codes.ravel()) + "\n")
    subprocess.run(["iverilog", "-g2012", "-o", str(BUILD / "tb.vvp"), "-I", str(rtl_dir),
                    str(HERE / "tb_reva_bus.v")] + files, check=True)
    subprocess.run(["vvp", "-n", str(BUILD / "tb.vvp"), f"+nwin={len(codes) - 2}", f"+div={div}",
                    f"+gap={gap}"], check=True, cwd=BUILD, capture_output=True)
    recs, last_s = [], None
    cur = {}
    for ln in (BUILD / "reva_out.txt").read_text().splitlines():
        tag, *v = ln.split()
        v = [int(x) for x in v]
        if tag == "S":
            last_s = (v[0], v[1:])
        elif tag == "B":
            cur = {"s": last_s, "bins": v}
        elif tag == "F":
            cur["hwf"] = v
        elif tag == "C":
            cur["cr"] = v[0]
        elif tag == "P":
            cur["status"], cur["irq"] = v
            recs.append(cur)
    return recs


def host_classify(bins_list, flags, params, th, nc):
    inp = f"{th} {nc} " + " ".join(map(str, params)) + "\n" + "".join(
        f"{flags} " + " ".join(map(str, b)) + "\n" for b in bins_list)
    out = subprocess.run([str(BUILD / "reva_host")], input=inp, capture_output=True, text=True, check=True).stdout
    return [list(map(int, l.split())) for l in out.splitlines()]


def ref_classify(bins, flags, params):
    mag = list(bins) if flags & NO_GAIN else [b >> 1 for b in bins]
    if flags & SKIP_DC:
        mag[0] = 0
    f = features(mag)
    cls, conf, _, out = nn_infer(f, params)
    return f, cls, conf, [int(x) for x in out]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--windows", type=int, default=96, help="synthetic windows in the RTL run")
    ap.add_argument("--records", type=int, default=160, help="replay windows in the RTL run")
    ap.add_argument("--compare", type=int, default=0, help="replay windows per dataset for step 4 (0 = all)")
    ap.add_argument("--div", type=int, default=4)
    ap.add_argument("--gap", type=int, default=40)
    a = ap.parse_args()
    rng = np.random.default_rng(2026)
    report = {}

    BUILD.mkdir(exist_ok=True)
    subprocess.run(["cc", "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror", "-o", str(BUILD / "reva_host"),
                    str(HERE / "reva_host.c")] + EXTRA_CC, check=True)

    maf = np.load(REPO / "fpga/zybo_z7_10/host/records/mafaulda_d249.npz")
    cw = np.load(REPO / "fpga/zybo_z7_10/host/records/cwru_d249_g512.npz")
    pick = np.concatenate([maf["codes"][rng.choice(len(maf["codes"]), a.records // 2, replace=False)],
                           cw["codes"][rng.choice(len(cw["codes"]), a.records - a.records // 2, replace=False)]])
    codes = stimulus(rng, a.windows, pick)

    # ---- steps 1-2: RTL
    recs = simulate(codes, a.div, a.gap)
    bad = {"capture": 0, "bins": 0, "hw_features": 0, "overrun": 0}
    for r in recs:
        sidx, samples = r["s"]
        w = codes.ravel()[sidx - 64:sidx]
        if samples != [capture_a(c) for c in w]:
            bad["capture"] += 1
        if r["bins"] != fft64(samples):
            bad["bins"] += 1
        if r["hwf"] != features_a(r["bins"]):
            bad["hw_features"] += 1
        if (r["status"] & 0b1110) or (r["irq"] & 1):
            bad["overrun"] += 1
    report["rtl"] = {"windows": len(recs), "mismatches": bad}
    print(f"RTL (Rev. A {REV_A}), {len(recs)} windows read over Wishbone: {bad}")

    # ---- step 3: firmware arithmetic, bit-exact
    params = load_weights("mafaulda_d249")
    th, nc = 100, 3
    exact = {}
    for flags in (SKIP_DC, 0, NO_GAIN):
        hb = host_classify([r["bins"] for r in recs], flags, params, th, nc)
        mism, dec = 0, []
        for r, h in zip(recs, hb):
            f, cls, conf, out = ref_classify(r["bins"], flags, params)
            dec.append((cls, conf))
            if h[:8] != f or h[8] != cls or h[9] != conf or h[10:14] != out:
                mism += 1
        al = alarm_model(dec, th, nc)
        mism += sum(1 for h, x in zip(hb, al) if h[14] != x)
        exact[flags] = mism
    report["firmware_exact"] = {str(k): v for k, v in exact.items()}
    print(f"firmware classifier vs ref_models (flags 1=skip DC, 0=keep, 2=no gain): mismatches {exact}")

    # ---- step 4: Rev. A firmware decisions vs the corrected chain on replay records
    chk = codes[:64]
    assert np.array_equal(fft64_batch(capture_a_batch(chk)), [fft64([capture_a(c) for c in w]) for w in chk])
    assert np.array_equal(features_batch(fft64_batch(capture_a_batch(chk)) >> 1),
                          [features([b >> 1 for b in fft64([capture_a(c) for c in w])]) for w in chk])
    cmp = {}
    for name, d in (("mafaulda_d249", maf), ("cwru_d249_g512", cw)):
        p = load_weights(name)
        idx = np.arange(len(d["codes"])) if a.compare <= 0 else \
            rng.choice(len(d["codes"]), min(a.compare, len(d["codes"])), replace=False)
        c = d["codes"][idx].astype(np.int64)
        lab = d["label"][idx].astype(int)
        wraps = np.any((c < 1024) | (c > 3071), axis=1)   # Rev. A capture is exact for codes 1024..3071
        cb = nn_batch(features_batch(fft64_batch(c - 2048)), p)
        ba = fft64_batch(capture_a_batch(c)) >> 1
        ck = nn_batch(features_batch(ba), p)
        ba0 = ba.copy(); ba0[:, 0] = 0
        cs = nn_batch(features_batch(ba0), p)
        def frac(m): return round(float(np.mean(m)), 4) if len(m) else None
        res = {"windows": int(len(idx)), "windows_with_wrap": int(wraps.sum())}
        for tag, sel in (("all", np.ones(len(idx), bool)), ("no_wrap", ~wraps), ("wrap", wraps)):
            res[tag] = {"agree_keep_dc": frac(ck[sel] == cb[sel]), "agree_skip_dc": frac(cs[sel] == cb[sel]),
                        "acc_rev_b": frac(cb[sel] == lab[sel]), "acc_keep_dc": frac(ck[sel] == lab[sel]),
                        "acc_skip_dc": frac(cs[sel] == lab[sel])}
        # Half-swing input: the analog front end halves the signal, the firmware skips the gain
        # compensation (REVA_NO_GAIN_COMP); Rev. A then sees about the samples Rev. B sees at full swing.
        h = 2048 + np.rint((c - 2048) / 2).astype(np.int64)
        ch = nn_batch(features_batch(fft64_batch(capture_a_batch(h))), p)
        res["half_swing"] = {"windows_with_wrap": int(np.any((h < 1024) | (h > 3071), axis=1).sum()),
                             "agree": frac(ch == cb), "acc_rev_b": frac(cb == lab), "acc_rev_a": frac(ch == lab)}
        cmp[name] = res
        print(f"{name}: {len(idx)} windows, {int(wraps.sum())} wrap on Rev. A")
        print(f"   half-swing input {res['half_swing']}")
        for tag in ("all", "no_wrap", "wrap"):
            print(f"   {tag:8s} {res[tag]}")
    report["rev_a_vs_rev_b"] = cmp

    (HERE / "reva_check.json").write_text(json.dumps(report, indent=1) + "\n")
    ok = not any(bad.values()) and not any(exact.values())
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


EXTRA_CC = []
if sys.platform == "darwin":
    sdk = Path("/Library/Developer/CommandLineTools/SDKs/MacOSX26.sdk")
    if sdk.exists():   # the 27.0 SDK's libSystem.tbd does not link on this machine
        EXTRA_CC = ["-isysroot", str(sdk)]

if __name__ == "__main__":
    sys.exit(main())

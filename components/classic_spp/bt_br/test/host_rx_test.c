/* Host test for bt_rx decimated sync detector. */
#include "bt_br/bt_bb.h"
#include "bt_br/bt_gfsk.h"
#include "bt_br/bt_rx.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* The ESP32-C3 estimates the amplitude from fewer samples. */
#ifdef BT_SOFT_FAST
#define CFO_TOLERANCE 5000.0f
#else
#define CFO_TOLERANCE 1.0f
#endif

#define NRAW 16380
static uint32_t cap[NRAW];
static float wi[4096], wq[4096];

static uint32_t rng_state = 12345;
static float rnd01(void)
{
    rng_state = rng_state * 1664525u + 1013904223u;
    return (float)(rng_state >> 8) / 16777216.0f;
}
static float gauss(void)
{
    float u = rnd01() + 1e-7f, v = rnd01();
    return sqrtf(-2.0f * logf(u)) * cosf(6.2831853071795864769f * v);
}

static void build_capture(int offset, float amp, float snr_db, float cfo_hz, float phase0)
{
    uint8_t id[68];
    bt_id_packet(BT_LAP_GIAC, id);
    const int nsamp = 68 * 16;
    bt_gfsk_modulate(id, 68, 16, 0.32f, 0.5f, cfo_hz, phase0, wi, wq);
    const float sigma = amp / sqrtf(2.0f * powf(10.0f, snr_db / 10.0f));
    for (int n = 0; n < NRAW; n++) {
        float i = sigma * gauss();
        float q = sigma * gauss();
        int k = n - offset;
        if (k >= 0 && k < nsamp) {
            i += amp * wi[k];
            q += amp * wq[k];
        }
        int ii = (int)lrintf(i), qq = (int)lrintf(q);
        if (ii > 511) ii = 511;
        if (ii < -512) ii = -512;
        if (qq > 511) qq = 511;
        if (qq < -512) qq = -512;
        cap[n] = (((uint32_t)ii & 0x3ffu) << 10) | ((uint32_t)qq & 0x3ffu);
    }
}

static int fast_mismatches = 0, fast_cases = 0;
static void check_fast(void)
{
    struct bt_rx_detect d2;
    bt_rx_scan_fast(cap, NRAW, BT_LAP_GIAC, &d2);
    struct bt_rx_detect d1;
    bt_rx_detect(cap, NRAW, BT_LAP_GIAC, &d1);
    fast_cases++;
    if (d1.found != d2.found || d1.errors != d2.errors ||
        (d1.found && abs(d1.sample - d2.sample) > 0) ||
        (d1.found && fabsf(d1.cfo_hz - d2.cfo_hz) > CFO_TOLERANCE)) {
        fast_mismatches++;
        if (fast_mismatches <= 12) {
            printf("FASTDIFF found %d/%d err %d/%d sample %d/%d cfo %.0f/%.0f\n",
                   d1.found, d2.found, d1.errors, d2.errors, d1.sample, d2.sample,
                   d1.cfo_hz, d2.cfo_hz);
            static int16_t ff[4096];
            static struct bt_rx_blocks bb;
            static uint64_t bo[BT_RX_PHASES][17], bn[BT_RX_PHASES][17];
            size_t fl = bt_rx_dec_disc(cap, NRAW, ff, &bb);
            int32_t ma = 0; int ac = 0;
            int32_t mn = bt_rx_active_mean(ff, fl, &bb, &ma, &ac);
            bt_rx_slice(ff, fl, mn, bo);
            bt_rx_slice_fast(ff, fl, mn, bn);
            int bd = 0;
            for (int ph = 0; ph < 4; ph++) for (int wi = 0; wi < 34; wi++) {
                uint32_t x = ((const uint32_t *)bo)[ph*34+wi] ^ ((const uint32_t *)bn)[ph*34+wi];
                if (x) { bd += __builtin_popcount(x); if (bd <= 4) printf("  slice diff ph=%d wi=%d xor=%08x\n", ph, wi, x); }
            }
            printf("  flen=%zu mean=%d slice_bit_diffs=%d hits old=%d fast=%d cands=%d\n", fl, mn, bd, d1.nhits, d2.nhits, d2.candidates);
            {
                uint64_t sync = bt_sync_word(BT_LAP_GIAC);
                const uint32_t *b32 = (const uint32_t *)bo;
                for (int ph = 0; ph < 4; ph++) {
                    for (int sy = 375; sy <= 378; sy++) {
                        uint64_t w = 0;
                        for (int k = 0; k < 64; k++) {
                            int pos = sy * 1 + k;
                            uint32_t bit = (b32[ph*34 + (pos >> 5)] >> (pos & 31)) & 1u;
                            w |= (uint64_t)bit << k;
                        }
                        int e = __builtin_popcountll(w ^ sync);
                        if (e <= 2) printf("  man ph=%d sym=%d err=%d w=%016llx sync=%016llx\n", ph, sy, e, (unsigned long long)w, (unsigned long long)sync);
                    }
                }
            }
            {
                uint64_t sync = bt_sync_word(BT_LAP_GIAC);
                for (int sy = 374; sy <= 380; sy++) {
                    size_t st = sy, qw = st >> 6; int sh = st & 63;
                    uint64_t win = bo[0][qw] >> sh;
                    if (sh) win |= bo[0][qw + 1] << (64 - sh);
                    printf("  oldwin ph0 sym=%d st=%zu win=%016llx err=%d\n", sy, st, (unsigned long long)win, __builtin_popcountll(win ^ sync));
                }
                struct bt_rx_hit oh[8]; int oc = 0, om = 64;
                int on = bt_rx_sync_find_all(bo, 1023, BT_LAP_GIAC, 7, oh, 8, &oc, &om);
                printf("  direct old hits=%d cands=%d minerr=%d\n", on, oc, om);
                for (int hh = 0; hh < on; hh++) printf("    old[%d] ph=%d sym=%d sample=%d err=%d\n", hh, oh[hh].phase, oh[hh].sym, oh[hh].sample, oh[hh].errors);
                struct bt_rx_hit fh[8]; int fc = 0, fm = 64;
                int fn = bt_rx_sync_find_all_fast(bo, 1023, BT_LAP_GIAC, 7, fh, 8, &fc, &fm);
                printf("  direct fast hits=%d cands=%d minerr=%d\n", fn, fc, fm);
                for (int hh = 0; hh < fn; hh++) printf("    fast[%d] ph=%d sym=%d sample=%d err=%d\n", hh, fh[hh].phase, fh[hh].sym, fh[hh].sample, fh[hh].errors);
            }
            for (int hh = 0; hh < d1.nhits; hh++) printf("  old hit %d: ph=%d sym=%d sample=%d err=%d\n", hh, d1.hits[hh].phase, d1.hits[hh].sym, d1.hits[hh].sample, d1.hits[hh].errors);
            for (int hh = 0; hh < d2.nhits; hh++) printf("  fast hit %d: ph=%d sym=%d sample=%d err=%d\n", hh, d2.hits[hh].phase, d2.hits[hh].sym, d2.hits[hh].sample, d2.hits[hh].errors);
        }
    }
}

int main(void)
{
    /* Zero/noise-only must not detect. */
    build_capture(-1000, 150.0f, 10.0f, 0.0f, 0.0f); /* offset -1000: no packet inside */
    struct bt_rx_detect d;
    bt_rx_detect(cap, NRAW, BT_LAP_GIAC, &d);
    if (d.found) { printf("FAIL false detect err=%d\n", d.errors); return 1; }
    check_fast();

    const int offsets[] = { 0, 1, 3, 7, 15, 16, 37, 100, 1000, 5000, 12000, 15000 };
    const float cfos[] = { 0.0f, 80000.0f, -120000.0f, 40000.0f };
    int fails = 0, total = 0;
    for (unsigned oi = 0; oi < sizeof(offsets)/sizeof(offsets[0]); oi++) {
        for (unsigned ci = 0; ci < sizeof(cfos)/sizeof(cfos[0]); ci++) {
            int off = offsets[oi];
            if (off + 68 * 16 > NRAW) continue;
            float cfo = cfos[ci];
            build_capture(off, 150.0f, 18.0f, cfo, 0.7f * (float)(oi + ci));
            bt_rx_detect(cap, NRAW, BT_LAP_GIAC, &d);
            check_fast();
            int expect = off + 62;
            int derr = abs(d.sample - expect);
            total++;
            int bad = !d.found || d.errors > 2 || derr > 10 || fabsf(d.cfo_hz - cfo) > 30000.0f;
            if (bad) {
                fails++;
                printf("FAIL off=%d cfo=%.0f found=%d errors=%d sample=%d expect=%d derr=%d cfo_est=%.0f rss=%.1f\n",
                       off, cfo, d.found, d.errors, d.sample, expect, derr, d.cfo_hz, d.rss);
            }
        }
    }
    /* Lower SNR sweep: 12 dB, random offsets. */
    for (int t = 0; t < 20; t++) {
        int off = 100 + (int)((t * 733) % 14000);
        float cfo = (float)((t % 5) - 2) * 45000.0f;
        build_capture(off, 150.0f, 12.0f, cfo, 0.3f * t);
        bt_rx_detect(cap, NRAW, BT_LAP_GIAC, &d);
        check_fast();
        int expect = off + 62;
        int derr = d.sample >= 0 ? abs(d.sample - expect) : 999;
        total++;
        if (!d.found || d.errors > 6 || derr > 12) {
            fails++;
            printf("FAIL12 t=%d off=%d cfo=%.0f found=%d errors=%d sample=%d derr=%d\n",
                   t, off, cfo, d.found, d.errors, d.sample, derr);
        }
    }
    if (fails) { printf("%d/%d bt_rx tests failed\n", fails, total); return 1; }
    printf("fast path mismatches %d/%d\n", fast_mismatches, fast_cases);
    if (fast_mismatches) return 2;
    printf("all bt_rx host tests passed (%d cases)\n", total);
    return 0;
}

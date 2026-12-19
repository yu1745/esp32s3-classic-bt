/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdio.h>
#include <string.h>
#include "esp_cpu.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "bt_br/bt_bb.h"
#include "bt_br/bt_host.h"
#include "bt_br/bt_rx.h"
#include "bt_br/bt_render.h"
#include "capture.h"

void bt_tx_copy_symbols(uint32_t *dst, const uint32_t **symbols, unsigned count)
{
    while (count--) {
        const uint32_t *src = *symbols++;
        // Group loads to hide load-use stalls on the C3 pipeline.
        asm volatile(".set offset, 0\n"
                     ".rept 10\n"
                     "lw t0,offset(%0)\n"
                     "lw t1,offset+4(%0)\n"
                     "lw t2,offset+8(%0)\n"
                     "lw t3,offset+12(%0)\n"
                     "sw t0,offset(%1)\n"
                     "sw t1,offset+4(%1)\n"
                     "sw t2,offset+8(%1)\n"
                     "sw t3,offset+12(%1)\n"
                     ".set offset,offset+16\n"
                     ".endr\n"
                     : : "r"(src), "r"(dst) : "memory", "t0", "t1", "t2", "t3");
        dst += 40;
    }
}

// Convert low-I packed samples to the shared scanner's low-Q format.
static void normalize(uint32_t *words, unsigned count)
{
    for (unsigned j = 0; j < count; ++j) {
        uint32_t w = words[j];
        words[j] = ((w & 1023) << 10) | ((w >> 10) & 1023);
    }
}

// Use the C3 packing convention (low ten bits I) for timed reception.
static inline int cross(const uint32_t *p)
{
    int i = bt_rx_word_q(p[0]) + bt_rx_word_q(p[1]);
    int q = bt_rx_word_i(p[0]) + bt_rx_word_i(p[1]);
    int i2 = bt_rx_word_q(p[8]) + bt_rx_word_q(p[9]);
    int q2 = bt_rx_word_i(p[8]) + bt_rx_word_i(p[9]);
    return i*q2 - q*i2;
}

static bool receive_frame(const uint32_t *p, const uint8_t *id, unsigned clk, struct bt_host *host)
{
    int best = 10000, mean = 0, shift = 0;
    for (int off = -4; off <= 4; off += 4) {
        int corr = 0, sum = 0;
        for (int j = 4; j < 68; j += 2) {
            int v = cross(p + off + 16*j);
            corr += id[j] ? v : -v;
            sum += v;
        }
        if (corr > best) { best = corr; shift = off; mean = sum/32; }
    }
    if (best == 10000) return false;
    uint8_t after[294], data[27], llid;
    for (int k = 0; k < 294; k++) after[k] = cross(p + shift + 16*(72+k)) > mean;
    struct bt_header h;
    bool ok;
    size_t n;
    bt_decode_header(after, clk, 0x47, &h, &ok, NULL);
    return ok && h.lt_addr == 1 && h.type == BT_TYPE_DH1 &&
        bt_decode_acl(after, sizeof(after), &h, 0x47, clk, &llid, data, &n, NULL) &&
        bt_host_receive(host, llid, data, n);
}

// One RFCOMM UIH with a 16-byte binary payload fills a 24-byte ACL fragment.
static bool loopback(void)
{
    static struct bt_host host;
    host.open = true;
    host.peer[1] = 0x46;
    uint8_t frame[24] = {20,0,65,0,11,0xef,33,[23]=0x9a};
    uint8_t bits[400], id[68];
    const struct bt_header h = {.type=BT_TYPE_DH1, .lt_addr=1, .flow=1, .arqn=1};
    const uint32_t lap = 0x123456;
    bt_id_packet(lap, id);
    uint32_t *raw = iq_a + 16384;
    unsigned tx = 0, rx = 0, enc = 0;
    init_shapes(1);
    for (unsigned clk = 0; clk < 64; ++clk) {
        for (int i = 7; i < 23; ++i) frame[i] = i*37 + clk;
        unsigned a = esp_cpu_get_cycle_count();
        size_t n = bt_encode_packet(lap, 0x47, clk, &h, NULL, 2, frame, sizeof(frame), bits);
        if (n != 342) return false;
        unsigned b = esp_cpu_get_cycle_count();
        render(bits, n, iq_a);
        unsigned c = esp_cpu_get_cycle_count();
        // 40 -> 16 MS/s synthetic capture, padded to the full DH1 receive window.
        memset(raw, 0, 6016*sizeof(*raw));
        for (unsigned i = 0; i < n*16; i++) raw[128+i] = iq_a[i*5/2];
        unsigned d = esp_cpu_get_cycle_count();
        bool ok = receive_frame(raw+124, id, clk, &host);
        unsigned e = esp_cpu_get_cycle_count();
        struct bt_acl *echo = &host.queue[host.head];
        if (!ok || host.count != 1 || echo->len != sizeof(frame) || echo->data[4] != 9 ||
            memcmp(echo->data+7, frame+7, 16)) {
            printf("echo failure clk=%u queued=%u\n", clk, host.count);
            return false;
        }
        bt_host_ack(&host);
        if (clk) { enc += b-a; tx += c-b; rx += e-d; }
    }
    // Check timing acquisition independently of the fixed-offset receiver.
    normalize(raw, 6016);
    struct bt_rx_detect det;
    bt_rx_scan_fast(raw, 6016, lap, &det);
    if (!det.found || det.sample < 176 || det.sample > 208) {
        printf("scan failure sample=%d errors=%d\n", det.sample, det.errors);
        return false;
    }
    printf("64 DH1 echoes passed, mean cycles encode=%u render=%u receive=%u\n",
           enc/63, tx/63, rx/63);
    return true;
}

void app_main(void)
{
    vTaskDelay(pdMS_TO_TICKS(1200));
    if (!loopback()) { puts("FAIL loopback"); return; }
    if (!capture_init()) { puts("FAIL ownership"); return; }
    unsigned hits = 0, elapsed = 0;
    for (int i = 0; i < 32; ++i) {
        if (!capture_bank()) { puts("FAIL capture"); return; }
        normalize(iq_a, 16000);
        struct bt_rx_detect det;
        unsigned t = esp_cpu_get_cycle_count();
        bt_rx_scan_fast(iq_a, 16000, BT_LAP_GIAC, &det);
        elapsed += esp_cpu_get_cycle_count() - t;
        hits += det.found;
        vTaskDelay(1);
    }
    printf("32 RX banks, mean scan cycles=%u GIAC candidates=%u\n", elapsed/32, hits);
}

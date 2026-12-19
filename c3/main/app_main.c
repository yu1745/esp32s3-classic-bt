/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdio.h>
#include <stdlib.h>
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
                     :
                     : "r"(src), "r"(dst)
                     : "memory", "t0", "t1", "t2", "t3");
        dst += 40;
    }
}

// Swap packed IQ lanes. TX shapes are low-I, C3 RX snapshots are low-Q.
static void swap_iq(uint32_t *words, unsigned count)
{
    for (unsigned j = 0; j < count; ++j) {
        uint32_t w = words[j];
        words[j] = ((w & 1023) << 10) | ((w >> 10) & 1023);
    }
}

// Use the C3 packing convention (low ten bits Q) for timed reception.
static inline int cross(const uint32_t *p)
{
    int i = bt_rx_word_i(p[0]) + bt_rx_word_i(p[1]);
    int q = bt_rx_word_q(p[0]) + bt_rx_word_q(p[1]);
    int i2 = bt_rx_word_i(p[8]) + bt_rx_word_i(p[9]);
    int q2 = bt_rx_word_q(p[8]) + bt_rx_word_q(p[9]);
    return i * q2 - q * i2;
}

static bool receive_frame(const uint32_t *p, const uint8_t *id, unsigned clk, struct bt_host *host)
{
    int best = 10000, mean = 0, shift = 0;
    for (int off = -4; off <= 4; off += 4) {
        int corr = 0, sum = 0;
        for (int j = 4; j < 68; j += 2) {
            int v = cross(p + off + 16 * j);
            corr += id[j] ? v : -v;
            sum += v;
        }
        if (corr > best) {
            best = corr;
            shift = off;
            mean = sum / 32;
        }
    }
    if (best == 10000)
        return false;
    uint8_t after[294], data[27], llid;
    for (int k = 0; k < 294; k++)
        after[k] = cross(p + shift + 16 * (72 + k)) > mean;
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
    uint8_t frame[24] = {20, 0, 65, 0, 11, 0xef, 33, [23] = 0x9a};
    uint8_t bits[400], id[68];
    const struct bt_header h = {.type = BT_TYPE_DH1, .lt_addr = 1, .flow = 1, .arqn = 1};
    const uint32_t lap = 0x123456;
    bt_id_packet(lap, id);
    uint32_t *raw = iq_a + 16384;
    unsigned tx = 0, rx = 0, enc = 0;
    init_shapes(1);
    for (unsigned clk = 0; clk < 64; ++clk) {
        for (int i = 7; i < 23; ++i)
            frame[i] = i * 37 + clk;
        unsigned a = esp_cpu_get_cycle_count();
        size_t n = bt_encode_packet(lap, 0x47, clk, &h, NULL, 2, frame, sizeof(frame), bits);
        if (n != 342)
            return false;
        unsigned b = esp_cpu_get_cycle_count();
        render(bits, n, iq_a);
        unsigned c = esp_cpu_get_cycle_count();
        // 40 -> 16 MS/s synthetic capture, padded to the full DH1 receive window.
        memset(raw, 0, 6016 * sizeof(*raw));
        for (unsigned i = 0; i < n * 16; i++)
            raw[128 + i] = iq_a[i * 5 / 2];
        swap_iq(raw, 6016);
        unsigned d = esp_cpu_get_cycle_count();
        bool ok = receive_frame(raw + 124, id, clk, &host);
        unsigned e = esp_cpu_get_cycle_count();
        struct bt_acl *echo = &host.queue[host.head];
        if (!ok || host.count != 1 || echo->len != sizeof(frame) || echo->data[4] != 9 ||
            memcmp(echo->data + 7, frame + 7, 16)) {
            printf("echo failure clk=%u queued=%u\n", clk, host.count);
            return false;
        }
        bt_host_ack(&host);
        if (clk) {
            enc += b - a;
            tx += c - b;
            rx += e - d;
        }
    }
    // Check timing acquisition independently of the fixed-offset receiver.
    struct bt_rx_detect det;
    bt_rx_scan_fast(raw, 6016, lap, &det);
    if (!det.found || det.sample < 176 || det.sample > 208) {
        printf("scan failure sample=%d errors=%d\n", det.sample, det.errors);
        return false;
    }
    printf("64 DH1 echoes passed, mean cycles encode=%u render=%u receive=%u\n", enc / 63, tx / 63, rx / 63);
    return true;
}

// Predict a queued reply while the radio is capturing the incoming slot.
// The self-test compares a cached prefix to a full render without transmitting.
struct reply {
    unsigned clk, len, n, phase;
    uint8_t data[27], bits[400];
};

// The Gaussian shape looks one bit ahead. Symbol 71 depends on the
// whitened header, so only symbols 0..70 can be reused for a fixed LAP.
// Rebuild this prefix if the LAP, modulation sign or staging buffer changes.
enum { PREFIX = 71 };
static void prepare_access_code(struct reply *r)
{
    bt_access_code(0x123456, r->bits);
    render(r->bits, 72, tx_stage);
    r->phase = 0;
    for (unsigned i = 0; i < PREFIX; ++i)
        r->phase = (r->phase + (r->bits[i] ? 1 : 5)) % 6;
}

static void prepare_reply(void *ctx)
{
    struct reply *r = ctx;
    const struct bt_header h = {.type = BT_TYPE_DH1, .lt_addr = 1, .flow = 1, .arqn = 1};
    r->n = bt_encode_packet(0x123456, 0x47, r->clk, &h, NULL, 2, r->data, r->len, r->bits);
    static const uint32_t *symbols[400 - PREFIX];
    unsigned phase = r->phase;
    unsigned pat = (r->bits[PREFIX - 1] << 1) | r->bits[PREFIX];
    for (unsigned i = PREFIX; i < r->n; ++i) {
        pat = ((pat << 1) & 6) | r->bits[i + 1 < r->n ? i + 1 : i];
        symbols[i - PREFIX] = shapes[phase][pat];
        phase += (pat & 2) ? 1 : 5;
        if (phase >= 6)
            phase -= 6;
    }
    bt_tx_copy_symbols(tx_stage + PREFIX * 40, symbols, r->n - PREFIX);
}

static bool pipeline(unsigned len)
{
    static struct reply r;
    r.len = len;
    unsigned total = 0, worst = 0, latest = 0, misses = 0, stop = 0;
    prepare_access_code(&r);
    for (unsigned k = 0; k < 1024; ++k) {
        r.clk = k & 63;
        for (unsigned j = 0; j < len; ++j)
            r.data[j] = k * 17 + j * 43;
        for (unsigned j = 0; j < 6016; ++j)
            iq_a[j] = UINT32_MAX;
        struct capture_stats s;
        if (!capture_slot(prepare_reply, &r, &s))
            return false;
        if (r.n != 150 + 8 * len)
            return false;
        for (unsigned j = 0; j < 6016; ++j)
            if (iq_a[j] == UINT32_MAX)
                return false;
        // The RX bank is back under CPU ownership. Compare every IQ word
        // with a separate full render after capture has stopped.
        render(r.bits, r.n, iq_a);
        if (memcmp(iq_a, tx_stage, r.n * 40 * sizeof(uint32_t)))
            return false;
        total += s.work_cycles;
        if (worst < s.work_cycles)
            worst = s.work_cycles;
        if (latest < s.work_pos)
            latest = s.work_pos;
        if (stop < s.stop_cycles)
            stop = s.stop_cycles;
        if (s.work_pos >= 6016 || s.work_cycles >= 60160)
            ++misses;
        if (!(k % 32))
            vTaskDelay(1);
    }
    printf("DH1 len=%u mean=%u max=%u latest=%u stop=%u missed=%u/1024\n", len, total / 1024, worst, latest,
           stop, misses);
    return true;
}

// Some boards have a significant DC offset. Estimate it
// over one snapshot before feeding the cross-product discriminator.
static int remove_dc(uint32_t *p, int n)
{
    int x = 0, y = 0;
    for (int i = 0; i < n; ++i) {
        x += bt_rx_word_i(p[i]);
        y += bt_rx_word_q(p[i]);
    }
    x /= n;
    y /= n;
    int peak = 0, sum = 0, rails = 0;
    for (int i = 0; i < n; ++i) {
        int a = bt_rx_word_i(p[i]) - x, b = bt_rx_word_q(p[i]) - y;
        int level = abs(a) + abs(b);
        sum += level;
        if (abs(a + x) >= 511 || abs(b + y) >= 511)
            ++rails;
        if (level > peak)
            peak = level;
        a = a < -512 ? -512 : a > 511 ? 511 : a;
        b = b < -512 ? -512 : b > 511 ? 511 : b;
        p[i] = ((a & 1023) << 10) | (b & 1023);
    }
    static unsigned k;
    if (!(k++ % 128))
        printf("dc=%d,%d avg=%d peak=%d rail=%d\n", x, y, sum / n, peak, rails);
    return peak;
}

// A 2 MHz neighbour rotates by half a turn between decimated
// samples, inverting the discriminator. Check the original 16 MS/s
// samples at multiple lags to reject inverted and aliased IDs.
static bool centered(const uint32_t *p, int sample, int count)
{
    if (sample < 0 || sample + 64 * 16 > count)
        return false;
    for (int lag = 1; lag <= 4; lag *= 2) {
        int32_t dot = 0, power = 0;
        for (int j = sample; j < sample + 64 * 16; j += 8) {
            int a = bt_rx_word_i(p[j]), b = bt_rx_word_q(p[j]);
            dot += a * bt_rx_word_i(p[j + lag]) + b * bt_rx_word_q(p[j + lag]);
            power += a * a + b * b;
        }
        if (2 * dot <= power)
            return false;
    }
    return true;
}

static void self_test(void)
{

    if (!loopback()) {
        puts("FAIL loopback");
        return;
    }

    if (!pipeline(24) || !pipeline(27)) {
        puts("FAIL pipeline");
        return;
    }
    enum { BANKS = 512 };
    int peak = 0;
    unsigned hits[2] = {0}, exact[2] = {0}, valid[2] = {0}, elapsed = 0;
    int cfo[2] = {0};
    for (unsigned i = 0; i < BANKS; ++i) {
        if (!capture_bank()) {
            puts("FAIL capture");
            return;
        }
        int level = remove_dc(iq_a, 16000);
        if (level > peak)
            peak = level;
        // Check both possible IQ orders against the same snapshot.
        for (int order = 0; order < 2; ++order) {
            if (order)
                swap_iq(iq_a, 16000);
            struct bt_rx_detect det;
            unsigned t = esp_cpu_get_cycle_count();
            bt_rx_scan_fast(iq_a, 16000, BT_LAP_GIAC, &det);
            elapsed += esp_cpu_get_cycle_count() - t;
            hits[order] += det.found;
            exact[order] += det.found && !det.errors;
            for (int j = 0; j < det.nhits; ++j) {
                const struct bt_rx_hit *h = det.hits + j;
                if (h->errors <= 7 && h->amp_ratio >= 3.0f && h->cfo_hz >= -150000 && h->cfo_hz <= 150000 &&
                    centered(iq_a, h->sample, 16000)) {
                    ++valid[order];
                    cfo[order] += (int)h->cfo_hz;
                }
            }
        }
        if (!(i % 16))
            vTaskDelay(1);
    }
    for (int i = 0; i < 2; ++i)
        printf("low-%c valid=%u mean_cfo=%d Hz\n", i ? 'I' : 'Q', valid[i],
               valid[i] ? cfo[i] / (int)valid[i] : 0);
    printf("peak=%d\n", peak);
    printf("%u RX banks, mean scan cycles=%u GIAC low-Q=%u exact=%u low-I=%u exact=%u stack=%u\n", BANKS,
           elapsed / (2 * BANKS), hits[0], exact[0], hits[1], exact[1],
           (unsigned)uxTaskGetStackHighWaterMark(NULL));
}

#include "esp_mac.h"
#include "link.h"
void stage(const uint8_t *bits, unsigned n) { render(bits, n, tx_stage); }
void app_main(void)
{
    vTaskDelay(pdMS_TO_TICKS(800));
    if (!capture_init()) {
        puts("FAIL ownership");
        return;
    }
    init_shapes(1);
    prepare_channels();
    uint8_t mac[6];
    ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_BT));
    printf("C3 %02X:%02X:%02X:%02X:%02X:%02X stack=%p\n", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
           mac);
    for (;;) {
        puts("ready");
        char cmd[64];
        unsigned n = 0;
        for (;;) {
            int c = getchar();
            if (c < 0) {
                clearerr(stdin);
                vTaskDelay(1);
                continue;
            }
            if (c == '\r' || c == '\n')
                break;
            if (n < sizeof(cmd) - 1)
                cmd[n++] = c;
        }
        cmd[n] = 0;
        if (!strcmp(cmd, "id")) {
            uint8_t bits[68];
            bt_id_packet(BT_LAP_GIAC, bits);
            render(bits, 68, tx_stage);
            for (int j = 0; j < 2720; j++)
                iq_a[j] = tx_stage[j];
            unsigned sent = 0;
            for (int i = 0; i < 48; i++) {
                int rc = transmit(68, esp_cpu_get_cycle_count() + 160 * 140, 2479, 2479);
                if (!rc)
                    sent++;
                else if (i < 2)
                    printf("rc=%d\n", rc);
                vTaskDelay(1);
            }
            printf("sent=%u\n", sent);
        }
        if (!strncmp(cmd, "spp ", 4))
            scan(mac, atoi(cmd + 4), 2);
        if (!strncmp(cmd, "page ", 5))
            scan(mac, atoi(cmd + 5), 1);
        if (!strncmp(cmd, "discover ", 9))
            scan(mac, atoi(cmd + 9), 0);
        if (!strcmp(cmd, "bench"))
            bench();
        if (!strcmp(cmd, "test"))
            self_test();
    }
}

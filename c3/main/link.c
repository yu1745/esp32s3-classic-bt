/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "esp_cpu.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "bt_br/bt_bb.h"
#include "bt_br/bt_host.h"
#include "bt_br/bt_rx.h"
#include "capture.h"
#include "link.h"

typedef unsigned U;
static inline U now(void) { return esp_cpu_get_cycle_count(); }

static inline __attribute__((always_inline)) int timed_cross(const uint32_t *p)
{
    int i0 = bt_rx_word_i(p[0]) + bt_rx_word_i(p[1]);
    int q0 = bt_rx_word_q(p[0]) + bt_rx_word_q(p[1]);
    int i1 = bt_rx_word_i(p[11]) + bt_rx_word_i(p[12]);
    int q1 = bt_rx_word_q(p[11]) + bt_rx_word_q(p[12]);
    return (i0 * q1 - q0 * i1) >> 2;
}

static void bt_timed_slice(const uint32_t *p, uint8_t *dst, int n, int mean)
{
    for (int i = 0; i < n; i++)
        dst[i] = timed_cross(p + 16 * i) > mean;
}
static bool timed_bits(const uint32_t *p, const uint8_t *id, uint8_t *dst, int n)
{
    int sum = 0, corr = 0;
    for (int k = 4; k < 68; k++) {
        int v = timed_cross(p + 16 * k);
        sum += v;
        corr += id[k] ? v : -v;
    }
    if (corr < 1800)
        return false;
    int mean = sum / 64;
    bt_timed_slice(p + 16 * 72, dst, n, mean);
    return true;
}

/* Single-slot BR link. Render the reply during capture, then gate it
 * on a valid header and (for data) verified CRC. */
static size_t lmp_answer(const uint8_t *p, size_t n, uint8_t *out)
{
    static const char name[] = "C3-SPP";
    if (!n)
        return 0;
    uint8_t op = p[0] >> 1, tid = p[0] & 1;
    memset(out, 0, 17);
    out[0] = p[0] + 2;
    switch (op) {
    case 1:
        if (n < 2 || p[1] >= sizeof(name))
            return 0;
        out[1] = p[1];
        out[2] = sizeof(name) - 1;
        memcpy(out + 3, name + p[1], sizeof(name) - 1 - p[1]);
        return 17;
    case 5:
        return 3;
    case 37:
        out[1] = 3;
        out[2] = 0xff;
        out[3] = 0xff;
        return 6;
    case 39:
        out[2] = 4;
        return 9; /* channel quality driven data rate */
    case 35:
    case 36:
        return 0;
    case 51:
    case 46:
        out[0] = 6 | tid;
        out[1] = op;
        return 2;
    case 49:
        out[0] = 99;
        return 1;
    case 3:
    case 4:
    case 7:
    case 45:
    case 52:
    case 55:
        return 0;
    default:
        out[0] = 8 | tid;
        out[1] = op;
        out[2] = 0x1a;
        return 3;
    }
}

struct prediction {
    const struct bt_fhs *fhs;
    const struct bt_acl *pkt;
    struct bt_header header;
    U clk, pending, n;
    uint8_t bits[400];
};

static void prepare(void *arg)
{
    struct prediction *p = arg;
    p->n = bt_encode_packet(p->fhs->lap, p->fhs->uap, p->clk, &p->header, NULL, p->pkt->llid, p->pkt->data,
                            p->pending, p->bits);
    stage(p->bits, p->n);
}

static void link_run(const struct bt_fhs *fhs, uint32_t first, U epoch)
{
    uint32_t central = ((fhs->uap & 15u) << 24) | fhs->lap;
    uint8_t cac[68], after[294], data[27], reply[17] = {0};
    bt_id_packet(fhs->lap, cac);
    static struct bt_host host;
    memset(&host, 0, sizeof(host));
    bool sent = false;
    int last_seq = -1, seq = 1;
    U last = 0;
    uint8_t gains[79];
    memset(gains, 38, sizeof(gains));
    U level = 24, changes = 0;
    int best_lead = -999;
    unsigned received = 0, sent_count = 0, late = 0, bad = 0;
    uint8_t trace[32] = {0};
    unsigned nt = 0, nr = 0;
    unsigned types[16] = {0}, nak = 0, nulls = 0, lost = 0, mism = 0;
    // Two slots are 200,000 cycles. Signed differences keep deadlines
    // valid across each 32-bit cycle counter wrap (about 26.84 s).
    U k;
    for (k = 0; k - last < 1200; k++) {
        uint32_t c = (first + k * 4) & 0xfffffff;
        U at = epoch + k * 200000u;
        // Seed the gain for connected traffic, then follow measured amplitude.
        // Sweep the gain if the peer stops being detectable.
        if (k && k % 3200 == 0)
            printf("slot=%u rx=%u tx=%u bad=%u nak=%u q=%u nr=%u level=%u changes=%u\n", k, received,
                   sent_count, bad, nak, host.count, nr, level, changes);
        if (k && !(k % 512))
            esp_task_wdt_reset();
        if ((int32_t)(at - now()) < 12 * 160) {
            sent = false;
            continue;
        }
        uint32_t rx = 2402 + bt_hop_connection(central, c);
        uint32_t tx = 2402 + bt_hop_connection(central, c + 2);
        tune(rx);
        if (k >= 15) {
            U wanted = gains[rx - 2402];
            if (k - last > 8)
                wanted = 24 + ((k / 4) % 5) * 4;
            if (level != wanted) {
                level = wanted;
                rx_gain(level);
                changes++;
            }
        }
        /* Predict the ACK so consecutive slots can carry distinct frames.
         * Send only when the received header confirms that prediction. */
        unsigned advance = sent && k == last + 1 ? 1 : 0;
        struct bt_acl *pkt = &host.queue[(host.head + advance) % BT_HOST_QUEUE];
        size_t pending = host.count > advance ? pkt->len : 0;
        /* Leave space for a complete incoming SDU before stopping
         * the Central. Always let the reverse queue drain. */
        bool blocked = host.count > BT_HOST_QUEUE - 8;
        struct bt_header resp = {.lt_addr = fhs->lt_addr,
                                 .flow = host.count < BT_HOST_QUEUE - 26,
                                 .type = !pending         ? BT_TYPE_NULL
                                         : pkt->llid == 3 ? BT_TYPE_DM1
                                                          : BT_TYPE_DH1,
                                 .seqn = seq ^ advance,
                                 .arqn = !blocked};

        static struct prediction pred;
        pred.fhs = fhs;
        pred.pkt = pkt;
        pred.header = resp;
        pred.clk = ((c + 2) >> 1) & 63;
        pred.pending = pending;
        struct capture_stats stats;
        if ((int32_t)(at - now()) < 10 * 160) {
            late++;
            sent = false;
            continue;
        }
        if (k - last > 12) {
            if (!capture_at(2688, at - 48 * 160, NULL, NULL, &stats))
                break;
            struct bt_rx_detect d;
            bt_rx_scan_fast(iq_a, 2688, fhs->lap, &d);
            if (d.found && d.errors <= 5 && d.sample >= 64) {
                nr++;
                epoch = stats.start + (d.sample - 64) * 10 - k * 200000u;
                last = k;
            }
            continue;
        }
        if (!capture_at(6016, at - 8 * 160, prepare, &pred, &stats))
            break;
        if ((int32_t)(stats.start - (at - 8 * 160)) > 80) {
            late++;
            continue;
        }
        /* Track the slot edge with early/on-time/late access code correlations. */
        int best = 1500, shift = 0, mean = 0;
        const uint32_t *p = iq_a + 8 * 16 - 1;
        for (int off = -4; off <= 4; off += 4) {
            int corr = 0, sum = 0;
            for (int j = 4; j < 68; j += 2) {
                int v = timed_cross(p + off + 16 * j);
                corr += cac[j] ? v : -v;
                sum += v;
            }
            if (corr > best) {
                best = corr;
                shift = off;
                mean = sum / 32;
            }
        }
        unsigned strength = 0;
        for (int j = 4; j < 68; j += 2)
            strength += abs(bt_rx_word_i(p[j * 16]));
        // A frequency-selective fade can change the best gain on every hop.
        // Train each channel separately, without raising the noise floor on idle slots.
        if (k >= 15) {
            unsigned next = level;
            if (strength > 32 * 180 && level > 23)
                next -= 4;
            else if (best > 1500 && strength < 32 * 36 && level < 44)
                next += 3;
            gains[rx - 2402] = next;
        }
        if (best == 1500) {
            lost++;
            continue;
        }
        // Include both halves of the access code for the CFO estimate.
        int odd = 0;
        for (int j = 5; j < 68; j += 2)
            odd += timed_cross(p + shift + 16 * j);
        mean = (mean * 32 + odd) / 64;
        bt_timed_slice(p + shift + 16 * 72, after, 294, mean);
        struct bt_header h;
        bool ok;
        int fixed;
        bt_decode_header(after, (c >> 1) & 63, fhs->uap, &h, &ok, &fixed);
        if (!ok || fixed > 5 || h.lt_addr != fhs->lt_addr)
            continue;
        epoch += shift * 10;
        at += shift * 10;
        last = k;
        received++;
        types[h.type]++;
        if (sent && !h.arqn) {
            sent = false;
            nak++;
        }
        if (sent && h.arqn) {
            sent = false;
            bt_host_ack(&host);
            seq ^= 1;
        }
        uint8_t llid = 0;
        size_t size = 0;
        if (h.type != BT_TYPE_POLL && h.type != BT_TYPE_NULL) {
            if (!bt_decode_acl(after, 294, &h, fhs->uap, (c >> 1) & 63, &llid, data, &size, NULL)) {
                if (nt < sizeof(trace))
                    trace[nt++] = 0xf0 | h.type;
                bad++;
                continue;
            }
        }
        if (nt + 1 < sizeof(trace)) {
            trace[nt++] = llid == 3 && size ? data[0] : 0x80 | h.type;
            trace[nt++] = (h.seqn << 7) | (h.arqn << 6) | (sent << 5) | pending;
        }
        bool fresh = size && last_seq != h.seqn;
        if (fresh && !blocked) {
            last_seq = h.seqn;
            if (llid == 3) {
                size_t n = lmp_answer(data, size, reply);
                if (n)
                    bt_host_queue(&host, 3, reply, n);
                if ((data[0] >> 1) == 49) {
                    const uint8_t pref[] = {(36 << 1) | 1, 3}; /* DH1 */
                    bt_host_queue(&host, 3, pref, sizeof(pref));
                }
            } else
                bt_host_receive(&host, llid, data, size);
        }
        pending = host.count ? host.queue[host.head].len : 0;
        if (h.type == BT_TYPE_NULL && !pending)
            continue;
        if (resp.type != BT_TYPE_NULL && (!pending || resp.seqn != seq)) {
            mism++;
            continue;
        }

        U target = at + 625 * 160;
        int lead = (int32_t)(target - now()) / 160;
        if (lead > best_lead)
            best_lead = lead;
        int rc = transmit(pred.n, target, tx, 2402 + bt_hop_connection(central, c + 4));
        if (rc) {
            late++;
            continue;
        }
        sent_count++;
        sent = resp.type != BT_TYPE_NULL;
        if (!sent)
            nulls++;
        if (llid == 3 && size && (data[0] >> 1) == 7)
            break;
    }
    printf("k=%u last=%u ", k, last);
    printf("resync=%u queue=%u open=%d used=%u stack=%u\n", nr, host.count, host.open, (U)host.used,
           (U)uxTaskGetStackHighWaterMark(NULL));
    printf("DM1=%u DH1=%u POLL=%u NULL=%u nak=%u nulls=%u lost=%u mism=%u\n", types[3], types[4], types[1],
           types[0], nak, nulls, lost, mism);

    printf("link rx=%u tx=%u late=%u bad=%u lead=%d trace", received, sent_count, late, bad, best_lead);
    for (unsigned j = 0; j < nt; j++)
        printf(" %02x", trace[j]);
    printf("\n");
}

// Exercise the FHS decoder while the radio fills the bank. Otherwise the
// first flash cache misses can consume the turnaround margin.
static void warm_page(void *arg)
{
    static uint8_t packet[366];
    struct bt_fhs fhs = {.lap = 0x123456, .lt_addr = 1};
    const struct bt_header h = {.type = BT_TYPE_FHS};
    bt_encode_packet(0x123456, 1, 32, &h, &fhs, 0, NULL, 0, packet);
    bt_decode_page_fhs(packet + 72, 294, 32, 1, &fhs);
    (void)arg;
}

static int page_probe(U addr, uint8_t uap, U clk, U target, const uint8_t *id)
{
    struct capture_stats stats;
    U tx = 2402 + bt_hop_page_response(addr, clk, 2, 1);
    if (!capture_at(6016, target + 618 * 160, warm_page, NULL, &stats) ||
        (int32_t)(stats.start - target) > 619 * 160)
        return -1;
    static uint8_t after[294];
    struct bt_fhs fhs;
    uint8_t seed = 32 | (((clk >> 12) + 1) & 31);
    bool ac = timed_bits(iq_a + 7 * 16 + 4, id, after, 294);
    if (!ac || !bt_decode_page_fhs(after, 294, seed, uap, &fhs)) {
        return ac ? -3 : -2;
    }
    U central = ((fhs.uap & 15u) << 24) | fhs.lap;
    U first = ((fhs.clk27_2 + 1) << 2) & 0xfffffff;
    U rx = 2402 + bt_hop_connection(central, first);
    U ack = target + 1250 * 160;
    int margin = (int32_t)(ack - now()) / 160;
    int status = transmit(68, ack, tx, rx);
    if (status) {
        printf("ack lead=%d rc=%d\n", margin, status);
        return -4;
    }
    // Monitor the busy radio task instead of the idle task for the link.
    // Sleeping for a scheduler tick here loses multiple BR slots.
    TaskHandle_t idle = xTaskGetIdleTaskHandle();
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    ESP_ERROR_CHECK(esp_task_wdt_delete(idle));
    link_run(&fhs, first, ack + 625 * 160);
    ESP_ERROR_CHECK(esp_task_wdt_add(idle));
    ESP_ERROR_CHECK(esp_task_wdt_delete(NULL));
    rx_gain(24);
    return 1;
}

void scan(const uint8_t mac[6], int seconds, int mode)
{
    if (seconds < 1 || seconds > 120)
        return;
    struct bt_fhs fhs = {
        .nap = (mac[0] << 8) | mac[1],
        .uap = mac[2],
        .lap = (mac[3] << 16) | (mac[4] << 8) | mac[5],
        .sr = 1,
        .class_of_device = 0x1f00,
    };
    const struct bt_header hdr = {.type = BT_TYPE_FHS, .flow = 1};
    U addr = ((fhs.uap & 15u) << 24) | fhs.lap;
    printf("discover %02X:%02X:%02X:%02X:%02X:%02X\n", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    int64_t end = esp_timer_get_time() + seconds * 1000000LL;
    unsigned caps = 0, hits = 0, sent = 0, late = 0;
    U last = 0;
    uint8_t bits[366];
    while (esp_timer_get_time() < end) {
        int64_t us = esp_timer_get_time();
        bool page = mode == 1 || (mode == 2 && (us / 100000) % 4 != 0);
        U clk = (us * 2 / 625) & 0xfffffff;
        if (mode == 2 && (us / 400000) % 2)
            clk ^= 1u << 16;
        if (page && (us / 50000) % 2)
            clk ^= 1u << 12;
        U rx = 2402 + (page ? bt_hop_page_scan(addr, clk) : bt_hop_inquiry_scan(clk));
        U tx = 2402 + (page ? bt_hop_page_response(addr, clk, 2, 0) : bt_hop_inquiry_response(clk, 0));
        if (rx != last) {
            tune(rx);
            last = rx;
        }
        fhs.clk27_2 = ((us + 1000) / 1250) & 0x3ffffff;
        size_t n = page ? bt_id_packet(fhs.lap, bits)
                        : bt_encode_packet(BT_LAP_GIAC, BT_DCI, 0x20 | ((clk >> 12) & 31), &hdr, &fhs, 0,
                                           NULL, 0, bits);
        if (n != (page ? 68 : 366))
            break;
        stage(bits, n);
        struct capture_stats s;
        enum { COUNT = 1696 };
        if (!capture_at(COUNT, 0, NULL, NULL, &s))
            break;
        struct bt_rx_detect d;
        bt_rx_scan_fast(iq_a, COUNT, page ? fhs.lap : BT_LAP_GIAC, &d);
        if (!(++caps % 512)) {
            vTaskDelay(1);
            continue;
        }
        if (!d.found || d.errors > 5 || d.sample < 64 || abs((int)d.cfo_hz) > 150000 ||
            d.hits[0].local_amp < 80)
            continue;
        hits++;
        U target = s.start + (d.sample - 64) * 10 + 625 * 160;
        int lead = (int32_t)(target - now()) / 160;
        U next = page ? 2402 + bt_hop_page_response(addr, clk, 0, 1) : rx;
        int rc = transmit(n, target, tx, next);
        if (!rc)
            sent++;
        else
            late++;
        if (page) {
            last = 0;
            if (!rc)
                printf("probe=%d\n", page_probe(addr, fhs.uap, clk, target, bits));
        }
        if (hits <= 8)
            printf("page=%d rx=%u tx=%u lead=%d rc=%d err=%d cfo=%d\n", page, rx, tx, lead, rc, d.errors,
                   (int)d.cfo_hz);
        if (!rc && !page)
            vTaskDelay(pdMS_TO_TICKS(160));
    }
    printf("caps=%u hits=%u sent=%u late=%u\n", caps, hits, sent, late);
}

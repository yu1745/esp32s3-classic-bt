/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdlib.h>
#include <stdio.h>
#include "capture.h"
#include "freertos/FreeRTOS.h"
#include "esp_phy_init.h"
#include "esp_private/periph_ctrl.h"
#include "esp_cpu.h"
#include "esp_rom_sys.h"
#include "soc/sensitive_reg.h"
#include "heap_memory_layout.h"
typedef unsigned U;
SOC_RESERVE_MEMORY_REGION(0x3fca0000, 0x3fcdf060, capture);
#define OWN SENSITIVE_INTERNAL_SRAM_USAGE_3_REG
#define CTRL 0x60033d5c
#define PTR 0x60033d60
#define LANE 0x60033d90
extern void stop_tx_tone(unsigned);
extern void phy_set_freq(unsigned, int), set_chanfreq(U, U);
extern void force_rx_gain(unsigned, unsigned, unsigned);
extern void force_tx_gain(unsigned, unsigned, int, unsigned);
extern void rom_pbus_workmode(void), rom_pbus_xpd_tx_off(void);
extern void rom_pbus_xpd_rx_on(U), rom_set_rxclk_en(U);

// Startup may emit PHY calibration tones. Protocol TX requires a console command.
static void rx(void)
{
    esp_wifi_bt_power_domain_on();
    wifi_module_enable();
    esp_phy_enable(PHY_MODEM_WIFI);
    phy_wifi_enable_set(1);
    set_chanfreq(2412, 0);
    phy_set_freq(2402, 0);
    stop_tx_tone(1);
    rom_pbus_workmode();
    rom_pbus_xpd_tx_off();
    rom_pbus_xpd_rx_on(1);
    rom_set_rxclk_en(1);
    force_rx_gain(0, 24, 0);
    esp_rom_delay_us(3);
    force_rx_gain(1, 24, 0);
    esp_rom_delay_us(3000);
}
static inline void owner(U v)
{
    REG_WRITE(OWN, v);
    (void)REG_READ(OWN);
    asm volatile("fence iorw,iorw" ::: "memory");
}

// RX uses only the middle bank. DAC access is isolated in play().
bool capture_init(void)
{
    if (REG_READ(OWN))
        return false;
    rx();
    REG_WRITE(LANE, 0xc2040);
    return true;
}

bool IRAM_ATTR capture_at(unsigned target, U at, void (*prepare)(void *), void *ctx,
                          struct capture_stats *stats)
{
    if (target > 16000 || (at && (int32_t)(at - esp_cpu_get_cycle_count()) > 160 * 2000))
        return false;
    if (at)
        while ((int32_t)(at - esp_cpu_get_cycle_count()) > 160 * 8) {
        }
    const U mode = 0x34000; // circular, 16 MS/s
    U irq = portSET_INTERRUPT_MASK_FROM_ISR();
    if (REG_READ(OWN)) {
        portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
        return false;
    }
    REG_WRITE(CTRL, 0);
    owner(BIT(1));
    REG_WRITE(CTRL, mode | BIT(18));
    REG_WRITE(CTRL, mode);
    if (at)
        while ((int32_t)(at - esp_cpu_get_cycle_count()) > 0) {
        }
    REG_WRITE(CTRL, mode | BIT(31));
    U start = esp_cpu_get_cycle_count();
    // Only the CPU-owned staging bank may be touched by prepare().
    if (prepare)
        prepare(ctx);
    U done = esp_cpu_get_cycle_count() - start;
    U work_pos = REG_READ(PTR) & 0x3fff;
    U pos;
    do {
        pos = REG_READ(PTR) & 0x3fff;
    } while (pos < target && esp_cpu_get_cycle_count() - start < 163840);
    REG_WRITE(CTRL, 0);
    U stop = esp_cpu_get_cycle_count() - start;
    owner(0);
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
    if (stats)
        *stats = (struct capture_stats){done, work_pos, stop, pos, start};
    return pos >= target && stop < 163840;
}

bool capture_bank(void) { return capture_at(16000, 0, NULL, NULL, NULL); }

bool capture_slot(void (*prepare)(void *), void *ctx, struct capture_stats *stats)
{
    return capture_at(6016, 0, prepare, ctx, stats);
}

#define DAC 0x60033d64
static inline U cycles(void) { return esp_cpu_get_cycle_count(); }
static inline void wait_until(U at)
{
    while ((int32_t)(at - cycles()) > 0) {
    }
}

// No SDK calls while bank B (including the ROM data alias) is borrowed.
static int IRAM_ATTR play(U n, U at)
{
    U ctrl = BIT(31) | n;
    wait_until(at);
    owner(BIT(2));
    REG_WRITE(DAC, ctrl);
    REG_WRITE(DAC, ctrl | BIT(19));
    REG_WRITE(DAC, ctrl);
    while (!(REG_READ(DAC) & BIT(18)) && cycles() - at < n * 4 + 1600) {
    }
    U elapsed = cycles() - at;
    REG_WRITE(DAC, 0);
    owner(0);
    return elapsed;
}
extern unsigned rom1_chip_i2c_readReg(unsigned, unsigned, unsigned);
extern void rom1_chip_i2c_writeReg(unsigned, unsigned, unsigned, unsigned);

// Cache calibrated PLL settings per BR channel. Based on the S3
// fast restore. C3 uses the rom1 register interface on host 1.
static uint8_t pll[79][5];
static U current;
void prepare_channels(void)
{
    for (U i = 0; i < 79; i++) {
        phy_set_freq(2402 + i, 0);
        for (U j = 0; j < 5; j++)
            pll[i][j] = rom1_chip_i2c_readReg(j < 2 ? 0x62 : 0x63, 1, j + 1);
    }
    current = 2480;
    force_tx_gain(87, 0, 0, 0);
    tune(2402);
}
void tune(U mhz)
{
    if (mhz == current || mhz < 2402 || mhz > 2480)
        return;
    uint8_t *p = pll[mhz - 2402];
    rom1_chip_i2c_writeReg(0x62, 1, 1, p[0]);
    rom1_chip_i2c_writeReg(0x62, 1, 2, p[1]);
    rom1_chip_i2c_writeReg(0x63, 1, 0, 7);
    for (U j = 2; j < 5; j++)
        rom1_chip_i2c_writeReg(0x63, 1, j + 1, p[j]);
    rom1_chip_i2c_writeReg(0x63, 1, 0, 0x17);
    current = mhz;
}
void bench(void)
{
    for (U n = 2720; n <= 14640; n += 11920) {
        U key = portSET_INTERRUPT_MASK_FROM_ISR();
        int t = play(n, cycles() + 3200);
        portCLEAR_INTERRUPT_MASK_FROM_ISR(key);
        printf("DAC n=%u cycles=%d expected=%u\n", n, t, n * 4);
    }
    for (U k = 0; k < 4; k++) {
        U start = cycles();
        tune(2479);
        U mid = cycles();
        tune(2402);
        U end = cycles();
        printf("retune %u %u\n", mid - start, end - mid);
    }
}

extern void rom_pbus_xpd_tx_on(unsigned);
extern void force_txon_mode(unsigned, unsigned, unsigned);
static unsigned gain = 24;
void rx_gain(unsigned level)
{
    gain = level;
    force_rx_gain(0, gain, 0);
    esp_rom_delay_us(3);
    force_rx_gain(1, gain, 0);
}
static void resume_rx(void)
{
    rom_pbus_workmode();
    rom_pbus_xpd_tx_off();
    rom_pbus_xpd_rx_on(1);
    rom_set_rxclk_en(1);
    rx_gain(gain);
}

// Fire one pre-rendered BR packet. No repeats, no carrier while waiting
// for a distant deadline. Mask IRQs during the bounded DAC transaction.
int transmit(U nbits, U at, U mhz, U next)
{
    if (nbits < 68 || nbits > 366 || mhz < 2402 || mhz > 2480 || next < 2402 || next > 2480 || REG_READ(OWN))
        return -1;
    int lead = (int32_t)(at - cycles());
    if (lead < 0 || lead > 1500 * 160)
        return -2;
    if (lead > 110 * 160)
        wait_until(at - 110 * 160);
    U key = portSET_INTERRUPT_MASK_FROM_ISR();
    tune(mhz);
    rom_pbus_workmode();
    rom_pbus_xpd_rx_on(0);
    rom_pbus_xpd_tx_on(1);
    force_txon_mode(1, 0, 0);
    int rc = -3;
    if ((int32_t)(at - cycles()) > 10 * 160) {
        int elapsed = play(nbits * 40, at);
        rc = abs(elapsed - (int)nbits * 160) < 800 ? 0 : -4;
    }
    force_txon_mode(0, 0, 0);
    rom_pbus_xpd_tx_off();
    tune(next);
    resume_rx();
    portCLEAR_INTERRUPT_MASK_FROM_ISR(key);
    return rc;
}

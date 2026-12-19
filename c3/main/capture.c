/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "capture.h"
#include "freertos/FreeRTOS.h"
#include "esp_phy_init.h"
#include "esp_private/periph_ctrl.h"
#include "esp_cpu.h"
#include "esp_rom_sys.h"
#include "soc/sensitive_reg.h"
#include "heap_memory_layout.h"
typedef unsigned U;
SOC_RESERVE_MEMORY_REGION(0x3fca0000, 0x3fcd0000, capture);
#define OWN SENSITIVE_INTERNAL_SRAM_USAGE_3_REG
#define CTRL 0x60033d5c
#define PTR 0x60033d60
#define LANE 0x60033d90
extern void stop_tx_tone(unsigned);
extern void phy_set_freq(unsigned, int), set_chanfreq(U, U);
extern void force_rx_gain(unsigned, unsigned, unsigned);
extern void rom_pbus_workmode(void), rom_pbus_xpd_tx_off(void);
extern void rom_pbus_xpd_rx_on(U), rom_set_rxclk_en(U);

// Standard IDF startup may emit calibration tones. No protocol TX is enabled.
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
    force_rx_gain(0, 15, 0);
    esp_rom_delay_us(3);
    force_rx_gain(1, 15, 0);
    esp_rom_delay_us(3000);
}
static inline void owner(U v) {
    REG_WRITE(OWN, v);
    (void)REG_READ(OWN);
    asm volatile("fence iorw,iorw" ::: "memory");
}

// Only borrow the middle bank. Leave the ROM data at the top of SRAM alone.
bool capture_init(void)
{
    if (REG_READ(OWN)) return false;
    rx();
    REG_WRITE(LANE, 0xc2040);
    return true;
}

static bool IRAM_ATTR capture(unsigned target, void (*prepare)(void *), void *ctx,
                              struct capture_stats *stats)
{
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
    REG_WRITE(CTRL, mode | BIT(31));
    U start = esp_cpu_get_cycle_count();
    // Only the CPU-owned staging bank may be touched by prepare().
    if (prepare) prepare(ctx);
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
    if (stats) *stats = (struct capture_stats){done, work_pos, stop, pos};
    return pos >= target && stop < 163840;
}

bool capture_bank(void)
{
    return capture(16000, NULL, NULL, NULL);
}

bool capture_slot(void (*prepare)(void *), void *ctx, struct capture_stats *stats)
{
    return capture(6016, prepare, ctx, stats);
}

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
SOC_RESERVE_MEMORY_REGION(0x3fca0000, 0x3fcc0000, capture);
#define OWN SENSITIVE_INTERNAL_SRAM_USAGE_3_REG
#define CTRL 0x60033d5c
#define PTR 0x60033d60
#define LANE 0x60033d90
extern void phy_get_romfunc_addr(void), rom1_i2c_master_reset(void);
extern void register_chipv7_phy_init_param(const esp_phy_init_data_t *);
extern void rf_init(void), rom_phy_reg_init(void), set_chanfreq(U, U);
extern void rom_pbus_workmode(void), rom_pbus_xpd_tx_off(void);
extern void rom_pbus_xpd_rx_on(U), rom_set_rxclk_en(U);
// Do not call esp_phy_enable/register_chipv7_phy: full calibration includes TX.
// Use just the RF/PLL and register setup, without bb_init or a MAC.
static void rx(void) {
    esp_wifi_bt_power_domain_on();
    esp_phy_common_clock_enable();
    phy_module_enable();
    phy_get_romfunc_addr();
    rom1_i2c_master_reset();
    register_chipv7_phy_init_param(esp_phy_get_init_data());
    rf_init();
    rom_phy_reg_init();
    set_chanfreq(2412, 0);
    rom_pbus_workmode();
    rom_pbus_xpd_tx_off();
    rom_pbus_xpd_rx_on(1);
    rom_set_rxclk_en(1);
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

bool IRAM_ATTR capture_bank(void)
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
    U pos;
    do {
        pos = REG_READ(PTR) & 0x3fff;
    } while (pos < 16000 && esp_cpu_get_cycle_count() - start < 320000);
    REG_WRITE(CTRL, 0);
    owner(0);
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
    return pos >= 16000;
}

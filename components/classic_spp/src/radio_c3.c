/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* radio.h on the ESP32-C3. The capture engine owns a 128 KiB bank of SRAM while it runs, the DAC the one above. */
#include "radio.h"

#include <errno.h>
#include <stdlib.h>

#include "bt_br/bt_render.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_heap_caps_init.h"
#include "esp_phy_init.h"
#include "esp_private/periph_ctrl.h"
#include "esp_private/startup_internal.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/systimer_ll.h"
#include "heap_memory_layout.h"
#include "soc/sensitive_reg.h"

/* The capture engine writes a ring of 16384 samples at the start of its bank. The packet to send lies at the start
 * of the DAC's bank. The rest of that bank is only out of reach while a packet is on the air, when no other code runs:
 * it becomes heap, except for its top, which belongs to the ROM. */
#define RX_BANK 0x3fca0000
#define TX_BANK 0x3fcc0000
#define PACKET_MAX 366
#define TX_SPS 40
#define SPARE (TX_BANK + PACKET_MAX*TX_SPS*4)
#define BANKS_END 0x3fcdf060
SOC_RESERVE_MEMORY_REGION(RX_BANK, BANKS_END, classic_spp);

#define OWNER SENSITIVE_INTERNAL_SRAM_USAGE_3_REG
#define OWNER_RX BIT(1)
#define OWNER_TX BIT(2)
#define CAPTURE 0x60033d5c
#define CAPTURE_RING 0x34000          /* 16 MS/s, wraps */
#define CAPTURE_AT 0x60033d60
#define DAC 0x60033d64
#define LANE 0x60033d90
#define RING 16384u

#define SLEEP_EARLY_US 40
#define SLEEP_MIN_US 25

/* Before the first task. Without DMA: a peripheral would not wait for the end of a packet. */
ESP_SYSTEM_INIT_FN(classic_spp_heap, SECONDARY, BIT(0), 100)
{
	const uint32_t caps[SOC_MEMORY_TYPE_NO_PRIOS] = {
		MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT | MALLOC_CAP_32BIT | MALLOC_CAP_DEFAULT
	};
	return heap_caps_add_region_with_caps(caps, SPARE, BANKS_END);
}

extern void stop_tx_tone(unsigned);
extern void phy_set_freq(unsigned, int), set_chanfreq(unsigned, unsigned);
extern void force_rx_gain(unsigned, unsigned, unsigned);
extern void force_tx_gain(unsigned, unsigned, int, unsigned);
extern void force_txon_mode(unsigned, unsigned, unsigned);
extern void rom_pbus_workmode(void), rom_pbus_xpd_tx_off(void), rom_pbus_xpd_tx_on(unsigned);
extern void rom_pbus_xpd_rx_on(unsigned), rom_set_rxclk_en(unsigned);
extern unsigned rom1_chip_i2c_readReg(unsigned, unsigned, unsigned);
extern void rom1_chip_i2c_writeReg(unsigned, unsigned, unsigned, unsigned);

static unsigned gain = 24, applied, tuned, staged, staged_mhz;
static uint8_t pll[79][5];           /* calibrated synthesizer settings per channel */
uint64_t radio_slept;

static inline uint32_t cycles(void) { return esp_cpu_get_cycle_count(); }
static inline int32_t until(uint32_t at) { return (int32_t)(at - cycles()); }

/* A posted write would let the engine start in memory it does not own yet. */
static inline void owner(uint32_t who)
{
	REG_WRITE(OWNER, who);
	(void)REG_READ(OWNER);
	asm volatile("fence iorw, iorw" ::: "memory");
}

/* The CPU's cycle counter stands still while the core idles. This 16 MHz timer does not, and shares its crystal. */
uint64_t radio_now(void)
{
	const unsigned key = portSET_INTERRUPT_MASK_FROM_ISR(); /* esp_timer reads it as well */
	systimer_ll_counter_snapshot(&SYSTIMER, 0);
	while (!systimer_ll_is_counter_value_valid(&SYSTIMER, 0)) {
	}
	const uint32_t low = systimer_ll_get_counter_value_low(&SYSTIMER, 0);
	const uint64_t t = (uint64_t)systimer_ll_get_counter_value_high(&SYSTIMER, 0) << 32 | low;
	portCLEAR_INTERRUPT_MASK_FROM_ISR(key);
	return t*RADIO_SAMPLE;
}

/* The same instant on the cycle counter, good until this task blocks. */
static uint32_t local(uint64_t at)
{
	const unsigned key = portSET_INTERRUPT_MASK_FROM_ISR();
	const uint32_t c = cycles() + (uint32_t)(at - radio_now());
	portCLEAR_INTERRUPT_MASK_FROM_ISR(key);
	return c;
}

#if CONFIG_CLASSIC_SPP_SLEEP
static TaskHandle_t sleeper;
static esp_timer_handle_t timer;

static IRAM_ATTR void wake(void *arg)
{
	BaseType_t woken = pdFALSE;
	vTaskNotifyGiveFromISR(sleeper, &woken);
	if (woken) esp_timer_isr_dispatch_need_yield();
}

int radio_sleep_enable(void)
{
	const esp_timer_create_args_t args = { .callback = wake, .dispatch_method = ESP_TIMER_ISR, .name = "classic_spp" };
	sleeper = xTaskGetCurrentTaskHandle();
	return esp_timer_create(&args, &timer) == ESP_OK ? 0 : -ENOMEM;
}

void radio_sleep_disable(void)
{
	if (!timer) return;
	esp_timer_stop(timer);
	esp_timer_delete(timer);
	timer = NULL;
}

void radio_sleep_until(uint32_t cycle)
{
	const uint32_t begin = radio_now();
	const int32_t us = (int32_t)(cycle - begin)/US - SLEEP_EARLY_US;
	if (!timer || us < SLEEP_MIN_US || esp_timer_start_once(timer, us) != ESP_OK) return;
	ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20) + 1);
	radio_slept += (uint32_t)radio_now() - begin;
}
#else
int radio_sleep_enable(void) { return 0; }
void radio_sleep_disable(void) {}
void radio_sleep_until(uint32_t cycle) { (void)cycle; }
#endif

static void gain_apply(void)
{
	if (gain == applied) return;
	applied = gain;
	force_rx_gain(0, gain, 0);
	esp_rom_delay_us(3);
	force_rx_gain(1, gain, 0);
}

void radio_gain(int g) { gain = g; }

static void receive(void)
{
	rom_pbus_workmode();
	rom_pbus_xpd_tx_off();
	rom_pbus_xpd_rx_on(1);
	rom_set_rxclk_en(1);
	applied = ~0u;
	gain_apply();
}

/* 40 us. A full tuning takes milliseconds. */
int radio_tune(unsigned mhz)
{
	if (mhz == tuned) return 0;
	if (mhz < 2402 || mhz > 2480) return -EINVAL;
	const uint8_t *const p = pll[mhz - 2402];
	rom1_chip_i2c_writeReg(0x62, 1, 1, p[0]);
	rom1_chip_i2c_writeReg(0x62, 1, 2, p[1]);
	rom1_chip_i2c_writeReg(0x63, 1, 0, 7);
	for (unsigned j = 2; j < 5; j++) rom1_chip_i2c_writeReg(0x63, 1, j + 1, p[j]);
	rom1_chip_i2c_writeReg(0x63, 1, 0, 0x17);
	tuned = mhz;
	return 0;
}

int radio_init(unsigned power)
{
	/* Gain memory indices for the nominal power of the steps on the ESP32-S3, about -37 to -4 dBm. */
	static const uint8_t ladder[] = { 0, 16, 32, 48, 19, 35, 53, 115, 87 };
	static bool up;
	if (power >= sizeof(ladder)) return -EINVAL;
	if (!up) {
		if (REG_READ(OWNER)) return -EBUSY;
		init_shapes(1);
		esp_wifi_bt_power_domain_on();
		wifi_module_enable();
		esp_phy_enable(PHY_MODEM_WIFI);
		phy_wifi_enable_set(1);
		set_chanfreq(2412, 0);
		for (unsigned i = 0; i < 79; i++) {
			phy_set_freq(2402 + i, 0);
			for (unsigned j = 0; j < 5; j++) pll[i][j] = rom1_chip_i2c_readReg(j < 2 ? 0x62 : 0x63, 1, j + 1);
		}
		tuned = 2480;
		stop_tx_tone(1);
		receive();
		REG_WRITE(LANE, 0xc2040);
		esp_rom_delay_us(3000);
		up = true;
	}
	force_tx_gain(ladder[power], 0, 0, 0);
	return 0;
}

int radio_capture(size_t samples, uint64_t at, const uint32_t **words, uint64_t *t0, void (*work)(void *), void *arg)
{
	/* What arrives at a slot edge shows up a bit later. */
	if (at) at += 8*RADIO_SAMPLE;
	gain_apply();
	if (at) radio_sleep_until(at);
	const unsigned key = portSET_INTERRUPT_MASK_FROM_ISR();
	const uint32_t begin = at ? local(at) : cycles();
	if (at && until(begin) < 4*US) {
		portCLEAR_INTERRUPT_MASK_FROM_ISR(key);
		if (work) work(arg);
		return -ETIMEDOUT;
	}
	REG_WRITE(CAPTURE, 0);
	owner(OWNER_RX);
	REG_WRITE(CAPTURE, CAPTURE_RING | BIT(18));
	REG_WRITE(CAPTURE, CAPTURE_RING);
	while (until(begin) > 0) {
	}
	REG_WRITE(CAPTURE, CAPTURE_RING | BIT(31));
	const uint64_t start = radio_now();
	portCLEAR_INTERRUPT_MASK_FROM_ISR(key);
	*t0 = start;
	if (work) work(arg);
	radio_sleep_until(start + samples*RADIO_SAMPLE);
	const uint32_t full = (RING - 64)*RADIO_SAMPLE; /* later the ring overwrites the packet */
	while ((REG_READ(CAPTURE_AT) & (RING - 1)) < samples && radio_now() - start < full) {
	}
	REG_WRITE(CAPTURE, 0);
	owner(0);
	*words = (const uint32_t *)RX_BANK;
	return radio_now() - start < full ? 0 : -ETIMEDOUT;
}

int radio_stage(const uint8_t *bits, size_t n, unsigned mhz)
{
	if (!n || n > PACKET_MAX) return -EINVAL;
	staged = n;
	staged_mhz = mhz;
	render(bits, n, (uint32_t *)TX_BANK);
	return 0;
}

/* Nothing may touch the upper bank from here to the end, which includes data of the ROM. */
static IRAM_ATTR int32_t play(uint32_t samples, uint32_t at)
{
	const uint32_t ctrl = BIT(31) | samples;
	while (until(at) > 0) {
	}
	owner(OWNER_TX);
	REG_WRITE(DAC, ctrl);
	REG_WRITE(DAC, ctrl | BIT(19));
	REG_WRITE(DAC, ctrl);
	while (!(REG_READ(DAC) & BIT(18)) && cycles() - at < samples*4 + 10*US) {
	}
	const int32_t took = cycles() - at;
	REG_WRITE(DAC, 0);
	owner(0);
	return took;
}

IRAM_ATTR int radio_send(uint64_t target, unsigned next)
{
	int rc = -ETIME;
	radio_sleep_until(target - RADIO_EARLY_US*US);
	const uint32_t at = local(target);
	while (until(at) > RADIO_EARLY_US*US) {
	}
	const unsigned key = portSET_INTERRUPT_MASK_FROM_ISR();
	if (until(at) > (RADIO_LEAD_US - 5)*US) {
		radio_tune(staged_mhz);
		rom_pbus_workmode();
		rom_pbus_xpd_rx_on(0);
		rom_pbus_xpd_tx_on(1);
		force_txon_mode(1, 0, 0);
		if (until(at) > 2*US) {
			const int32_t took = play(staged*TX_SPS, at);
			if (abs(took - (int32_t)(staged*US)) < 5*US) rc = 0;
		}
		force_txon_mode(0, 0, 0);
		rom_pbus_xpd_tx_off();
		radio_tune(next);
		receive();
	} else radio_tune(next);
	portCLEAR_INTERRUPT_MASK_FROM_ISR(key);
	return rc;
}

/* Grouped loads avoid the load-use stalls of the pipeline. */
void bt_tx_copy_symbols(uint32_t *dst, const uint32_t **symbols, unsigned count)
{
	for (; count; count--, dst += TX_SPS) {
		const uint32_t *src = *symbols++;
		asm volatile(".set offset, 0\n"
			     ".rept 10\n"
			     "lw t0, offset(%0)\n"
			     "lw t1, offset+4(%0)\n"
			     "lw t2, offset+8(%0)\n"
			     "lw t3, offset+12(%0)\n"
			     "sw t0, offset(%1)\n"
			     "sw t1, offset+4(%1)\n"
			     "sw t2, offset+8(%1)\n"
			     "sw t3, offset+12(%1)\n"
			     ".set offset, offset+16\n"
			     ".endr\n" :: "r"(src), "r"(dst) : "memory", "t0", "t1", "t2", "t3");
	}
}

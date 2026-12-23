/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Connects to an echo server such as examples/echo on another board, measures the round trip, then streams a
 * pattern and checks what comes back. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "classic_spp.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/task.h"

static const char *TAG = "client";

/* Its period is longer than any buffer in the path. */
static uint8_t pattern(uint32_t i) { return i ^ (i >> 8) * 37 ^ (i >> 16) * 101; }

static volatile bool streaming;

static void send_task(void *arg)
{
	static uint8_t buf[512];
	for (;;) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		uint32_t at = 0;
		for (int n = 0; streaming && n >= 0; at += n) {
			for (size_t i = 0; i < sizeof(buf); i++) buf[i] = pattern(at + i);
			n = classic_spp_write(buf, sizeof(buf), pdMS_TO_TICKS(1000));
			if (n < 0) break;
		}
		xTaskNotifyGive(arg);
	}
}

static bool ping(void)
{
	uint8_t out[16], in[16];
	int64_t sum = 0, worst = 0;
	enum { ROUNDS = 100 };
	for (int i = 0; i < ROUNDS; i++) {
		memset(out, i, sizeof(out));
		const int64_t t = esp_timer_get_time();
		classic_spp_write(out, sizeof(out), portMAX_DELAY);
		for (size_t n = 0; n < sizeof(in);) {
			const int got = classic_spp_read(in + n, sizeof(in) - n, pdMS_TO_TICKS(5000));
			if (got <= 0) return false;
			n += got;
		}
		const int64_t dt = esp_timer_get_time() - t;
		if (memcmp(in, out, sizeof(in))) ESP_LOGE(TAG, "wrong echo");
		sum += dt;
		if (dt > worst) worst = dt;
	}
	ESP_LOGI(TAG, "round trip of 16 bytes: %.1f ms, worst %.1f ms", sum / (ROUNDS * 1000.0), worst / 1000.0);
	return true;
}

static void stream(TaskHandle_t sender)
{
	static uint8_t buf[512];
	uint32_t at = 0, wrong = 0, last = 0;
	int64_t t = esp_timer_get_time();
	int n;

	streaming = true;
	xTaskNotifyGive(sender);
	while ((n = classic_spp_read(buf, sizeof(buf), pdMS_TO_TICKS(5000))) > 0) {
		for (int i = 0; i < n; i++) wrong += buf[i] != pattern(at++);
		const int64_t now = esp_timer_get_time();
		if (now - t < 5000000) continue;
		classic_spp_stats_t s = { 0 };
		classic_spp_get_stats(&s);
		ESP_LOGI(TAG, "%.1f kB/s each way, %lu bytes, %lu wrong, crc errors=%lu, retransmits=%lu, gain=%u, cpu=%u%%",
			 (at - last) * 1000.0 / (now - t), (unsigned long)at, (unsigned long)wrong,
			 (unsigned long)s.crc_errors, (unsigned long)s.retransmits, s.rx_gain, s.cpu_percent);
		last = at;
		t = now;
	}
	if (!n) ESP_LOGE(TAG, "stream stalled");
	streaming = false;
	classic_spp_disconnect();
	ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
}

void app_main(void)
{
	uint8_t peer[6];
	if (sscanf(CONFIG_EXAMPLE_PEER, "%hhx:%hhx:%hhx:%hhx:%hhx:%hhx", &peer[0], &peer[1], &peer[2], &peer[3],
		   &peer[4], &peer[5]) != 6) {
		ESP_LOGE(TAG, "set the address of the server in menuconfig");
		return;
	}
	classic_spp_config_t config = CLASSIC_SPP_CONFIG_DEFAULT();
	config.discoverable = false;
	ESP_ERROR_CHECK(classic_spp_start(&config));
	TaskHandle_t sender;
	if (xTaskCreate(send_task, "send", 3072, xTaskGetCurrentTaskHandle(), 5, &sender) != pdPASS) abort();

	for (;;) {
		const int64_t t = esp_timer_get_time();
		const esp_err_t err = classic_spp_connect(peer, CONFIG_EXAMPLE_CHANNEL, portMAX_DELAY);
		if (err == ESP_OK) {
			ESP_LOGI(TAG, "connected in %lld ms", (esp_timer_get_time() - t) / 1000);
			if (ping()) stream(sender);
			ESP_LOGI(TAG, "disconnected");
		} else ESP_LOGW(TAG, "no connection: %s", esp_err_to_name(err));
		vTaskDelay(pdMS_TO_TICKS(1000));
	}
}

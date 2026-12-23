/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Sends every received byte back and logs the link statistics. */
#include "classic_spp.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/task.h"

static const char *TAG = "echo";

static void on_spp(void *arg, esp_event_base_t base, int32_t id, void *data)
{
	if (id == CLASSIC_SPP_EVENT_FAILED) {
		ESP_LOGE(TAG, "radio failed");
		return;
	}
	const uint8_t *a = ((classic_spp_peer_t *)data)->addr;
	ESP_LOGI(TAG, "%02X:%02X:%02X:%02X:%02X:%02X %s", a[0], a[1], a[2], a[3], a[4], a[5],
		 id == CLASSIC_SPP_EVENT_CONNECTED ? "connected" : "disconnected");
}

static void echo_task(void *arg)
{
	static uint8_t buf[512];
	for (;;) {
		int n = classic_spp_read(buf, sizeof(buf), portMAX_DELAY);
		if (n > 0) classic_spp_write(buf, n, portMAX_DELAY);
		else vTaskDelay(pdMS_TO_TICKS(20)); /* no client */
	}
}

void app_main(void)
{
	classic_spp_config_t config = CLASSIC_SPP_CONFIG_DEFAULT();
	config.device_name = "ESP32-SPP";
	ESP_ERROR_CHECK(esp_event_loop_create_default());
	ESP_ERROR_CHECK(esp_event_handler_register(CLASSIC_SPP_EVENT, ESP_EVENT_ANY_ID, on_spp, NULL));
	ESP_ERROR_CHECK(classic_spp_start(&config));
	xTaskCreatePinnedToCore(echo_task, "echo", 3072, NULL, 5, NULL, 0);

	for (;;) {
		vTaskDelay(pdMS_TO_TICKS(10000));
		classic_spp_stats_t s;
		if (classic_spp_get_stats(&s) == ESP_OK)
			ESP_LOGI(TAG, "rx=%llu tx=%llu bytes, crc errors=%lu, retransmits=%lu, gain=%u, heap=%lu",
				 s.rx_bytes, s.tx_bytes, (unsigned long)s.crc_errors, (unsigned long)s.retransmits,
				 s.rx_gain, (unsigned long)esp_get_free_heap_size());
	}
}

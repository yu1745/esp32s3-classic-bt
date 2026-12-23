/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Wireless serial port: UART1, 115200 baud 8N1, on GPIO17 (TX) and GPIO18 (RX), or 4 and 5 of the ESP32-C3. */
#include "classic_spp.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/task.h"

#define PORT   UART_NUM_1
#if CONFIG_IDF_TARGET_ESP32C3
#define TX_PIN 4
#define RX_PIN 5
#else
#define TX_PIN 17
#define RX_PIN 18
#endif
#define BAUD   115200

static void uart_to_spp(void *arg)
{
	static uint8_t buf[512];
	for (;;) {
		/* Wait for the first byte, then take what follows within 5 ms: larger frames use the air better. */
		int n = uart_read_bytes(PORT, buf, 1, portMAX_DELAY);
		if (n == 1) {
			int more = uart_read_bytes(PORT, buf + 1, sizeof(buf) - 1, pdMS_TO_TICKS(5));
			if (more > 0) n += more;
			classic_spp_write(buf, n, portMAX_DELAY); /* dropped without a client */
		}
	}
}

static void spp_to_uart(void *arg)
{
	static uint8_t buf[512];
	for (;;) {
		int n = classic_spp_read(buf, sizeof(buf), portMAX_DELAY);
		if (n > 0) uart_write_bytes(PORT, buf, n);
		else vTaskDelay(pdMS_TO_TICKS(20)); /* no client */
	}
}

void app_main(void)
{
	const uart_config_t uart = {
		.baud_rate = BAUD,
		.data_bits = UART_DATA_8_BITS,
		.stop_bits = UART_STOP_BITS_1,
	};
	/* The interrupt goes to this core, away from the radio. */
	ESP_ERROR_CHECK(uart_driver_install(PORT, 4096, 2048, 0, NULL, 0));
	ESP_ERROR_CHECK(uart_param_config(PORT, &uart));
	ESP_ERROR_CHECK(uart_set_pin(PORT, TX_PIN, RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

	classic_spp_config_t config = CLASSIC_SPP_CONFIG_DEFAULT();
	config.device_name = "S3-UART";
	ESP_ERROR_CHECK(classic_spp_start(&config));
	xTaskCreatePinnedToCore(uart_to_spp, "uart_to_spp", 3072, NULL, 6, NULL, 0);
	xTaskCreatePinnedToCore(spp_to_uart, "spp_to_uart", 3072, NULL, 6, NULL, 0);
}

/* SPDX-License-Identifier: AGPL-3.0-or-later */
/** Bluetooth Classic Serial Port Profile (SPP) for the ESP32-S3 and ESP32-C3, in software.
 *
 * One peer at a time, either a client that connects to RFCOMM channel 1 or a server reached with
 * classic_spp_connect(). Both exchange a byte stream with classic_spp_read() and classic_spp_write().
 * It cannot run together with Wi-Fi or the ESP-IDF Bluetooth controller. */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_event.h"
#include "freertos/FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CLASSIC_SPP_NAME_MAX 64
#define CLASSIC_SPP_TX_POWER_MAX 8
#define CLASSIC_SPP_RX_GAIN_AUTO (-1)

/** Posted to the default event loop. */
ESP_EVENT_DECLARE_BASE(CLASSIC_SPP_EVENT);

typedef enum {
	CLASSIC_SPP_EVENT_CONNECTED,    /**< Serial channel open. Data: classic_spp_peer_t */
	CLASSIC_SPP_EVENT_DISCONNECTED, /**< Serial channel closed. Data: classic_spp_peer_t */
	CLASSIC_SPP_EVENT_FAILED,       /**< The radio failed and the server stopped. No data */
} classic_spp_event_t;

typedef struct {
	uint8_t addr[6]; /**< BD_ADDR of the other side, most significant byte first */
} classic_spp_peer_t;

typedef struct {
	const char *device_name;   /**< Name shown to clients, up to CLASSIC_SPP_NAME_MAX bytes */
	const char *service_name;  /**< SDP service name, NULL: device_name */
	uint32_t class_of_device;
	size_t rx_buffer_size;     /**< Bytes, rounded up to a power of two, at least 1024 */
	size_t tx_buffer_size;     /**< Bytes, rounded up to a power of two, at least 256 */
	int8_t rx_gain;            /**< CLASSIC_SPP_RX_GAIN_AUTO or a fixed index 0..60 */
	uint8_t tx_power;          /**< 0 (weakest) .. CLASSIC_SPP_TX_POWER_MAX */
	bool discoverable;         /**< Answer inquiries. Connecting by address always works */
	uint8_t core;              /**< Core for the radio task */
	uint8_t priority;          /**< Priority of the radio task. Above everything else on its core: a late
	                              wakeup costs a slot */
} classic_spp_config_t;

#define CLASSIC_SPP_CONFIG_DEFAULT() {          \
	.device_name = "ESP32 SPP",                    \
	.class_of_device = 0x1f00,                     \
	.rx_buffer_size = 8192,                        \
	.tx_buffer_size = 8192,                        \
	.rx_gain = CLASSIC_SPP_RX_GAIN_AUTO,           \
	.tx_power = CLASSIC_SPP_TX_POWER_MAX,          \
	.discoverable = true,                          \
	.core = portNUM_PROCESSORS - 1,                \
	.priority = 21,                                \
}

typedef struct {
	uint32_t connections;    /**< Serial channels opened since start */
	uint64_t rx_bytes;       /**< Received from clients */
	uint64_t tx_bytes;       /**< Queued on the radio for clients */
	uint32_t rx_packets;     /**< Baseband packets with a valid header */
	uint32_t tx_packets;
	uint32_t crc_errors;     /**< Payloads dropped and sent again by the client */
	uint32_t retransmits;    /**< Our packets the client did not acknowledge */
	uint32_t missed_slots;   /**< Slots without a packet from the client, idle slots included */
	uint32_t late_slots;     /**< Replies skipped because rendering missed the deadline */
	uint8_t rx_gain;         /**< Gain index in use on the last channel */
	uint8_t cpu_percent;     /**< Share of its core the radio task occupied during the last link.
	                              100 with CONFIG_CLASSIC_SPP_SLEEP=n */
} classic_spp_stats_t;

/** Start the server and wait until the radio is ready (about 150 ms).
 * @return ESP_OK, ESP_ERR_INVALID_ARG, ESP_ERR_INVALID_STATE (running), ESP_ERR_NO_MEM, ESP_FAIL (radio) */
esp_err_t classic_spp_start(const classic_spp_config_t *config);

/** Disconnect the client, stop the radio task and free the buffers. Tasks blocked in read or write
 * return first. Do not call from an event handler of CLASSIC_SPP_EVENT. */
esp_err_t classic_spp_stop(void);

/** Read up to @p size bytes, waiting up to @p wait for the first one.
 * @return bytes read, 0 on timeout, -1 when no client is connected and nothing is left to read */
int classic_spp_read(void *data, size_t size, TickType_t wait);

/** Queue @p size bytes for the client, waiting up to @p wait for buffer space.
 * @return bytes queued (less than @p size on timeout or disconnect), -1 when no client is connected */
int classic_spp_write(const void *data, size_t size, TickType_t wait);

/** Bytes that classic_spp_read() returns without waiting. */
size_t classic_spp_available(void);

/** Wait until the client's radio has acknowledged everything written.
 * @return ESP_OK, ESP_ERR_TIMEOUT, ESP_ERR_INVALID_STATE (not connected) */
esp_err_t classic_spp_flush(TickType_t wait);

bool classic_spp_is_connected(void);

/** Connect to an SPP server as its client, for example another board with this component on channel 1.
 * Waits until the serial channel is open. No pairing: the server must allow that. One attempt pages for
 * about 10 s, clients cannot connect meanwhile. The link ends like any other, with classic_spp_disconnect().
 * @param addr BD_ADDR of the server, most significant byte first
 * @param channel RFCOMM server channel, 1..30
 * @return ESP_OK, ESP_ERR_INVALID_ARG, ESP_ERR_INVALID_STATE (not started, or connected already),
 *         ESP_FAIL (no answer or refused), ESP_ERR_TIMEOUT */
esp_err_t classic_spp_connect(const uint8_t addr[6], uint8_t channel, TickType_t wait);

/** Ask the client to disconnect. Returns at once, CLASSIC_SPP_EVENT_DISCONNECTED follows. */
esp_err_t classic_spp_disconnect(void);

/** Answer inquiries or not, effective while no client is connected. */
esp_err_t classic_spp_set_discoverable(bool discoverable);

/** The BD_ADDR clients connect to, most significant byte first. Works before start. */
esp_err_t classic_spp_get_address(uint8_t addr[6]);

esp_err_t classic_spp_get_stats(classic_spp_stats_t *stats);

#ifdef __cplusplus
}
#endif

/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "classic_spp.h"

#include <stdlib.h>
#include <string.h>

#include "esp_check.h"
#include "esp_mac.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "radio.h"
#include "spp_link.h"

/* The radio timing depends on these. Kconfig selects the PHY options. */
#if CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ != US
#error "classic_spp needs the highest CPU clock: CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240=y or _160=y on the ESP32-C3"
#endif
#if CONFIG_IDF_TARGET_ESP32S3 && CONFIG_FREERTOS_UNICORE
#error "classic_spp needs both cores: unset CONFIG_FREERTOS_UNICORE"
#endif
#if CONFIG_IDF_TARGET_ESP32S3 && !CONFIG_CLASSIC_SPP_IRAM && !CONFIG_ESP32S3_INSTRUCTION_CACHE_32KB
#error "classic_spp needs CONFIG_CLASSIC_SPP_IRAM=y or CONFIG_ESP32S3_INSTRUCTION_CACHE_32KB=y"
#endif
#if CONFIG_PM_ENABLE
#error "classic_spp needs a constant CPU clock: unset CONFIG_PM_ENABLE"
#endif
#if CONFIG_BT_ENABLED
#error "classic_spp replaces the Bluetooth controller: unset CONFIG_BT_ENABLED"
#endif

#define STACK_SIZE 8192

static const char *TAG = "classic_spp";
ESP_EVENT_DEFINE_BASE(CLASSIC_SPP_EVENT);

/* Everything below lives from start to stop. */
struct server {
	struct spp_link link;
	char name[CLASSIC_SPP_NAME_MAX + 1], service[CLASSIC_SPP_NAME_MAX + 1];
	SemaphoreHandle_t started, stopped;
	int rc;
};

static struct server *g;
static volatile bool g_running;
/* Users of g besides start and stop. stop() waits for them before freeing it. */
static unsigned g_users;
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
/* Permanent, so that a stop cannot pull them from under a waiting task. */
static StaticSemaphore_t sem_store[5];
static SemaphoreHandle_t g_api, g_reader, g_writer, g_rx_wake, g_tx_wake;

static void objects_init(void)
{
	static bool done;
	static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
	portENTER_CRITICAL(&mux);
	if (!done) {
		g_api = xSemaphoreCreateMutexStatic(&sem_store[0]);
		g_reader = xSemaphoreCreateMutexStatic(&sem_store[1]);
		g_writer = xSemaphoreCreateMutexStatic(&sem_store[2]);
		g_rx_wake = xSemaphoreCreateBinaryStatic(&sem_store[3]);
		g_tx_wake = xSemaphoreCreateBinaryStatic(&sem_store[4]);
		done = true;
	}
	portEXIT_CRITICAL(&mux);
}

static struct server *enter(void)
{
	portENTER_CRITICAL(&g_mux);
	struct server *s = g_running ? g : NULL;
	if (s) g_users++;
	portEXIT_CRITICAL(&g_mux);
	return s;
}

static void leave(void)
{
	portENTER_CRITICAL(&g_mux);
	g_users--;
	portEXIT_CRITICAL(&g_mux);
}

/* Called from the radio task. */

static void wake_reader(void) { xSemaphoreGive(g_rx_wake); }
static void wake_writer(void) { xSemaphoreGive(g_tx_wake); }

static void link_changed(bool open, const uint8_t addr[6])
{
	classic_spp_peer_t peer;
	memcpy(peer.addr, addr, sizeof(peer.addr));
	esp_event_post(CLASSIC_SPP_EVENT, open ? CLASSIC_SPP_EVENT_CONNECTED : CLASSIC_SPP_EVENT_DISCONNECTED,
		       &peer, sizeof(peer), 0);
	wake_reader();
	wake_writer();
}

static void radio_task(void *arg)
{
	struct server *s = arg;
	s->rc = spp_link_init(&s->link);
	if (!s->rc) s->rc = radio_sleep_enable();
	const bool up = s->rc == 0;
	xSemaphoreGive(s->started);
	if (up) {
		s->rc = spp_link_run(&s->link);
		if (s->rc) {
			ESP_LOGE(TAG, "radio failed: %d", s->rc);
			esp_event_post(CLASSIC_SPP_EVENT, CLASSIC_SPP_EVENT_FAILED, NULL, 0, 0);
		}
	}
	radio_sleep_disable();
	xSemaphoreGive(s->stopped);
	vTaskDelete(NULL);
}

static uint32_t round_up(size_t n, uint32_t min)
{
	uint32_t size = min;
	while (size < n) size *= 2;
	return size;
}

static void destroy(struct server *s)
{
	if (s->started) vSemaphoreDelete(s->started);
	if (s->stopped) vSemaphoreDelete(s->stopped);
	free(s->link.rx.buf);
	free(s->link.tx.buf);
	free(s);
}

static esp_err_t start(const classic_spp_config_t *c)
{
	const size_t max = 1u << 20;
	ESP_RETURN_ON_FALSE(c && c->device_name && *c->device_name &&
			    strlen(c->device_name) <= CLASSIC_SPP_NAME_MAX &&
			    (!c->service_name || strlen(c->service_name) <= CLASSIC_SPP_NAME_MAX) &&
			    c->rx_gain >= CLASSIC_SPP_RX_GAIN_AUTO && c->rx_gain <= RADIO_GAIN_MAX &&
			    c->tx_power <= CLASSIC_SPP_TX_POWER_MAX && c->core < portNUM_PROCESSORS &&
			    c->priority > 0 && c->priority < configMAX_PRIORITIES &&
			    c->rx_buffer_size <= max && c->tx_buffer_size <= max,
			    ESP_ERR_INVALID_ARG, TAG, "invalid configuration");
	ESP_RETURN_ON_FALSE(!g, ESP_ERR_INVALID_STATE, TAG, "already started");
	esp_err_t err = esp_event_loop_create_default();
	if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;

	const uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
	struct server *s = heap_caps_calloc(1, sizeof(*s), caps);
	if (!s) return ESP_ERR_NO_MEM;
	struct spp_link *l = &s->link;
	l->rx.size = round_up(c->rx_buffer_size, 1024);
	l->tx.size = round_up(c->tx_buffer_size, 256);
	l->rx.buf = heap_caps_malloc(l->rx.size, caps);
	l->tx.buf = heap_caps_malloc(l->tx.size, caps);
	s->started = xSemaphoreCreateBinary();
	s->stopped = xSemaphoreCreateBinary();
	if (!l->rx.buf || !l->tx.buf || !s->started || !s->stopped) {
		destroy(s);
		return ESP_ERR_NO_MEM;
	}
	strcpy(s->name, c->device_name);
	strcpy(s->service, c->service_name ? c->service_name : c->device_name);
	l->name = s->name;
	l->service = s->service;
	l->class_of_device = c->class_of_device;
	l->rx_gain = c->rx_gain;
	l->tx_power = c->tx_power;
	l->discoverable = c->discoverable;
	l->rx_ready = wake_reader;
	l->tx_ready = wake_writer;
	l->changed = link_changed;

	if (xTaskCreatePinnedToCore(radio_task, "classic_spp", STACK_SIZE, s, c->priority, NULL, c->core) != pdPASS) {
		destroy(s);
		return ESP_ERR_NO_MEM;
	}
	xSemaphoreTake(s->started, portMAX_DELAY);
	if (s->rc) {
		ESP_LOGE(TAG, "radio start failed: %d", s->rc);
		xSemaphoreTake(s->stopped, portMAX_DELAY);
		destroy(s);
		return ESP_FAIL;
	}
	g = s;
	g_running = true;
	uint8_t a[6];
	classic_spp_get_address(a);
	ESP_LOGI(TAG, "\"%s\" ready at %02X:%02X:%02X:%02X:%02X:%02X", s->name, a[0], a[1], a[2], a[3], a[4], a[5]);
	return ESP_OK;
}

esp_err_t classic_spp_start(const classic_spp_config_t *config)
{
	objects_init();
	xSemaphoreTake(g_api, portMAX_DELAY);
	const esp_err_t err = start(config);
	xSemaphoreGive(g_api);
	return err;
}

esp_err_t classic_spp_stop(void)
{
	objects_init();
	xSemaphoreTake(g_api, portMAX_DELAY);
	struct server *s = g;
	if (s) {
		s->link.stop = true;
		xSemaphoreTake(s->stopped, portMAX_DELAY);
		portENTER_CRITICAL(&g_mux);
		g_running = false;
		portEXIT_CRITICAL(&g_mux);
		while (__atomic_load_n(&g_users, __ATOMIC_ACQUIRE)) {
			wake_reader();
			wake_writer();
			vTaskDelay(1);
		}
		g = NULL;
		destroy(s);
	}
	xSemaphoreGive(g_api);
	return s ? ESP_OK : ESP_ERR_INVALID_STATE;
}

/* Wait on a wake semaphore until the deadline. False when the time is up. */
static bool wait_until(SemaphoreHandle_t wake, TickType_t begin, TickType_t wait)
{
	if (wait == portMAX_DELAY) return xSemaphoreTake(wake, portMAX_DELAY) == pdTRUE;
	const TickType_t gone = xTaskGetTickCount() - begin;
	return gone < wait && xSemaphoreTake(wake, wait - gone) == pdTRUE;
}

int classic_spp_read(void *data, size_t size, TickType_t wait)
{
	const TickType_t begin = xTaskGetTickCount();
	struct server *s = enter();
	int n = -1;
	if (!s) return -1;
	if (xSemaphoreTake(g_reader, wait) != pdTRUE) { leave(); return 0; }
	for (;;) {
		const bool open = s->link.open && !s->link.stop;
		n = spp_ring_pop(&s->link.rx, data, size);
		if (n || !size) break;
		if (!open) { n = -1; break; }
		if (!wait_until(g_rx_wake, begin, wait)) break;
	}
	xSemaphoreGive(g_reader);
	leave();
	return n;
}

int classic_spp_write(const void *data, size_t size, TickType_t wait)
{
	const TickType_t begin = xTaskGetTickCount();
	const uint8_t *p = data;
	size_t done = 0;
	struct server *s = enter();
	if (!s) return -1;
	if (xSemaphoreTake(g_writer, wait) != pdTRUE) { leave(); return 0; }
	const uint32_t session = s->link.stats.connections;
	bool open;
	for (;;) {
		open = s->link.open && !s->link.stop && s->link.stats.connections == session;
		if (!open) break;
		done += spp_ring_push(&s->link.tx, p + done, size - done);
		if (done == size || !wait_until(g_tx_wake, begin, wait)) break;
	}
	xSemaphoreGive(g_writer);
	leave();
	return done || open ? (int)done : -1;
}

size_t classic_spp_available(void)
{
	struct server *s = enter();
	if (!s) return 0;
	const size_t n = spp_ring_used(&s->link.rx);
	leave();
	return n;
}

esp_err_t classic_spp_flush(TickType_t wait)
{
	const TickType_t begin = xTaskGetTickCount();
	struct server *s = enter();
	if (!s) return ESP_ERR_INVALID_STATE;
	esp_err_t err = ESP_OK;
	/* Two empty looks: a frame moves from the ring to the queue between the counters. */
	for (int empty = 0; empty < 2;) {
		if (!s->link.open || s->link.stop) { err = ESP_ERR_INVALID_STATE; break; }
		empty = spp_ring_used(&s->link.tx) || s->link.queued ? 0 : empty + 1;
		if (empty == 2) break;
		if (wait != portMAX_DELAY && xTaskGetTickCount() - begin >= wait) { err = ESP_ERR_TIMEOUT; break; }
		vTaskDelay(1);
	}
	leave();
	return err;
}

esp_err_t classic_spp_connect(const uint8_t addr[6], uint8_t channel, TickType_t wait)
{
	const TickType_t begin = xTaskGetTickCount();
	if (!addr || !channel || channel > 30) return ESP_ERR_INVALID_ARG;
	struct server *s = enter();
	if (!s) return ESP_ERR_INVALID_STATE;
	struct spp_link *l = &s->link;
	portENTER_CRITICAL(&g_mux);
	const bool idle = !l->connect && !l->open;
	if (idle) {
		memcpy(l->target, addr, sizeof(l->target));
		l->channel = channel;
		l->disconnect = false;
		l->connect = true;
	}
	portEXIT_CRITICAL(&g_mux);
	esp_err_t err = idle ? ESP_OK : ESP_ERR_INVALID_STATE;
	while (idle && !l->open) {
		if (!l->connect || l->stop) { err = ESP_FAIL; break; }
		if (wait != portMAX_DELAY && xTaskGetTickCount() - begin >= wait) {
			l->disconnect = true; /* ends the attempt */
			err = ESP_ERR_TIMEOUT;
			break;
		}
		vTaskDelay(1);
	}
	leave();
	return err;
}

bool classic_spp_is_connected(void)
{
	struct server *s = enter();
	if (!s) return false;
	const bool open = s->link.open;
	leave();
	return open;
}

esp_err_t classic_spp_disconnect(void)
{
	struct server *s = enter();
	if (!s) return ESP_ERR_INVALID_STATE;
	const bool open = s->link.open;
	if (open) s->link.disconnect = true;
	leave();
	return open ? ESP_OK : ESP_ERR_INVALID_STATE;
}

esp_err_t classic_spp_set_discoverable(bool discoverable)
{
	struct server *s = enter();
	if (!s) return ESP_ERR_INVALID_STATE;
	s->link.discoverable = discoverable;
	leave();
	return ESP_OK;
}

esp_err_t classic_spp_get_address(uint8_t addr[6])
{
	return addr ? esp_read_mac(addr, ESP_MAC_BT) : ESP_ERR_INVALID_ARG;
}

esp_err_t classic_spp_get_stats(classic_spp_stats_t *stats)
{
	if (!stats) return ESP_ERR_INVALID_ARG;
	struct server *s = enter();
	if (!s) return ESP_ERR_INVALID_STATE;
	*stats = s->link.stats;
	leave();
	return ESP_OK;
}

/* Internal, for the lab example: per-channel counters of 79 entries each. */
void classic_spp_channel_stats(uint16_t *rx, uint16_t *bad)
{
	struct server *s = enter();
	if (!s) return;
	memcpy(rx, s->link.channel_rx, sizeof(s->link.channel_rx));
	memcpy(bad, s->link.channel_bad, sizeof(s->link.channel_bad));
	leave();
}

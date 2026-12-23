# ESP32-S3 Classic Bluetooth SPP in software

An ESP-IDF component that gives the ESP32-S3 a **Bluetooth Classic serial port (SPP)**. The chip has only a
BLE controller, so the component runs the whole Basic Rate link in software on the raw 2.4 GHz radio.
PCs and phones see an ordinary Bluetooth serial device.

**给 ESP32-S3 加上经典蓝牙串口（SPP）的 ESP-IDF 组件**：芯片本身只有 BLE 控制器，本组件用软件实现整条 BR 链路，
电脑和手机看到的是普通蓝牙串口。

**This project is deeply inspired by [NoModem](https://github.com/jonathanmuller/NoModem)** and adapts its radio
driver, OS support and USB console. **本项目深受 [NoModem](https://github.com/jonathanmuller/NoModem) 启发。**

> **Lab prototype.** No pairing or encryption: any nearby client may connect. It uses undocumented hardware
> interfaces and is not qualified for Bluetooth or certified for radio compliance. Use test data in a controlled
> RF environment where transmission is authorized. 实验原型：无配对、无加密，请仅在允许发射的受控环境中使用。

## Use it in your project / 作为组件使用

Needs an ESP32-S3 and ESP-IDF v6.1 (tested at `9a97f6c54ec638111ce55cd36581b3c192f15207`).
In `main/idf_component.yml`:

```yaml
dependencies:
  classic_spp:
    git: https://github.com/yu1745/esp32s3-classic-bt.git
    path: components/classic_spp
```

or copy `components/classic_spp` into the `components` directory of your project. Add to `sdkconfig.defaults`:

```
CONFIG_IDF_TARGET="esp32s3"
CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240=y
CONFIG_ESP32S3_INSTRUCTION_CACHE_32KB=y
```

The component selects the PHY options it needs. The build stops with a message if another option conflicts.

```c
#include "classic_spp.h"

void app_main(void)
{
    classic_spp_config_t config = CLASSIC_SPP_CONFIG_DEFAULT();
    config.device_name = "My serial port";
    ESP_ERROR_CHECK(classic_spp_start(&config));

    static uint8_t buf[512];
    for (;;) {
        int n = classic_spp_read(buf, sizeof(buf), portMAX_DELAY);
        if (n > 0) classic_spp_write(buf, n, portMAX_DELAY);
        else vTaskDelay(pdMS_TO_TICKS(20)); /* no client */
    }
}
```

| Function | Purpose |
|---|---|
| `classic_spp_start` / `stop` | Start or stop the server. `stop` disconnects first |
| `classic_spp_read` / `write` | Byte stream with a FreeRTOS timeout. -1: no client |
| `classic_spp_available` / `flush` | Bytes waiting; wait until the client acknowledged everything |
| `classic_spp_is_connected` / `disconnect` | Link state; drop the client |
| `classic_spp_set_discoverable` | Answer inquiries or not. Connecting by address always works |
| `classic_spp_get_address` / `get_stats` | BD_ADDR; counters for errors, retransmissions and CPU load |

`CLASSIC_SPP_EVENT` reports connect, disconnect and radio failure if the default event loop exists.
[classic_spp.h](components/classic_spp/include/classic_spp.h) documents every field.

### Examples

- [echo](examples/echo): sends everything back.
- [uart_bridge](examples/uart_bridge): wireless serial port on UART1, GPIO17 TX and GPIO18 RX, 115200 baud.
  Builds, but has not been tested with a wired UART.
- [lab](examples/lab): console with radio diagnostics and benchmarks.

```sh
cd examples/echo
idf.py -p PORT flash monitor
```

### Connect a client

- Linux: `sudo rfcomm connect 0 AA:BB:CC:DD:EE:FF 1`, then use `/dev/rfcomm0`, or a Python socket
  `AF_BLUETOOTH, SOCK_STREAM, BTPROTO_RFCOMM`.
- Android: `createInsecureRfcommSocketToServiceRecord` with the SPP UUID `00001101-0000-1000-8000-00805F9B34FB`.
  Not tested. Clients that insist on pairing cannot connect.

## Limits

- One client at a time, one RFCOMM channel. Basic Rate only, no EDR.
- No Wi-Fi, BLE controller, light sleep or frequency scaling at the same time.
- The radio task occupies one core, core 1 by default. Keep other tasks and interrupts on the other one.
  Tasks on the radio core with a lower priority almost never run.
- Do not write to flash (NVS, OTA) while a client is connected: it stops the cache and the link misses its slots.
- The radio reserves 192 KiB of internal SRAM. `CONFIG_CLASSIC_SPP_MULTI_SLOT=n` reserves 128 KiB and limits the
  link to one-slot packets.
- `tx_power` defaults to 0, the weakest step. Range is short. Raise it (up to 8) only where that is permitted.
- Basic Rate protects data with a 16 bit CRC only. The receiver also refuses packets with weak symbols, which
  makes undetected errors rarer. Add your own checksum if data must be exact.

## Benchmark

ESP32-S3 (QFN56 rev v0.2, 240 MHz), `tx_power` 0, an Intel AX200 on Linux next to it, December 2026. Every byte was
checked. "Before" is commit c41b4b9 with its gain set by hand to 20; with its default gain it did not connect
in this setup.

| | Before | One-slot packets (`MULTI_SLOT=n`) | Default |
|---|---:|---:|---:|
| Echo, each way | 14.1 kB/s | 20.0 kB/s | **46.6 kB/s** |
| Client to S3 only | | 21.6 kB/s | **81.2 kB/s** |
| S3 to client only | | 20.6 kB/s | **78.6 kB/s** |
| Echo round trip, 16 bytes, p50 / p99 | 8.0 / 18.0 ms | 8.0 / 10.0 ms | 8.0 / 9.0 ms |
| Echo round trip, 512 bytes, p50 / p99 | 41.9 / 51.0 ms | 56.0 / 65.0 ms | 18.0 / 26.0 ms |
| Connect to open channel, median / max | 0.14 to 0.74 s (range) | 0.22 / 0.39 s | 0.21 / 1.27 s |
| Radio SRAM reserved | 192 KiB | 128 KiB | 192 KiB |
| Work on the radio core: idle link | 19 % | 18 % | 18 % |
| Work on the radio core: 115200 baud echo | 31 % | 32 % | 20 % |
| Work on the radio core: full speed echo | 32 % | 37 % | 26 % |

kB is 1000 bytes. The radio task polls, so its core is **100 % occupied** whenever the server runs. "Work" is the part
not spent waiting for a deadline and shows how close the code is to its limits, not time other tasks can use.
The other core stays free.

- Longest run: 6,000,000 bytes echoed in 128.6 s without an error.
- 115200 baud echo (11,520 B/s for 60 s): nothing lost, at most 364 bytes outstanding.
- 33 of 33 connections succeeded.
- Memory besides the radio banks: about 36 KB static RAM, 8 KB task stack and 16 KB default buffers.
  The component adds about 32 KB of code and 5 KB of constants in flash. The whole echo example is 273 KB.

Basic Rate itself allows at most 90.4 kB/s one way and 54.2 kB/s both ways. What is missing is mostly
repetition: 6 to 10 % of the long packets arrive damaged. Other 2.4 GHz traffic makes this vary: earlier runs in
the same place had 15 to 25 % damaged packets and echoed 30 to 42 kB/s.

## Test

`tools/test-host.sh` runs the baseband, modem, receiver and protocol tests with a C11 compiler, without a board.

Over the air, use Linux with a BR/EDR adapter, BlueZ and Python 3.9+ with Bluetooth sockets. The full harness uses
hcitool, l2ping and btmon with non-interactive sudo. Flash `examples/echo`, or `examples/lab` and enter `spp 115`.
Keep captures private as they can include device addresses and traffic.

```sh
addr=AA:BB:CC:DD:EE:FF  # the BD_ADDR printed at boot
python3 tools/spp_test/spp_harness.py "$addr"
python3 tools/spp_test/stream.py "$addr" --size 819200
python3 tools/spp_test/stream.py "$addr" --size 691200 --paced
```

For the experimental ESP32-C3 port see [C3 SPP](c3/README.md).

## Source and licenses

- [classic_spp](components/classic_spp) is the component: the API and link scheduler in `src`, modem, baseband,
  protocol code and host tests in `bt_br`, the radio driver in `esp_sdr`, OS support in `sdr_os`.
- Based on [NoModem at c47d28d](https://github.com/jonathanmuller/NoModem/tree/c47d28d62d4e1b0a96826e987c8fd857d81acecb).
  On 2026-12-19 we adapted the console, build configuration and radio timing for this
  standalone project, retaining the OS support and linker guard.
- The project uses [AGPL-3.0-or-later](LICENSE). The [radio driver](components/classic_spp/esp_sdr)
  retains GPL-3.0-or-later and builds on [ESPARGOS/esp-sdr](https://github.com/ESPARGOS/esp-sdr)
  via [esp-sdr-zephyr](https://github.com/cyber-murmel/esp-sdr-zephyr).
  The [vendored tuning tables](components/classic_spp/third_party/esp-sdr/UPSTREAM.txt) retain their
  [GPL-3.0 license](components/classic_spp/third_party/esp-sdr/LICENSE).

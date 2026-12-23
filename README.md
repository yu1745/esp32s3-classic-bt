# ESP32-S3 and ESP32-C3 Classic Bluetooth SPP in software

An ESP-IDF component that gives the ESP32-S3 and ESP32-C3 a **Bluetooth Classic serial port (SPP)**. The chips have
only a BLE controller, so the component runs the whole Basic Rate link in software on the raw 2.4 GHz radio.
PCs and phones see an ordinary Bluetooth serial device. Two boards can also connect to each other.

**给 ESP32-S3 和 ESP32-C3 加上经典蓝牙串口（SPP）的 ESP-IDF 组件**：芯片本身只有 BLE 控制器，本组件用软件实现整条
BR 链路，电脑和手机看到的是普通蓝牙串口，两块板也可以互相连接。

**This project is deeply inspired by [NoModem](https://github.com/jonathanmuller/NoModem)** and adapts its radio
driver, OS support and USB console. **本项目深受 [NoModem](https://github.com/jonathanmuller/NoModem) 启发。**

> **Lab prototype.** No pairing or encryption: any nearby client may connect. It uses undocumented hardware
> interfaces and is not qualified for Bluetooth or certified for radio compliance. Use test data in a controlled
> RF environment where transmission is authorized. 实验原型：无配对、无加密，请仅在允许发射的受控环境中使用。

## Use it in your project / 作为组件使用

Needs an ESP32-S3 or ESP32-C3 and ESP-IDF v6.1 (tested at `9a97f6c54ec638111ce55cd36581b3c192f15207`).
In `main/idf_component.yml`:

```yaml
dependencies:
  classic_spp:
    git: https://github.com/yu1745/esp32s3-classic-bt.git
    path: components/classic_spp
```

or copy `components/classic_spp` into the `components` directory of your project. For the ESP32-S3 add to `sdkconfig.defaults`
(the ESP32-C3 needs nothing):

```
CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240=y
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
| `classic_spp_connect` | Connect to a server as its client, by address and RFCOMM channel |
| `classic_spp_read` / `write` | Byte stream with a FreeRTOS timeout. -1: no client |
| `classic_spp_available` / `flush` | Bytes waiting; wait until the client acknowledged everything |
| `classic_spp_is_connected` / `disconnect` | Link state; drop the client |
| `classic_spp_set_discoverable` | Answer inquiries or not. Connecting by address always works |
| `classic_spp_get_address` / `get_stats` | BD_ADDR; counters for errors, retransmissions and CPU load |

`CLASSIC_SPP_EVENT` reports connect, disconnect and radio failure if the default event loop exists.
[classic_spp.h](components/classic_spp/include/classic_spp.h) documents every field.

### Examples

- [echo](examples/echo): sends everything back.
- [client](examples/client): connects to an echo server, for example a second board with the example above, and
  measures the link. Set the address the server logs in `idf.py menuconfig`, "SPP client example".
- [uart_bridge](examples/uart_bridge): wireless serial port on UART1, 115200 baud, GPIO17 TX and GPIO18 RX, or
  4 and 5 of the ESP32-C3.
  Builds, but has not been tested with a wired UART.
- [lab](examples/lab): console with radio diagnostics and benchmarks, ESP32-S3 only.

```sh
cd examples/echo
idf.py set-target esp32s3   # or esp32c3
idf.py -p PORT flash monitor
```

### Connect a client

- Linux: `sudo rfcomm connect 0 AA:BB:CC:DD:EE:FF 1`, then use `/dev/rfcomm0`, or a Python socket
  `AF_BLUETOOTH, SOCK_STREAM, BTPROTO_RFCOMM`.
- Android: `createInsecureRfcommSocketToServiceRecord` with the SPP UUID `00001101-0000-1000-8000-00805F9B34FB`.
  Not tested. Clients that insist on pairing cannot connect.

## Limits

- One peer at a time, one RFCOMM channel. Basic Rate only, no EDR. The ESP32-C3 uses one-slot packets only.
- No Wi-Fi, BLE controller, light sleep or frequency scaling at the same time.
- The radio task sleeps between its deadlines, and lower priorities run meanwhile. Nothing on its core may delay it:
  keep its priority above your tasks, interrupts and critical sections short. On the ESP32-S3 it lives on core 1.
- `CONFIG_CLASSIC_SPP_IRAM` keeps the component in internal RAM, about 38 KB. Without it a link suffers when other
  code uses the instruction cache.
- On the ESP32-C3 interrupts are masked for up to 0.5 ms while a packet is on the air.
- Do not write to flash (NVS, OTA) while a client is connected: it stops the cache and the link misses its slots.
- On the ESP32-S3 the radio reserves 192 KiB of internal SRAM. `CONFIG_CLASSIC_SPP_MULTI_SLOT=n` reserves 128 KiB
  and limits the link to one-slot packets. On the ESP32-C3 it takes 185 KiB, and 68 KiB of the heap cannot be used
  for DMA. The echo example has 35 KB of heap left there.
- `tx_power` defaults to 8, the strongest step, nominally -4 dBm. The output has not been measured. Step 0 is too
  weak on the ESP32-C3 even across a desk.
- Basic Rate protects data with a 16 bit CRC only. The receiver also refuses packets with weak symbols, which
  makes undetected errors rarer. Add your own checksum if data must be exact.

## Benchmark

### ESP32-S3 and a PC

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
| Radio core occupied: idle link | 100 % | 23 % | 21 to 24 % |
| Radio core occupied: 115200 baud echo | 100 % | | 32 % |
| Radio core occupied: full speed echo | 100 % | 44 % | 40 to 44 % |

kB is 1000 bytes. The rows for the radio core are newer than the others: since then the task sleeps instead of
polling. In a direct comparison both versions were equally fast. That day the same place had more interference, 35 to
40 % damaged long packets, and echoed 22 to 30 kB/s, also with both cores and the instruction cache busy.

- Longest run: 6,000,000 bytes echoed in 128.6 s without an error.
- 115200 baud echo (11,520 B/s for 60 s): nothing lost, at most 364 bytes outstanding.
- 33 of 33 connections succeeded.
- Memory besides the radio banks: about 36 KB static data, 38 KB code in RAM, 8 KB task stack and 16 KB default
  buffers.

Basic Rate itself allows at most 90.4 kB/s one way and 54.2 kB/s both ways. What is missing is mostly
repetition: 6 to 10 % of the long packets arrive damaged. Other 2.4 GHz traffic makes this vary: earlier runs in
the same place had 15 to 25 % damaged packets and echoed 30 to 42 kB/s.

### ESP32-C3 and board to board

ESP32-C3 (QFN32 rev v0.4, 160 MHz), measured with the interference mentioned above. Every byte was checked.

| Server | Client | Echo, each way | Round trip, 16 bytes |
|---|---|---:|---:|
| ESP32-C3 | PC | 11 to 14 kB/s | 9 ms |
| PC | ESP32-S3 | 17 to 21 kB/s | 11 ms |
| ESP32-C3 | ESP32-S3 | 7 to 14 kB/s | 8 to 12 ms |
| ESP32-S3 | ESP32-C3 | 4 to 11 kB/s | 7 to 12 ms |

- 115200 baud echo between PC and ESP32-C3 for 60 s: nothing lost, at most 5,635 bytes outstanding. There is little
  reserve, one run with more interference fell behind.
- The radio task takes 36 % of the ESP32-C3 on an idle link and 50 to 80 % at full speed.
- One board connects to the other in 0.1 to 1.4 s. A PC listens only every 1.28 s and takes 1 to 7 s. An attempt ends
  after 10 s: call `classic_spp_connect` again.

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

The first ESP32-C3 experiment, before the component supported that chip, is still in [c3](c3/README.md).

## Source and licenses

- [classic_spp](components/classic_spp) is the component: the API and link scheduler in `src`, modem, baseband,
  protocol code and host tests in `bt_br`, the ESP32-S3 radio driver in `esp_sdr`, OS support in `sdr_os`.
  `src/radio.h` is what a chip has to provide, `src/radio_c3.c` is the whole ESP32-C3 driver.
- Based on [NoModem at c47d28d](https://github.com/jonathanmuller/NoModem/tree/c47d28d62d4e1b0a96826e987c8fd857d81acecb).
  On 2026-12-19 we adapted the console, build configuration and radio timing for this
  standalone project, retaining the OS support and linker guard.
- The project uses [AGPL-3.0-or-later](LICENSE). The [radio driver](components/classic_spp/esp_sdr)
  retains GPL-3.0-or-later and builds on [ESPARGOS/esp-sdr](https://github.com/ESPARGOS/esp-sdr)
  via [esp-sdr-zephyr](https://github.com/cyber-murmel/esp-sdr-zephyr).
  The [vendored tuning tables](components/classic_spp/third_party/esp-sdr/UPSTREAM.txt) retain their
  [GPL-3.0 license](components/classic_spp/third_party/esp-sdr/LICENSE).

# ESP32-S3 Classic Bluetooth in software

For the experimental ESP32-C3 port and its 115200 baud equivalent echo test, see [C3 SPP](c3/README.md).

**This project is deeply inspired by [NoModem](https://github.com/jonathanmuller/NoModem).**
It adapts NoModem's radio driver, OS support and USB console to run a software Bluetooth
Basic Rate peripheral on the ESP32-S3's 2.4 GHz radio.

**本项目深受 [NoModem](https://github.com/jonathanmuller/NoModem) 启发**，沿用了它的射频驱动、系统支持和 USB 控制台，并针对经典蓝牙收发时序做了修改。当前实现的是 SPP 二进制回显，尚未接入硬件 UART。

The demo answers inquiry and page requests, follows an ACL connection and echoes binary data
on RFCOMM channel 1. It implements a subset of LMP, L2CAP, SDP and RFCOMM. Core 1 polls the
radio and handles time-critical work, including 16 MS/s GFSK reception and 40 MS/s waveform
generation. The receiver uses ESP32-S3 Xtensa vector instructions.

**Lab prototype.** Basic Rate only. No pairing, encryption, EDR or concurrent Wi-Fi.
Any nearby client may connect during a scan. Use test data in a controlled RF environment
where transmission is authorized. This firmware uses undocumented hardware interfaces
and has not been qualified for Bluetooth or certified for regulatory compliance.

## Build and run / 编译与运行

Use an ESP32-S3 with at least 4 MiB flash and the native USB Serial/JTAG port.
The tested ESP-IDF checkout was v6.1 at `9a97f6c54ec638111ce55cd36581b3c192f15207`.
Activate its environment first. Flashing replaces the board's firmware and partition table.

```sh
git clone https://github.com/yu1745/esp32s3-classic-bt.git
cd esp32s3-classic-bt
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

Record the **BD_ADDR** printed at boot. At the `spp>` prompt, enter `help` to list
commands or `spp 115` to accept connections for a 115-second scan window.
Run it again if the window expires. A link can outlive the window and ends on
detach or inactivity. Use `mscan 5` for a receive-only inquiry scan.
Commands including `spp`, `discover`, `page`, `txid`, `turnbench` and `fhsprobe` can transmit.

使用原生 USB 口，按实际情况替换串口名。启动后记下 BD_ADDR，在控制台输入
`spp 115`，再从 Linux 主机运行下方测试。仅接收可用 `mscan 5`。
固件没有配对和加密功能，请在允许发射的受控环境中使用测试数据。

## Test

Run `tools/test-host.sh` with Bash and a C11 compiler for the baseband, GFSK,
receiver and protocol tests. These run without a board.

For over-the-air testing, use Linux with a BR/EDR adapter, Python 3.9+ with Bluetooth
socket support and BlueZ. The full harness uses hcitool, l2ping and btmon, with
non-interactive sudo for l2ping and btmon. Optional serial logging requires pyserial.
Keep captures private as they can include device addresses and traffic.

```sh
addr=AA:BB:CC:DD:EE:FF  # replace with the board's BD_ADDR
python3 tools/spp_test/spp_harness.py "$addr"
python3 tools/spp_test/stream.py "$addr" --size 819200
python3 tools/spp_test/stream.py "$addr" --size 691200 --paced
```

### Measurements before standalone packaging

With an Intel AX200 on Linux, all seven default stages passed in one run, including
10/10 L2CAP pings, 40 RFCOMM echo rounds and five reconnects. Page timeouts and
retransmissions can still occur.

- Pipelined echo verified 819,200 bytes in 58.373 s, or **14,034 B/s per direction**.
- A simulated 115200 baud 8N1 source supplied 11,520 B/s for 60 s. With 112-byte
  batching, all 691,200 bytes came back intact. Peak outstanding data was 1,013 bytes
  and the last echo arrived 25 ms after the source finished.

These results describe one setup. Small immediate writes can accumulate backlog.
The paced test runs over RFCOMM and does not exercise a physical UART.

## Source and licenses

- [main](main) contains the link scheduler, console and diagnostics.
  [bt_br](components/bt_br) contains the modem, baseband, protocol code and host tests.
- Based on [NoModem at c47d28d](https://github.com/jonathanmuller/NoModem/tree/c47d28d62d4e1b0a96826e987c8fd857d81acecb).
  On 2026-12-19 we adapted the console, build configuration and radio timing for this
  standalone project, retaining the OS support and linker guard.
- The project uses [AGPL-3.0-or-later](LICENSE). The [radio driver](components/esp_sdr)
  retains GPL-3.0-or-later and builds on [ESPARGOS/esp-sdr](https://github.com/ESPARGOS/esp-sdr)
  via [esp-sdr-zephyr](https://github.com/cyber-murmel/esp-sdr-zephyr).
  The [vendored tuning tables](third_party/esp-sdr/UPSTREAM.txt) retain their
  [GPL-3.0 license](third_party/esp-sdr/LICENSE).

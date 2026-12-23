# ESP32-C3 Classic Bluetooth SPP echo

> The [classic_spp component](../README.md) now supports the ESP32-C3 and is the better choice. This directory keeps
> the experiment it grew from.

This experimental port runs a Bluetooth Basic Rate peripheral on the C3 radio.
It supports inquiry, page, single-slot ACL, a subset of LMP, L2CAP, SDP and
binary RFCOMM echo on channel 1.

**Use only with your own equipment in an authorized RF test environment.**
The PHY may emit calibration tones at startup. The firmware uses private
interfaces and has no RF compliance certification. There is no pairing,
encryption, EDR, Wi-Fi coexistence or hardware UART bridge. Do not send secrets.

## Reproduce the 115200 baud equivalent test

The test setup uses a C3 QFN32 revision 0.4 at 160 MHz, 4 MiB flash, native
USB Serial/JTAG and an Intel AX200 on Linux. Use ESP-IDF v6.1
(`9a97f6c54ec638111ce55cd36581b3c192f15207`). From this directory with
the IDF environment active, replace PORT with the C3 serial port and run

```sh
idf.py build
idf.py -p PORT flash monitor
```

Record the address printed next to `C3`. At `ready`, enter `page 30`.
The argument is the time in seconds to accept new connections. The link can
continue past the scan window. In a separate Linux terminal at the repository
root, use Python 3.9+ with Bluetooth socket support. Replace the example address.

```sh
python3 tools/spp_test/stream.py AA:BB:CC:DD:EE:FF --size 691200 --paced --chunk 127
```

The client generates a deterministic binary stream at 11,520 B/s (115200 baud,
8N1), batches it in 127-byte frames, and compares every echoed byte in order.
The test fails on a mismatch, a stalled connection, or if the simulated source
backlog reaches 8,192 bytes. Its final drain includes the last round trip.
A short unpaced throughput check uses `--size 98304 --window 1524` without
`--paced`. Allow a previous connection to disconnect before retrying.

## Console

- `page 30` listens for a directed page. `discover 30` responds to general
  inquiry. `spp 30` alternates both. Each can transmit. Use 1–120 seconds.
- `bench` checks DAC completion timing with the RF transmit path off and
  measures cached retunes. `test` runs synthetic loopback, overlapping IQ
  capture and rendering, and an inquiry detection test. Run after a fresh boot.
- `id` actively sends up to 48 test ID packets at 2479 MHz. Use only in an
  isolated setup. The console blocks during commands.

## Timing and memory

A 625 µs slot is 100,000 CPU cycles. The peripheral tracks the central's
clock with early/on-time/late access code correlations, estimates carrier
offset over the sync word and maintains gain separately for each channel.
The 79 PLL settings are calibrated at startup. The cached register sequence
takes roughly 28 µs to apply on this board, excluding settling.

The linker and heap reservations keep the middle 128 KiB SRAM bank for RX.
The DAC waveform occupies the lower 64 KiB of the next bank. The ROM also
uses the top of that bank. The driver masks interrupts during playback and
returns ownership to the CPU before any SDK calls. The task watchdog monitors
the link task instead of the idle task during a connection.

During a 376 µs capture, the CPU predicts, encodes and renders a queued
packet at 40 MS/s. It checks the peer header, acknowledgement and payload CRC
before transmitting. The live path renders the entire packet. The separate
self-test also checks a cached 71-symbol prefix optimization. The C3 uses
27-byte DH1 fragments and a 400-entry outgoing queue. Five fragments carry
a 127-byte RFCOMM payload including the L2CAP and RFCOMM overhead.

The radio work builds on [NoModem](https://github.com/jonathanmuller/NoModem)
and the [ESPARGOS C3 receiver](https://github.com/ESPARGOS/esp-sdr/blob/3ab3b65bb62f2d9427ee33c2c3b627427e729294/main/targets/esp32c3/receiver.c).
See the [project credits and licenses](../README.md#source-and-licenses).

## AX200 measurements

The paced test uses a real bidirectional RFCOMM connection. The simulated UART
source runs for 60 s and counts the 691,200 verified bytes once per direction.
The timing excludes connection setup. The console reports radio retries even
when the application receives every byte intact.

The first run with per-channel gain control verified 691,200 bytes in 60.025 s,
with 910 bytes peak backlog and 25 ms final drain. After a hardware reset the
same image verified 691,200 bytes in 60.032 s, with 1,118 bytes peak backlog
and 32 ms final drain. Both runs used the page command and 127-byte batches.
The previous global gain
version passed once but took 1.641 s to drain on a repeat, exceeding the
backlog limit. Page responses can still miss a deadline and connection setup
can require several attempts. These are measurements on one nearby pair of
devices. Long-term reliability and physical UART operation remain untested.

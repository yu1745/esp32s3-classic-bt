# ESP32-C3 bring-up

This ESP-IDF project runs a memory loopback and a short receive-only radio test.
It has no over-the-air SPP link or radio TX implementation. The root project still builds for S3.

Tested on ESP32-C3 QFN32 revision 0.4 with 4 MiB flash, ESP-IDF v6.1 and native USB.
With the IDF environment active, run from this directory (replace PORT with the C3 device).

```sh
idf.py build
idf.py -p PORT flash monitor
```

The boot test generates a DH1 packet containing one RFCOMM UIH frame for each of the
64 whitening seeds. It renders 40 MS/s IQ in RAM, resamples to 16 MS/s, tracks symbol
timing, verifies the header and CRC and checks the echo queued by the shared host.
The RFCOMM channel starts open. The final synthetic packet also exercises sync acquisition.

The radio test takes 32 separate 16,000-word snapshots at 2412 MHz and searches for
GIAC. No peer is required. Zero candidates is normal without an inquiry source.
The radio setup uses private ROM functions and skips full PHY calibration. The middle
128 KiB SRAM bank is reserved from the heap and reused after loopback. Never access it
from the CPU during capture. Register layout informed by the
[ESPARGOS C3 receiver](https://github.com/ESPARGOS/esp-sdr/blob/3ab3b65bb62f2d9427ee33c2c3b627427e729294/main/targets/esp32c3/receiver.c).
The assumed low-I sample order still needs a known RF signal for verification.

At 160 MHz, two boots gave the same means over 63 frames after warm-up.
Encoding took 10,648 cycles, rendering 42,269 and timed reception through echo
queueing 24,738. Resampling and capture are outside those timings. Rendering alone
takes 264 µs, exceeding the S3 scheduler's roughly 147 µs staging allowance.
A full scalar scan took about 464,000 cycles (2.9 ms) excluding IQ normalization.
The current scan cannot keep up with continuous 16 MS/s input.

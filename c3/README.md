# ESP32-C3 bring-up

This ESP-IDF project runs a memory loopback and a short radio capture test.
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

**RF notice.** ESP-IDF PHY initialization may emit calibration tones. Run only
in a controlled environment where transmission is authorized. The test never
hands the generated reply to a DAC. It uses private PHY functions and registers.

## Overlapping capture and reply preparation

The linker and heap reservations cover the middle 128 KiB RX bank and 64 KiB
at the start of the next bank for CPU staging. Only the RX bank is handed to
the radio. This leaves the top of SRAM, including ROM state, alone.

A queued DH1 reply can be predicted before the incoming header is known.
For a fixed LAP, cache the first 71 symbols. The shape of symbol 71
(zero-based) depends on the first header bit and must be regenerated.
While the radio writes 6,016 samples at 16 MS/s, the CPU encodes and renders
the prediction at 40 MS/s. After capture, the test checks all RX markers and
compares every staged IQ word against a separate full render. It checks the
376 µs deadline using both CPU cycles and the hardware write position.

This is a timing experiment. A real link must verify the incoming frame and
ACK before using a prediction. DAC playback, retuning and turnaround remain
untested. No continuous SPP throughput has been measured on C3.

## Inquiry detection

On boot, after the timing tests, the firmware takes 512 separate snapshots
of 16,000 samples at 2402 MHz with gain index 15. To test with Linux BlueZ,
start `hcitool inq --length=6` when the DH1 length 27 result appears. Repeat
without inquiry for a control. Each snapshot is DC-corrected and scanned
in both IQ orders. The scanner reports raw and exact matches by snapshot.
Valid hits also require an amplitude ratio of at least 3, estimated frequency
offset within ±150 kHz and positive correlation at lags 1, 2 and 4 above
half the signal power. This last test rejects off-channel signals whose
rotation can invert the discriminator after 4:1 decimation.

The register layout and gain control are informed by the
[ESPARGOS C3 receiver](https://github.com/ESPARGOS/esp-sdr/blob/3ab3b65bb62f2d9427ee33c2c3b627427e729294/main/targets/esp32c3/receiver.c).

## Board results

On a C3 v0.4 at 160 MHz, two boots each passed all 64 synthetic echoes and
both 1,024-slot staging trials. The 24-byte DH1 mean/max was 43,442/55,191
cycles and the 27-byte mean/max was 47,206/47,236. The deadline was 60,160
cycles. The prefix was prepared before timing. The reference render and
sample checks run between trials, so these are separate slots, not a live link.

With an AX200 issuing inquiry, 21 hits passed the center-channel checks in
512 snapshots with Q in the low ten bits (mean estimated CFO −53,715 Hz).
The swapped order gave no valid hits. Neither order produced a hit in the
512-snapshot control without inquiry. Raw matches alone were ambiguous.
One scalar scan still took about 2.53 ms per 1 ms capture, excluding DC
removal and hit validation. This is a duty-cycled discovery test.

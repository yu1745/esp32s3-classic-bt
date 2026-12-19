"""Measure pipelined RFCOMM echo goodput, counting each verified byte once."""
import argparse
import random
import select
import time

from spp_harness import rfcomm_connect

TARGET = 115200 // 10  # 8N1


def stream(a):
    payload = random.Random(42).randbytes(a.size)
    sent = got = peak = 0
    with rfcomm_connect(a, a.addr, a.channel, "low") as s:
        s.setblocking(False)
        start = progress = time.monotonic()
        while got < len(payload):
            elapsed = time.monotonic() - start
            due = min(len(payload), int(elapsed * TARGET)) if a.paced else len(payload)
            # A UART bridge accumulates bytes while its previous packet is
            # in flight. Flush full RFCOMM frames, then the final partial one.
            available = due if due == len(payload) else due - due % a.chunk
            end = min(available, got + a.window)
            r, w, _ = select.select([s], [s] if sent < end else [], [], 0.001 if a.paced else 1)
            if r:
                data = s.recv(8192)
                if not data:
                    raise RuntimeError(f"disconnect after {got}, sent {sent}, peak {peak}")
                if data != payload[got:got + len(data)]:
                    offset = next(i for i, v in enumerate(data) if v != payload[got+i])
                    pos = got + offset
                    resume = payload.find(data[offset:offset+16]) if len(data)-offset >= 16 else -1
                    raise RuntimeError(f"mismatch at {pos}, expected {payload[pos]}, got {data[offset]}, "
                                       f"resync position {resume}, peak {peak}")
                got += len(data)
                progress = time.monotonic()
            if w:
                sent += s.send(payload[sent:end])
            peak = max(peak, due - got)
            if time.monotonic() - progress > 8:
                raise TimeoutError(f"sent {sent}, verified {got}")
        elapsed = time.monotonic() - start
    print(f"{got} bytes verified in {elapsed:.3f}s: {got/elapsed:.1f} B/s each way")
    if a.paced:
        # A paced test includes the final round trip. Report it separately.
        print(f"8N1 source {TARGET} B/s, peak outstanding {peak} bytes, "
              f"final drain {elapsed - got/TARGET:.3f}s")
        return peak < a.window
    return got / elapsed >= TARGET


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("addr")
    p.add_argument("--channel", type=int, default=1)
    p.add_argument("--size", type=int, default=819200)
    p.add_argument("--window", type=int, default=8192)
    p.add_argument("--chunk", type=int, default=112, help="paced UART bridge flush size; use 1 for immediate writes")
    p.add_argument("--paced", action="store_true", help="simulate a 115200 baud 8N1 source")
    p.set_defaults(connect_timeout=15, io_timeout=10)
    args = p.parse_args()
    if args.size <= 0 or args.window <= 0 or args.chunk <= 0:
        p.error("size, chunk and window must be positive")
    raise SystemExit(0 if stream(args) else 1)

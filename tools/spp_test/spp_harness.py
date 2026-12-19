#!/usr/bin/env python3
"""SPP test harness: checks a Classic Bluetooth SPP peripheral stage by stage from this PC's BlueZ adapter.

Every stage needs the ones before it to work, so the first failing stage says how far the device gets:

  inquiry    the device answers an inquiry (inquiry scan + FHS)           -> hcitool inq
  name       page scan, ACL link, LMP name request                        -> hcitool name
  info       LMP version / features exchange over the ACL                 -> hcitool info
  l2ping     L2CAP signalling echo (no SDP, no RFCOMM, no security)       -> l2ping
  sdp        SDP search for the Serial Port service, gives the channel    -> own SDP client, L2CAP PSM 1
  rfcomm     RFCOMM connect + echo: random payloads, checked byte by byte -> Python RFCOMM socket
  reconnect  RFCOMM connect / echo / close, several times
  secure     as rfcomm with authentication + encryption (pair first, see --help)

Device contract for `rfcomm`, `reconnect` and `secure`: an SPP server that writes back every byte it receives,
unchanged and in order (an echo).

Each run writes <out>/<timestamp>/: results.json, hci.btsnoop (btmon, open with Wireshark or `btmon -r`), and
serial.log when --serial is given (the device's console during the run).

Examples:
  spp_harness.py --list                                 # what answers an inquiry around here
  spp_harness.py AA:BB:CC:DD:EE:FF                      # all stages, stop at the first failure
  spp_harness.py AA:BB:CC:DD:EE:FF --stages l2ping,rfcomm --channel 1 --serial /dev/ttyACM0
  spp_harness.py AA:BB:CC:DD:EE:FF --stages rfcomm --seconds 60     # soak the echo for a minute

Needs: BlueZ tools (hcitool, l2ping, btmon), passwordless sudo for l2ping/btmon, pyserial for --serial.
The optional secure stage is for other peripherals. This firmware has no pairing or encryption.
"""
import argparse
import datetime
import json
import os
import random
import re
import signal
import socket
import struct
import subprocess
import sys
import threading
import time

ALL_STAGES = ["inquiry", "name", "info", "l2ping", "sdp", "rfcomm", "reconnect", "secure"]
DEFAULT_STAGES = ["inquiry", "name", "info", "l2ping", "sdp", "rfcomm", "reconnect"]

# Linux <bluetooth/bluetooth.h>; Python's socket module does not export them.
SOL_BLUETOOTH = 274
BT_SECURITY = 4
SEC_LEVEL = {"sdp": 0, "low": 1, "medium": 2, "high": 3}


def run(cmd, timeout):
    """Run a command; (returncode, combined output). A timeout gives returncode None."""
    try:
        p = subprocess.run(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                           timeout=timeout, text=True)
        return p.returncode, p.stdout
    except subprocess.TimeoutExpired as e:
        out = e.stdout.decode(errors="replace") if isinstance(e.stdout, bytes) else (e.stdout or "")
        return None, out


class Result:
    def __init__(self, stage):
        self.stage, self.ok, self.detail, self.data, self.t0 = stage, False, "", {}, time.time()

    def done(self, ok, detail, **data):
        self.ok, self.detail, self.data = ok, detail, data
        self.data["seconds"] = round(time.time() - self.t0, 2)
        return self


# ---------------------------------------------------------------- stages

def st_inquiry(a, addr):
    r = Result("inquiry")
    code, out = run(["hcitool", "-i", a.hci, "inq", "--flush", f"--length={a.inq_length}"], a.inq_length * 1.28 + 10)
    found = re.findall(r"([0-9A-F]{2}(?::[0-9A-F]{2}){5})\s+clock offset:\s*(\S+)\s+class:\s*(\S+)", out, re.I)
    devices = [{"addr": d[0].upper(), "clock_offset": d[1], "class": d[2]} for d in found]
    if addr is None:
        return r.done(code == 0, f"{len(devices)} device(s) answered", devices=devices)
    hit = [d for d in devices if d["addr"] == addr]
    if hit:
        return r.done(True, f"answered, class {hit[0]['class']}", device=hit[0], others=len(devices) - 1)
    return r.done(False, f"no inquiry response ({len(devices)} other device(s) answered)", devices=devices,
                  raw=out[-400:])


def st_name(a, addr):
    r = Result("name")
    code, out = run(["hcitool", "-i", a.hci, "name", addr], 30)
    name = out.strip()
    if code == 0 and name:
        return r.done(True, f"name '{name}'", name=name)
    return r.done(False, "no name (page failed or LMP name request unanswered)", raw=out[-400:])


def st_info(a, addr):
    r = Result("info")
    code, out = run(["sudo", "-n", "hcitool", "-i", a.hci, "info", addr], 40)
    ver = re.search(r"LMP Version:\s*([^\n]+?)\s+LMP Subversion|LMP Version:\s*([^\n]+)", out)
    feat = re.search(r"Features(?: page 0)?:\s*(0x[0-9a-f ]+x?[0-9a-f ]*)", out, re.I)
    if code == 0 and ver:
        v = (ver.group(1) or ver.group(2)).strip()
        return r.done(True, f"LMP {v}", lmp_version=v,
                      features=feat.group(1).strip() if feat else None, raw=out[-800:])
    return r.done(False, "no LMP version/features", raw=out[-400:])


def st_l2ping(a, addr):
    r = Result("l2ping")
    code, out = run(["sudo", "-n", "l2ping", "-i", a.hci, "-c", str(a.pings), "-s", str(a.ping_size), addr],
                    a.pings * 3 + 30)
    m = re.search(r"(\d+) sent, (\d+) received, (\d+)% loss", out)
    times = [float(t) for t in re.findall(r"time ([\d.]+)ms", out)]
    if m:
        sent, recv, loss = map(int, m.groups())
        rtt = {"min": min(times), "avg": round(sum(times) / len(times), 2), "max": max(times)} if times else {}
        return r.done(recv > 0 and loss <= a.max_ping_loss, f"{recv}/{sent} echoed, rtt {rtt or '-'} ms",
                      sent=sent, received=recv, loss_pct=loss, rtt_ms=rtt)
    return r.done(False, "l2ping got no echo", raw=out[-400:])


# SDP client over L2CAP PSM 1 (sdptool's remote search is unreliable on recent BlueZ)

def de_parse(buf, i=0):
    """One SDP data element at buf[i]: (python value, next index). Sequences become lists, UUIDs ('uuid', int)."""
    hdr = buf[i]
    typ, szi = hdr >> 3, hdr & 7
    i += 1
    if typ == 0:
        return None, i
    if szi < 5:
        n = [1, 2, 4, 8, 16][szi]
    else:
        k = [1, 2, 4][szi - 5]
        n = int.from_bytes(buf[i:i + k], "big")
        i += k
    body = buf[i:i + n]
    if len(body) != n:
        raise ValueError("truncated SDP data element")
    if typ in (1, 2):
        return int.from_bytes(body, "big", signed=typ == 2), i + n
    if typ == 3:
        return ("uuid", int.from_bytes(body, "big")), i + n
    if typ in (4, 8):
        return body.decode(errors="replace"), i + n
    if typ == 5:
        return bool(body[0]), i + n
    if typ in (6, 7):
        out, j = [], 0
        while j < n:
            v, j = de_parse(body, j)
            out.append(v)
        return out, i + n
    raise ValueError(f"SDP data element type {typ}")


def uuid16(v):
    """A UUID element as its 16-bit alias when it is a Bluetooth base UUID."""
    if isinstance(v, tuple) and v[0] == "uuid":
        u = v[1]
        return u >> 96 if u > 0xFFFFFFFF and (u & ((1 << 96) - 1)) == 0x00001000800000805F9B34FB else u
    return None


def sdp_search(addr, uuid, timeout=20):
    """ServiceSearchAttributeRequest for a 16-bit UUID, all attributes: list of {attr_id: value} records."""
    s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_SEQPACKET, socket.BTPROTO_L2CAP)
    s.settimeout(timeout)
    s.connect((addr, 1))
    try:
        data, cont, tid = b"", b"\x00", 1
        while True:
            params = (bytes([0x35, 3, 0x19]) + uuid.to_bytes(2, "big") + b"\xff\xff" +
                      bytes([0x35, 5, 0x0A, 0, 0, 0xFF, 0xFF]) + cont)
            s.send(bytes([0x06]) + tid.to_bytes(2, "big") + len(params).to_bytes(2, "big") + params)
            rsp = s.recv(4096)
            if len(rsp) < 5:
                raise ValueError(f"short SDP response {rsp.hex()}")
            if rsp[0] == 0x01:
                raise ValueError(f"SDP error response, code 0x{int.from_bytes(rsp[5:7], 'big'):04x}")
            if rsp[0] != 0x07 or int.from_bytes(rsp[1:3], "big") != tid:
                raise ValueError(f"unexpected SDP PDU {rsp[:5].hex()}")
            n = int.from_bytes(rsp[5:7], "big")
            data += rsp[7:7 + n]
            cont = rsp[7 + n:]
            tid += 1
            if not cont or cont[0] == 0:
                break
    finally:
        s.close()
    lists, _ = de_parse(data) if data else ([], 0)
    records = []
    for rec in lists:
        records.append({rec[k]: rec[k + 1] for k in range(0, len(rec) - 1, 2)})
    return records


def rfcomm_channel(record):
    """RFCOMM server channel from attribute 0x0004 (ProtocolDescriptorList)."""
    for proto in record.get(0x0004) or []:
        if isinstance(proto, list) and proto and uuid16(proto[0]) == 0x0003 and len(proto) > 1:
            return proto[1]
    return None


def st_sdp(a, addr, state):
    r = Result("sdp")
    try:
        recs = sdp_search(addr, 0x1101)  # Serial Port
    except (OSError, ValueError) as e:
        return r.done(False, f"SDP query failed: {e}")
    chans = [c for c in (rfcomm_channel(x) for x in recs) if c]
    names = [x.get(0x0100) for x in recs]
    if chans:
        state.setdefault("channel", chans[0])
        return r.done(True, f"Serial Port on RFCOMM channel {chans[0]} (name {names[0]!r})", channels=chans,
                      records=len(recs))
    return r.done(False, f"SDP answered, but no Serial Port record with an RFCOMM channel ({len(recs)} record(s))")


def rfcomm_connect(a, addr, channel, level):
    s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
    s.setsockopt(SOL_BLUETOOTH, BT_SECURITY, struct.pack("BB", SEC_LEVEL[level], 0))
    s.settimeout(a.connect_timeout)
    s.connect((addr, channel))
    s.settimeout(a.io_timeout)
    return s


def echo_round(s, payload):
    """Send payload, read it back; seconds taken. Raises on mismatch or timeout."""
    t = time.time()
    s.sendall(payload)
    got = bytearray()
    while len(got) < len(payload):
        chunk = s.recv(len(payload) - len(got))
        if not chunk:
            raise ConnectionError(f"closed after {len(got)}/{len(payload)} bytes")
        got += chunk
    if bytes(got) != payload:
        bad = next(i for i, (x, y) in enumerate(zip(got, payload)) if x != y)
        raise ValueError(f"echo differs at byte {bad} of {len(payload)}")
    return time.time() - t


def echo_test(a, s, seconds, rounds):
    rng = random.Random(a.seed)
    sizes = [1, 2, 7, 16, 64, 127, 128, 255, 256, 600, 1000, 1021, a.max_payload]
    lat, nbytes, n, t_end = [], 0, 0, time.time() + seconds
    while n < rounds or time.time() < t_end:
        size = sizes[n] if n < len(sizes) else rng.randint(1, a.max_payload)
        size = min(size, a.max_payload)
        payload = bytes(rng.getrandbits(8) for _ in range(size))
        lat.append(echo_round(s, payload))
        nbytes += size
        n += 1
    busy = sum(lat)
    return {"rounds": n, "bytes": nbytes, "latency_ms": {"min": round(min(lat) * 1e3, 1),
            "median": round(sorted(lat)[len(lat) // 2] * 1e3, 1), "max": round(max(lat) * 1e3, 1)},
            "echo_kbps": round(nbytes * 8 * 2 / busy / 1e3, 1) if busy else None}


def channel_of(a, state):
    return a.channel or state.get("channel")


def st_rfcomm(a, addr, state, level="low", stage="rfcomm"):
    r = Result(stage)
    ch = channel_of(a, state)
    if not ch:
        return r.done(False, "no RFCOMM channel (run sdp first or give --channel)")
    try:
        t = time.time()
        s = rfcomm_connect(a, addr, ch, level)
        conn_s = time.time() - t
    except OSError as e:
        return r.done(False, f"connect to channel {ch} failed: {e}", channel=ch)
    try:
        stats = echo_test(a, s, a.seconds, a.rounds)
    except (OSError, ValueError) as e:
        return r.done(False, f"echo failed: {e}", channel=ch)
    finally:
        s.close()
    return r.done(True, f"channel {ch}: {stats['rounds']} echoes, {stats['bytes']} bytes ok, "
                  f"median {stats['latency_ms']['median']} ms, ~{stats['echo_kbps']} kbit/s both ways",
                  channel=ch, connect_s=round(conn_s, 2), security=level, **stats)


def st_reconnect(a, addr, state):
    r = Result("reconnect")
    ch = channel_of(a, state)
    if not ch:
        return r.done(False, "no RFCOMM channel (run sdp first or give --channel)")
    times = []
    for i in range(a.reconnects):
        try:
            t = time.time()
            s = rfcomm_connect(a, addr, ch, "low")
            echo_round(s, b"reconnect %d" % i)
            s.close()
            times.append(time.time() - t)
            time.sleep(a.reconnect_gap)
        except (OSError, ValueError) as e:
            return r.done(False, f"cycle {i + 1}/{a.reconnects} failed: {e}", ok_cycles=i)
    return r.done(True, f"{a.reconnects} cycles, connect+echo {min(times):.2f}-{max(times):.2f} s",
                  cycles=a.reconnects, max_s=round(max(times), 2))


# ---------------------------------------------------------------- capture

class Capture:
    """btmon (HCI trace) and the device console in the background while the stages run."""

    def __init__(self, a, outdir):
        self.btmon = self.ser = self.thread = None
        self.stop_flag = threading.Event()
        if not a.no_btmon:
            self.btmon = subprocess.Popen(["sudo", "-n", "btmon", "-i", a.hci, "-w",
                                           os.path.join(outdir, "hci.btsnoop")],
                                          stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                          stderr=subprocess.DEVNULL)
            time.sleep(0.5)
        if a.serial:
            import serial  # pyserial
            self.ser = serial.Serial(a.serial, 115200, timeout=0.2)
            self.log = open(os.path.join(outdir, "serial.log"), "wb")
            self.thread = threading.Thread(target=self._pump, daemon=True)
            self.thread.start()

    def _pump(self):
        while not self.stop_flag.is_set():
            data = self.ser.read(4096)
            if data:
                self.log.write(data)
                self.log.flush()

    def mark(self, text):
        if self.ser:
            self.log.write(f"\n##### harness: {text} #####\n".encode())

    def close(self):
        self.stop_flag.set()
        if self.thread:
            self.thread.join(1)
            self.ser.close()
            self.log.close()
        if self.btmon:
            self.btmon.send_signal(signal.SIGINT)
            try:
                self.btmon.wait(3)
            except subprocess.TimeoutExpired:
                self.btmon.kill()


# ---------------------------------------------------------------- main

def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("addr", nargs="?", help="device BD_ADDR, AA:BB:CC:DD:EE:FF")
    p.add_argument("--list", action="store_true", help="only list what answers an inquiry")
    p.add_argument("--stages", default=",".join(DEFAULT_STAGES), help=f"comma list from {ALL_STAGES}")
    p.add_argument("--keep-going", action="store_true", help="run later stages after a failure")
    p.add_argument("--hci", default="hci0")
    p.add_argument("--channel", type=int, help="RFCOMM channel (default: from the sdp stage)")
    p.add_argument("--inq-length", type=int, default=8, help="inquiry length in 1.28 s units (default 8)")
    p.add_argument("--pings", type=int, default=10)
    p.add_argument("--ping-size", type=int, default=44)
    p.add_argument("--max-ping-loss", type=int, default=0, help="allowed l2ping loss in %% (default 0)")
    p.add_argument("--rounds", type=int, default=40, help="minimum echo rounds")
    p.add_argument("--seconds", type=float, default=0, help="keep echoing at least this long")
    p.add_argument("--max-payload", type=int, default=1000, help="largest echo payload in bytes")
    p.add_argument("--reconnects", type=int, default=5)
    p.add_argument("--reconnect-gap", type=float, default=1.0)
    p.add_argument("--connect-timeout", type=float, default=20)
    p.add_argument("--io-timeout", type=float, default=10)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--serial", help="device console to log during the run, e.g. /dev/ttyACM0")
    p.add_argument("--no-btmon", action="store_true")
    p.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "runs"))
    a = p.parse_args()

    addr = a.addr.upper() if a.addr else None
    if a.list:
        res = st_inquiry(a, None)
        for d in res.data.get("devices", []):
            _, nm = run(["hcitool", "-i", a.hci, "name", d["addr"]], 15)
            print(f"{d['addr']}  class {d['class']}  {nm.strip()}")
        return 0
    if not addr or not re.fullmatch(r"[0-9A-F]{2}(:[0-9A-F]{2}){5}", addr):
        p.error("give the device address (or --list)")
    stages = [s.strip() for s in a.stages.split(",") if s.strip()]
    bad = [s for s in stages if s not in ALL_STAGES]
    if bad:
        p.error(f"unknown stage(s) {bad}")

    outdir = os.path.join(a.out, datetime.datetime.now().strftime("%Y%m%d-%H%M%S"))
    os.makedirs(outdir, exist_ok=True)
    cap = Capture(a, outdir)
    state, results = {}, []
    try:
        for st in stages:
            # close() queues DISC asynchronously. Apply the same reconnect gap
            # to the first cycle as to the four following cycles.
            if st == "reconnect" and results and results[-1].stage == "rfcomm":
                time.sleep(a.reconnect_gap)
            cap.mark(f"stage {st} begins")
            print(f"[{st}] ...", flush=True)
            if st == "inquiry":
                r = st_inquiry(a, addr)
            elif st == "name":
                r = st_name(a, addr)
            elif st == "info":
                r = st_info(a, addr)
            elif st == "l2ping":
                r = st_l2ping(a, addr)
            elif st == "sdp":
                r = st_sdp(a, addr, state)
            elif st == "rfcomm":
                r = st_rfcomm(a, addr, state)
            elif st == "reconnect":
                r = st_reconnect(a, addr, state)
            else:
                r = st_rfcomm(a, addr, state, level="medium", stage="secure")
            results.append(r)
            cap.mark(f"stage {st} {'PASS' if r.ok else 'FAIL'}: {r.detail}")
            print(f"[{st}] {'PASS' if r.ok else 'FAIL'}  {r.detail}", flush=True)
            if not r.ok and not a.keep_going:
                break
    finally:
        cap.close()

    reached = next((r.stage for r in results if not r.ok), None)
    summary = {"addr": addr, "time": outdir.rsplit("/", 1)[-1], "all_passed": reached is None and
               len(results) == len(stages), "first_failure": reached,
               "results": [{"stage": r.stage, "ok": r.ok, "detail": r.detail, **r.data} for r in results]}
    with open(os.path.join(outdir, "results.json"), "w") as f:
        json.dump(summary, f, indent=2)
    print(f"\n{'ALL PASSED' if summary['all_passed'] else 'FIRST FAILURE: ' + str(reached)}   ({outdir})")
    return 0 if summary["all_passed"] else 1


if __name__ == "__main__":
    sys.exit(main())

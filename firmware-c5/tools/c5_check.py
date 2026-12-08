#!/usr/bin/env python3
"""Check of the ESP32-C5 firmware: load it into RAM, ask it who it is, optionally time the decimator and the USB stream.

1. Loads the receiver image (firmware-c5/build/iq-source.bin, or rx-c5.bin of an installed package) into the C5's RAM through the board's USB-UART bridge (CH343), with
   `esptool --chip esp32c5 --no-stub load-ram`. Nothing is written to the flash; a reset brings back what the flash holds.
2. Waits for the native USB-Serial-JTAG port (303a:1001) and sends CTL_INFO 0..4 with the control protocol of
   firmware/protocol/control.h (the framing of src/espdr/nb.py).
3. Optionally (--dspbench, --usbbench) runs the shared stream code's own tests, NB_DSPBENCH and NB_BENCH, as
   `espdr_nb dspbench` / `bench` do for the S3 (those refuse the C5: other firmware id, radio not up yet).

    python firmware-c5/tools/c5_check.py                    # find both ports, load, query
    python firmware-c5/tools/c5_check.py --no-load          # only query an image that already runs
    python firmware-c5/tools/c5_check.py --bridge-port /dev/cu.usbmodemBRIDGE --port /dev/cu.usbmodemNATIVE
    python firmware-c5/tools/c5_check.py --run 600          # stream test: fails if a single sample is lost

Needs pyserial and esptool (both in ESP-IDF's Python environment).
"""
import argparse
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from espdr import board, nb  # noqa: E402

C5_FIRMWARE_ID = 0x49514305           # firmware-c5/src/board.h
INFO_NAMES = {0: "firmware id", 1: "MAC bytes 0-3", 2: "MAC bytes 4-5", 3: "build flags"}
ONE_CORE_BUDGET = 240_000   # cycles per 16000-pair unit at 16 Msps on one 240 MHz core (the S3 has 480k on each of two)


def c5_image(override=None):
    """The receiver image to load: `override`, else the source tree's build, else the installed package's rx-c5.bin.
    On a computer without ESP-IDF (a Raspberry Pi, the CardputerZero) the package's image is the usual one."""
    if override:
        image = Path(override)
        if not image.exists():
            sys.exit(f"{image}: not found")
        return image
    build = ROOT / "firmware-c5" / "build" / "iq-source.bin"
    if build.exists():
        return build
    try:
        return board.image_path(board.RX, chip=board.C5)
    except board.BoardError as e:
        sys.exit(str(e))


def load(bridge, image):
    # Underscore spellings: ESP-IDF v5.5 ships esptool v4, which knows only these; esptool v5 still accepts them.
    cmd = [sys.executable, "-m", "esptool", "--chip", "esp32c5", "--port", bridge, "--before", "default_reset",
           "--after", "no_reset", "--no-stub", "load_ram", str(image)]
    print("$", " ".join(cmd))
    rc = subprocess.call(cmd)
    if rc != 0:
        sys.exit(f"esptool failed (exit {rc})")


def read_breadcrumb(bridge):
    """Resets the chip into the ROM loader and reads the firmware's last bring-up line from RAM (0x4081FF00,
    firmware-c5/src/platform.c). The RAM image stops; the flash is not touched."""
    import struct
    import tempfile
    with tempfile.TemporaryDirectory() as d:
        out = Path(d) / "crumb.bin"
        cmd = [sys.executable, "-m", "esptool", "--chip", "esp32c5", "--port", bridge, "--before", "default_reset",
               "--after", "no_reset", "--no-stub", "dump_mem", "0x4081FF00", "128", str(out)]
        if subprocess.call(cmd, stdout=subprocess.DEVNULL) != 0 or not out.exists():
            print("breadcrumb: esptool could not read it")
            return
        raw = out.read_bytes()
    magic, count = struct.unpack("<II", raw[:8])
    if magic != 0xC5B00700:
        print(f"breadcrumb: none (magic 0x{magic:08X})")
        return
    text = raw[8:].split(b"\0", 1)[0].decode("ascii", "replace").strip()
    print(f"breadcrumb: {count} lines written, the last one: {text!r}")


def wait_native(hint, timeout):
    if hint:
        return hint
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        found = board.native_ports()
        if len(found) == 1:
            return found[0]
        if len(found) > 1:
            sys.exit(f"several native ports found ({', '.join(found)}); choose one with --port")
        time.sleep(0.3)
    sys.exit("no native USB port (303a:1001) appeared; is the board's native USB-C port connected?")


def show_boot_lines(link, seconds):
    """Prints the firmware's bring-up lines ("#C5 ...") for a few seconds, before the protocol parser would drop them."""
    end = time.monotonic() + seconds
    raw = bytearray()
    while time.monotonic() < end:
        raw += link.ser.read(4096)
    text = raw.decode("ascii", "replace")
    for line in text.splitlines():
        print("  firmware:", line)
    if not raw:
        print(f"  firmware: (nothing in {seconds:.0f} s)")


def dspbench(link):
    """Cycles of the shared decimator (dsp.c, plain C path on RISC-V) for one unit of noise; as nb.cmd_dspbench."""
    for r2 in (4, 3, 2):
        for fmt, name in ((1, "cs8"), (0, "cs16")):
            _, diff = link.command(nb.NB_DSPBENCH, r2 | fmt << 4 | nb.NB_DSP_VERIFY)
            _, cycles = link.command(nb.NB_DSPBENCH, r2 | fmt << 4 | nb.NB_DSP_PROFILE_RESET)
            print(f"NB_DSPBENCH R2={r2} {name}: {cycles} cycles ({cycles / 16000:.1f} per pair, "
                  f"{100 * cycles / ONE_CORE_BUDGET:.0f}% of one core at 16 Msps); verify: {diff} bytes differ")


C5_SET_LO_KHZ = 0x60   # firmware-c5/src/board.h


def tune_test(link, freqs_mhz, gain):
    """Tunes the C5 (C5_SET_LO_KHZ) and sets the gain (ESP_SET_GAIN); prints what the firmware reports."""
    _, g = link.command(nb.ESP_SET_GAIN, gain)
    print(f"ESP_SET_GAIN {gain}: in effect {g}")
    for mhz in freqs_mhz:
        _, khz = link.command(C5_SET_LO_KHZ, int(round(mhz * 1000)))
        print(f"C5_SET_LO_KHZ {mhz} MHz: in effect {khz} kHz; ESP_STAT_LO_HZ (15) {link.stat(15)}")


TX_OP_TEMP = 46   # firmware/protocol/transmit.h; the C5 answers it in the receiver build too


def temp_test(link, readings):
    """Chip temperature with TX_OP_TEMP and the S3's conversion (src/espdr/txlink.py, chip_temperature)."""
    for k in range(readings):
        _, v = link.command(TX_OP_TEMP, 2)
        idx, raw = v >> 24, (v & 0xFFFFFF) / 16.0
        print(f"TX_OP_TEMP range {idx}: raw {raw:.2f} -> {0.4386 * raw - 27.88 * (idx - 2) - 20.52:.1f} C")
        time.sleep(1.0)


C5_BURST = 0x61   # firmware-c5/src/board.h
RATES_MSPS = (80, 40, 20, 10, 8, 4)


def burst(link, rate_index, count, path):
    """One raw burst from the dump engine (C5_BURST): count I/Q words at RATES_MSPS[rate_index]; saved as interleaved
    int16 I, Q (.cs16, 10-bit values) when a path is given."""
    import struct
    link.send(C5_BURST, rate_index << 16 | count)
    if not link._fill(4 * count, 5.0):
        raise nb.ProtocolError(f"burst: only {len(link.buf)} of {4 * count} bytes")
    raw = link._take(4 * count)
    status, sent = link._response(C5_BURST, timeout=2.0)
    if status != 0:
        raise nb.ProtocolError(f"burst: status {status}")
    words = struct.unpack(f"<{count}I", raw)

    def s10(v):
        return v - 1024 if v & 512 else v
    i = [s10((w >> 10) & 1023) for w in words]
    q = [s10(w & 1023) for w in words]
    mean_i, mean_q = sum(i) / count, sum(q) / count
    rms = (sum((a - mean_i) ** 2 + (b - mean_q) ** 2 for a, b in zip(i, q)) / count) ** 0.5
    print(f"C5_BURST {RATES_MSPS[rate_index]} MS/s, {sent} words: I {min(i)}..{max(i)} (mean {mean_i:.1f}), "
          f"Q {min(q)}..{max(q)} (mean {mean_q:.1f}), rms {rms:.1f} counts of 512")
    if path:
        with open(path, "wb") as f:
            f.write(struct.pack(f"<{2 * count}h", *[v for pair in zip(i, q) for v in pair]))
        print(f"  saved to {path}")


def stream_test(link, seconds, save, save_samples=65536):
    """ESP_RUN with Jochen's stream (nb.Link.run): cs8, R2 = 4 (250 kS/s). Counts packets and samples, checks the
    sample index for gaps, and saves the first `save_samples` samples as int16 I/Q (.cs16) when asked."""
    import struct
    link.command(nb.NB_SET_FORMAT, 1)
    link.command(nb.NB_SET_DECIM, 4)
    kept = bytearray()

    def sink(h, payload):
        if save and len(kept) < 2 * save_samples and h["format"] == 1:
            kept.extend(payload)                     # cs8 as it comes; widened to cs16 after the run
    t0 = time.monotonic()
    status, value, st = link.run(seconds, sink)
    dt = time.monotonic() - t0
    rate = st["samples"] / dt if dt else 0
    print(f"ESP_RUN {seconds} s: status {status}, value {value}; {st['packets']} packets, {st['samples']} samples "
          f"in {dt:.1f} s = {rate / 1e3:.1f} kS/s; lost {st['lost']}, bad {st['bad']}, skipped {st['skipped']}, "
          f"dropped {st['dropped']}")
    clean = status == 0 and st["packets"] > 0 and not (st["lost"] or st["bad"] or st["skipped"] or st["dropped"])
    stats = {name: link.stat(i) for name, i in (("status", 0), ("units", 3), ("bytes", 5), ("ticks", 9),
                                                ("service_max", 11), ("dropped_units", 32),
                                                ("dma_int_start", 1), ("dma_int_parlio", 2), ("dma_int_100us", 4),
                                                ("dma_state", 7))}
    print("  firmware:", ", ".join(f"{k} {v}" for k, v in stats.items()))
    if stats["ticks"]:
        print(f"  ring: {stats['bytes'] / (stats['ticks'] / 16e6) / 1e6:.3f} MB/s against the system timer")
    if save and kept:
        with open(save, "wb") as f:
            f.write(struct.pack(f"<{len(kept)}h", *struct.unpack(f"<{len(kept)}b", bytes(kept))))
        print(f"  first {len(kept) // 2} samples saved to {save}")
    print("stream test passed" if clean else "stream test FAILED")
    return clean


def usbbench(link, seconds):
    r = link.bench(seconds, 0)
    mbs = r["host_bytes"] / r["seconds"] / 1e6 if r["seconds"] else 0
    print(f"NB_BENCH: {r['host_bytes']} bytes in {r['seconds']:.2f} s = {mbs:.3f} MB/s; firmware sent {r['esp_bytes']}; "
          f"{r['bad']} bad blocks")


def open_native(port, timeout=8.0):
    """Opens the native port. Loading resets the chip, and the port signs on again on USB: until it has, opening it
    fails with 'Resource busy'."""
    import serial
    end = time.monotonic() + timeout
    while True:
        try:
            return nb.open_link(port)
        except (serial.SerialException, OSError):
            if time.monotonic() > end:
                raise
            time.sleep(0.2)


def query(port, boot_seconds, dsp=False, usb_seconds=0, tune=None, gain=40, temps=0, bursts=None, run=0, run_save=None,
          run_save_samples=65536):
    link = open_native(port)
    values = {}
    stream_ok = None
    try:
        show_boot_lines(link, boot_seconds)
        for arg in sorted(INFO_NAMES):
            link.send(nb.CTL_INFO, arg)
            status, value = link._response(nb.CTL_INFO, timeout=2.0)
            values[arg] = (status, value)
            print(f"CTL_INFO {arg} ({INFO_NAMES[arg]}): status {status}, value 0x{value:08X} ({value})")
        print(f"ESP_STAT_RADIO: {link.stat(nb.ESP_STAT_RADIO)} (1 = not brought up yet)")
        if tune:
            tune_test(link, tune, gain)
        if temps:
            temp_test(link, temps)
        for rate_index, count, path in bursts or ():
            burst(link, rate_index, count, path)
        if run:
            stream_ok = stream_test(link, run, run_save, run_save_samples)
        if dsp:
            dspbench(link)
        if usb_seconds:
            usbbench(link, usb_seconds)
    finally:
        link.ser.close()
    return values, stream_ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bridge-port", help="the CH343 port (default: found by USB id)")
    ap.add_argument("--port", help="the native USB port of the running firmware (default: found by USB id)")
    ap.add_argument("--image", help="image to load (default: firmware-c5/build/iq-source.bin, else rx-c5.bin of the package)")
    ap.add_argument("--no-load", action="store_true", help="do not load, only query")
    ap.add_argument("--tune", type=float, nargs="+", metavar="MHZ", help="tune to these frequencies (C5_SET_LO_KHZ)")
    ap.add_argument("--gain", type=int, default=40, help="gain index for --tune (default 40)")
    ap.add_argument("--burst", nargs=2, metavar=("RATE_MSPS", "COUNT"), action="append",
                    help="raw burst from the dump engine at 80/40/20/10/8/4 MS/s (repeatable); after --tune")
    ap.add_argument("--save", help="save the bursts as interleaved int16 I/Q, PATH-<n>.cs16")
    ap.add_argument("--run", type=int, default=0, metavar="SECONDS", help="stream for so long (ESP_RUN, 250 kS/s cs8)")
    ap.add_argument("--run-save", help="save the stream's first samples as .cs16 (--run-save-samples, default 64 k)")
    ap.add_argument("--run-save-samples", type=int, default=65536, metavar="N", help="how many samples --run-save keeps (default 65536)")
    ap.add_argument("--temp", type=int, default=0, metavar="N", help="read the chip temperature N times, 1 s apart")
    ap.add_argument("--dspbench", action="store_true", help="time the decimator (NB_DSPBENCH)")
    ap.add_argument("--usbbench", type=int, default=0, metavar="SECONDS", help="USB throughput test (NB_BENCH)")
    ap.add_argument("--breadcrumb", action="store_true",
                    help="if the firmware does not answer, read its last bring-up line from RAM (resets the chip)")
    ap.add_argument("--boot-seconds", type=float, default=5.0, help="how long to show the firmware's bring-up lines (default 5)")
    args = ap.parse_args()

    if not args.no_load:
        image = c5_image(args.image)
        bridge = board.find_bridge(args.bridge_port)
        if not bridge:
            sys.exit("no USB-UART bridge (CH343) found; connect the board's UART USB-C port or give --bridge-port")
        load(bridge, image)
    port = wait_native(args.port, timeout=10.0)
    print(f"native port: {port}")
    bursts = [(RATES_MSPS.index(int(r)), int(c), f"{args.save}-{n}.cs16" if args.save else None)
              for n, (r, c) in enumerate(args.burst or [])]
    try:
        values, stream_ok = query(port, args.boot_seconds, args.dspbench, args.usbbench, args.tune, args.gain, args.temp, bursts,
                       args.run, args.run_save, args.run_save_samples)
    except Exception as e:  # noqa: BLE001 - report it
        values = stream_ok = None
        print(f"no answer: {e}")
    if values is None:
        if args.breadcrumb:
            read_breadcrumb(board.find_bridge(args.bridge_port))
        sys.exit(1)

    ok = values[0] == (0, C5_FIRMWARE_ID) and all(status == 0 for status, _ in values.values())
    ok = ok and stream_ok is not False
    mac = values[1][1].to_bytes(4, "little") + values[2][1].to_bytes(2, "little")
    print(f"MAC {mac.hex(':')}")
    print("check passed" if ok else "check FAILED")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()

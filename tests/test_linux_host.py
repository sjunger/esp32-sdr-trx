"""Linux as the host (Raspberry Pi, M5Stack CardputerZero): port names, the udev rule, the C5 check's image choice and its
stream verdict. USB devices are mocked; no hardware is needed."""
import importlib.util
import re
from pathlib import Path
from types import SimpleNamespace

import pytest

from espdr import board, nb

ROOT = Path(__file__).resolve().parents[1]


def load_c5_check():
    spec = importlib.util.spec_from_file_location("c5_check", ROOT / "firmware-c5" / "tools" / "c5_check.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def linux_ports(*entries):
    return lambda: [SimpleNamespace(device=dev, vid=vid, pid=pid) for dev, vid, pid in entries]


# A C5 board with both cables on Linux: the CH343 is a CDC-ACM device (cdc_acm, /dev/ttyACM*) like the native port;
# a CH340 or CP210x would be /dev/ttyUSB*. The order of the names says nothing; only the USB ids tell them apart.
C5_BOTH = (("/dev/ttyACM0", 0x303A, 0x1001), ("/dev/ttyACM1", 0x1A86, 0x55D3), ("/dev/ttyAMA0", None, None),
           ("/dev/ttyS0", None, None))


def test_linux_ports_are_told_apart_by_usb_id(monkeypatch):
    monkeypatch.setattr(board, "_ports", linux_ports(*C5_BOTH))
    assert board.native_ports() == ["/dev/ttyACM0"]
    assert board.bridge_ports() == ["/dev/ttyACM1"]
    assert board.find_native() == "/dev/ttyACM0"
    assert board.find_bridge() == "/dev/ttyACM1"


def test_mode_b_has_only_the_native_port(monkeypatch):
    monkeypatch.setattr(board, "_ports", linux_ports(("/dev/ttyACM0", 0x303A, 0x1001)))
    assert board.find_bridge() is None
    assert board.find_native() == "/dev/ttyACM0"


def test_a_ch340_bridge_is_a_ttyusb_device(monkeypatch):
    monkeypatch.setattr(board, "_ports", linux_ports(("/dev/ttyUSB0", 0x1A86, 0x7523)))
    assert board.find_bridge() == "/dev/ttyUSB0"
    assert board.find_native() is None


def test_the_udev_rule_covers_every_known_usb_id():
    rule = (ROOT / "udev" / "70-espdr.rules").read_text()
    ids = {(int(v, 16), int(p, 16)) for v, p in
           re.findall(r'^SUBSYSTEM=="tty", ATTRS\{idVendor\}=="([0-9a-f]{4})", ATTRS\{idProduct\}=="([0-9a-f]{4})"', rule, re.M)}
    assert ids == board.BRIDGES | {board.NATIVE}
    for line in rule.splitlines():
        if line.startswith("SUBSYSTEM"):
            assert 'ENV{ID_MM_DEVICE_IGNORE}="1"' in line and 'TAG+="uaccess"' in line


def test_c5_check_prefers_the_build_then_the_package(monkeypatch, tmp_path):
    c5 = load_c5_check()
    image = tmp_path / "own.bin"
    image.write_bytes(b"x")
    assert c5.c5_image(str(image)) == image
    with pytest.raises(SystemExit, match="not found"):
        c5.c5_image(str(tmp_path / "missing.bin"))

    monkeypatch.setattr(c5, "ROOT", tmp_path)                     # a tree without a build, as on the CardputerZero
    package = tmp_path / "rx-c5.bin"
    monkeypatch.setattr(c5.board, "image_path", lambda kind, override=None, chip=board.S3: package)
    assert c5.c5_image() == package

    def missing(kind, override=None, chip=board.S3):
        raise board.BoardError("no ESP32-C5 receiver image found")
    monkeypatch.setattr(c5.board, "image_path", missing)
    with pytest.raises(SystemExit, match="no ESP32-C5 receiver image"):
        c5.c5_image()


@pytest.mark.parametrize("kw, passed", [(dict(), True), (dict(drop_every=50), False), (dict(garbage=True), False)])
def test_c5_check_stream_verdict(kw, passed, capsys):
    c5 = load_c5_check()
    link = nb.Link(nb.FakeSerial(**kw))
    assert c5.stream_test(link, 0, None) is passed
    assert ("stream test passed" if passed else "stream test FAILED") in capsys.readouterr().out

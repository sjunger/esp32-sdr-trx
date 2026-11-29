"""The ESP32-C5 port's host side (firmware-c5/): chip detection, image choice, tuning commands, frequency bands."""
import pytest

from espdr import board, nb, rtltcp


class FakeLink:
    """Answers commands like the firmware; records them."""

    def __init__(self, fid):
        self.fid, self.ops = fid, []

    def command(self, op, arg=0, allow=(nb.CTL_OK,)):
        self.ops.append((op, arg))
        if op == nb.CTL_INFO:
            return nb.CTL_OK, self.fid
        if op == nb.C5_SET_LO_KHZ:
            return nb.CTL_OK, arg
        return nb.CTL_OK, arg

    def stat(self, index):
        return 0


def test_check_firmware_knows_both_chips():
    for fid, chip in ((nb.FIRMWARE_ID, "esp32s3"), (nb.FIRMWARE_ID_C5, "esp32c5")):
        link = FakeLink(fid)
        assert nb.check_firmware(link) == chip
        assert link.chip == chip
    with pytest.raises(nb.ProtocolError, match="unexpected firmware id"):
        nb.check_firmware(FakeLink(0x12345678))


def test_c5_tunes_in_khz_without_rate_and_width():
    link = FakeLink(nb.FIRMWARE_ID_C5)
    nb.check_firmware(link)
    link.ops.clear()
    lo = nb.configure_receiver(link, 5_760_065_000, 4, nb.FORMATS["cs8"], 4, 120)
    ops = dict(link.ops)
    assert lo == 5_760_065_000
    assert ops[nb.C5_SET_LO_KHZ] == 5_760_065
    assert ops[nb.ESP_SET_GAIN] == nb.C5_GAIN_MAX            # clamped to the C5's highest index
    assert nb.ESP_SET_RATE not in ops and nb.ESP_SET_WIDTH not in ops and nb.ESP_SET_LO not in ops


def test_s3_tuning_is_unchanged():
    link = FakeLink(nb.FIRMWARE_ID)
    nb.check_firmware(link)
    link.ops.clear()
    nb.configure_receiver(link, 2_400_000_000, 4, nb.FORMATS["cs8"], 4, 60)
    assert [op for op, _ in link.ops][:3] == [nb.ESP_SET_RATE, nb.ESP_SET_WIDTH, nb.ESP_SET_LO]


def test_c5_bands_clamp_to_the_nearest():
    c5 = "esp32c5"
    assert rtltcp.clamp_lo(2_320_000_000, c5) == 2_320_000_000
    assert rtltcp.clamp_lo(5_760_000_000, c5) == 5_760_000_000
    assert rtltcp.clamp_lo(2_000_000_000, c5) == 2_200_000_000
    assert rtltcp.clamp_lo(3_000_000_000, c5) == 2_600_000_000
    assert rtltcp.clamp_lo(4_500_000_000, c5) == 4_900_000_000
    assert rtltcp.clamp_lo(7_000_000_000, c5) == 5_950_000_000
    assert rtltcp.clamp_lo(1_000_000_000) == rtltcp.LO_MIN        # the S3's single range as before


def test_c5_image_is_the_c5_build(tmp_path, monkeypatch):
    for kind, build in ((board.RX, "build"), (board.TX, "build-tx")):
        try:
            p = board.image_path(kind, chip=board.C5)
            assert p.parent.name in (build, "images")
        except board.BoardError as e:
            assert "make -C firmware-c5" in str(e)
    image = tmp_path / "rx-c5.bin"
    image.write_bytes(b"\xe9")
    assert board.image_path(board.RX, str(image), board.C5) == image


def test_load_asks_the_rom_loader_for_the_chip(monkeypatch):
    seen = {}
    monkeypatch.setattr(board, "detect_chip", lambda bridge=None, native=False: board.C5)
    monkeypatch.setattr(board, "find_bridge", lambda hint=None: "/dev/ttyUSB0")

    def fake_image(kind, override=None, chip=board.S3):
        seen["chip"] = chip
        return "x.bin"

    def fake_esptool(args, what, chip=board.S3):
        seen["esptool_chip"] = chip
    monkeypatch.setattr(board, "image_path", fake_image)
    monkeypatch.setattr(board, "_esptool", fake_esptool)
    monkeypatch.setattr(board, "_wait_native", lambda timeout=10.0: "/dev/ttyACM0")
    assert board.load_ram(board.RX, log=lambda m: None) == "/dev/ttyACM0"
    assert seen == {"chip": board.C5, "esptool_chip": board.C5}


def test_transmit_bands_per_chip():
    from espdr import txlink
    assert txlink.in_band(5_760_000_000, "esp32c5") and txlink.in_band(2_350_000_000, "esp32c5")
    assert not txlink.in_band(5_760_000_000, "esp32s3") and txlink.in_band(2_350_000_000, "esp32s3")
    assert txlink.in_band(5_760_000_000)                         # before the chip is known: any chip's band
    for hz in (2_319_900_000, 2_500_000_000, 5_649_900_000, 5_850_100_000):
        assert not txlink.in_band(hz)
    assert txlink.lo_word(5_760_000_000) == 0xA00000             # the word fits the protocol's 24 bits at 6 cm

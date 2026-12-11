import struct

import pytest

import proteus32_protocol as proto
from conftest import FakeSerial, read_frame


def progress_frame(nonce, session, prom, verify):
    payload = struct.pack("<IIBB", nonce, session, prom, verify) + bytes(54)
    checksum = (proto.CMD_IAP_PROGRESS + sum(payload)) & 0xFFFF
    return bytes([0xAA, 0x55, proto.CMD_IAP_PROGRESS, 0]) + payload + bytes(
        [checksum & 0xFF, checksum >> 8, 0x55, 0xAA]
    )


class FastClock:
    def __init__(self):
        self.now = 0.0

    def time(self):
        self.now += 0.001
        return self.now

    def sleep(self, duration):
        self.now += duration


class FlashModel(FakeSerial):
    def __init__(self, *, drop=None, legacy=False, delayed_ack=False,
                 bad_nonce=False, change_session=False):
        super().__init__()
        self.drop = drop
        self.legacy = legacy
        self.delayed_ack = delayed_ack
        self.bad_nonce = bad_nonce
        self.change_session = change_session
        self.session = 0
        self.prom = 0
        self.verify = 0
        self.delayed = b""
        self.dropped = False
        self.progress_queries = 0

    def write(self, data):
        data = bytes(data)
        self.writes.append(data)
        cmd = data[2]
        if cmd == proto.CMD_IAP_PROGRESS:
            if self.legacy:
                return len(data)
            nonce = struct.unpack_from("<I", data, 4)[0]
            self.progress_queries += 1
            if self.bad_nonce:
                nonce ^= 1
            session = self.session
            if self.change_session and self.progress_queries >= 2:
                session ^= 0x100
            self.rx.extend(self.delayed)
            self.delayed = b""
            self.rx.extend(progress_frame(nonce, session, self.prom, self.verify))
        elif cmd == proto.CMD_IAP_READ:
            self.rx.extend(read_frame(bytes(64)))
        elif cmd == proto.CMD_IAP_ERASE:
            self.session = struct.unpack_from("<I", data, 4)[0]
            self.prom = self.verify = 0
            self.rx.extend(bytes.fromhex("AA55000055AA"))
        elif cmd in (proto.CMD_IAP_PROM, proto.CMD_IAP_VERIFY):
            stage = "prom" if cmd == proto.CMD_IAP_PROM else "verify"
            lose = self.drop == (stage, "request") and not self.dropped
            lose_ack = self.drop == (stage, "ack") and not self.dropped
            if not lose:
                if cmd == proto.CMD_IAP_PROM:
                    self.prom += 1
                else:
                    self.verify += 1
            if lose or lose_ack:
                self.dropped = True
                if lose_ack and self.delayed_ack:
                    self.delayed = bytes.fromhex("AA55000055AA")
            else:
                self.rx.extend(bytes.fromhex("AA55000055AA"))
        return len(data)


@pytest.fixture
def fast_protocol_clock(monkeypatch):
    clock = FastClock()
    monkeypatch.setattr(proto, "time", clock)


def run_image(monkeypatch, serial, *, verify=True, image=None):
    monkeypatch.setattr(proto, "TIMEOUT_CMD", 0.02)
    data = image if image is not None else bytes([0xFF]) * 64
    nonces = proto.ProgressNonce()
    sid = 0x13572468
    return proto.flash_image(serial, data, verify, sid, not serial.legacy, nonces)


@pytest.mark.parametrize("stage", ["prom", "verify"])
@pytest.mark.parametrize("loss", ["request", "ack"])
def test_extended_recovers_lost_request_or_ack(stage, loss, monkeypatch, fast_protocol_clock):
    serial = FlashModel(drop=(stage, loss), delayed_ack=(loss == "ack"))
    result = run_image(monkeypatch, serial)
    assert result[:3] == (True, proto.ST_OK, None)
    assert serial.prom == serial.verify == 1
    assert sum(packet[2] == proto.CMD_IAP_ERASE for packet in serial.writes) == 1
    assert sum(packet[2] == (proto.CMD_IAP_PROM if stage == "prom" else proto.CMD_IAP_VERIFY)
               for packet in serial.writes) == (2 if loss == "request" else 1)


def test_extended_handles_identical_ff_block_and_maximum_page(monkeypatch, fast_protocol_clock):
    serial = FlashModel()
    result = run_image(monkeypatch, serial, verify=False,
                       image=bytes([0xFF]) * proto.MAX_FLASH_SIZE)
    assert result[:3] == (True, proto.ST_OK, None)
    assert serial.prom == proto.MAX_FLASH_SIZE // proto.BLOCK_SIZE == 252
    assert serial.verify == 0
    assert sum(packet[2] == proto.CMD_IAP_PROM for packet in serial.writes) == 252


def test_progress_scanner_discards_delayed_ack_and_accepts_split_frame():
    nonce = 0x12345678
    payload = (nonce, 0xAABBCCDD, 1, 0)
    fake = FakeSerial(rx=bytes.fromhex("AA55000055AA") + progress_frame(*payload), chunk_size=7)
    got, error = proto.wait_progress_response(fake, nonce, timeout=0.1)
    assert error is None
    assert got == payload


@pytest.mark.parametrize("fault", ["nonce", "session"])
def test_progress_identity_fault_fails_closed(monkeypatch, fast_protocol_clock, fault):
    serial = FlashModel(bad_nonce=(fault == "nonce"), change_session=(fault == "session"))
    result = run_image(monkeypatch, serial)
    assert result[0] is False
    assert serial.prom == (0 if fault == "nonce" else 1)
    assert sum(packet[2] == proto.CMD_IAP_ERASE for packet in serial.writes) == 1
    assert all(packet[2] != proto.CMD_IAP_END for packet in serial.writes)


def test_legacy_loss_barriers_then_restarts_once_from_zero(monkeypatch, fast_protocol_clock):
    serial = FlashModel(drop=("prom", "ack"), legacy=True)
    result = run_image(monkeypatch, serial)
    assert result[:3] == (True, proto.ST_OK, None)
    erases = [packet for packet in serial.writes if packet[2] == proto.CMD_IAP_ERASE]
    assert len(erases) == 2
    assert all(packet == proto.make_packet(proto.CMD_IAP_ERASE, addr=proto.FLASH_BASE)
               for packet in erases)
    assert serial.writes.count(proto.make_packet(proto.CMD_IAP_READ, addr=proto.FLASH_BASE)) >= 2


@pytest.mark.parametrize("size", [0, 1, proto.MAX_FLASH_SIZE + 64])
def test_invalid_image_rejected_before_erase(monkeypatch, fast_protocol_clock, size):
    serial = FlashModel()
    result = run_image(monkeypatch, serial, image=bytes(size))
    assert result[0] is False
    assert serial.writes == []

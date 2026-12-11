"""Shared PROTEUS32 protocol layer (revision 2, BOOTLOADER_TZ.md v1.0).

Single source of truth for the frame format, statuses, timeouts and
transport rules used by both clients in this repository:
bootloader_gui.py (GUI) and proteus32_3.py (CLI).

Keeps the copies from drifting: the READ-frame parsing fix originally
landed in only one of the scripts, and the END-ACK timeout diverged from
TIMEOUT_CMD in the other. Protocol changes must be made here and here only.

PROTOCOL_REV = 2: works ONLY with bootloader revision 2 (iap.c/h v2.0.0).
Incompatible with the old bootloader (v1): VERIFY-with-data and READ are
not supported there, and its END writes the magic word 0x5AA55AA5
(WL damage). Keep clients and bootloader in lockstep.
"""

import secrets
import struct
import time

import serial

PROTOCOL_REV = 2

SYNC_HEAD1 = 0xAA
SYNC_HEAD2 = 0x55

CMD_IAP_PROM   = 0x80
CMD_IAP_ERASE  = 0x81
CMD_IAP_VERIFY = 0x82
CMD_IAP_END    = 0x83
CMD_IAP_READ   = 0x84
CMD_IAP_PROGRESS = 0x85

ST_OK         = 0x00
ST_ERR        = 0x01
ST_ERR_RANGE  = 0x02
ST_ERR_VERIFY = 0x03
ST_DICT = {
    ST_OK:         "OK",
    ST_ERR:        "ошибка выполнения команды",
    ST_ERR_RANGE:  "нарушение границ app-области (защита WL)",
    ST_ERR_VERIFY: "VERIFY: несовпадение данных",
}

FLASH_BASE = 0x08000000
FLASH_APP_END = 0x08003F00   # 16128 Б — конец app-области, граница WL_FLASH
FLASH_USER_END = 0x08004000  # конец всего user-flash (для READ)
MAX_FLASH_SIZE = FLASH_APP_END - FLASH_BASE  # 16128
BLOCK_SIZE = 64
MAX_RETRIES = 3

TIMEOUT_ERASE = 10.0
TIMEOUT_CMD = 3.0
TIMEOUT_PROGRESS = 0.25
MAX_PAGE_RETRIES = 2
MAX_SESSION_RESTARTS = 1

IAP_BREAK_SECONDS = 0.05
IAP_PROBE_SECONDS = 0.08
SWIO_BAUD = 8_000_000
SWIO_BIT_ONE = 0xFE
SWIO_BIT_ZERO = 0xC0


def make_packet(cmd, addr=FLASH_BASE, data=None):
    """Build a request frame per TZ 3.5.1: AA 55 CMD LEN PAYLOAD CKL CKH 55 AA.

    ERASE/END: LEN=0, ERASE carries 4 addr bytes (ignored, part of the CK);
               END carries nothing (per spec vector AA 55 83 00 83 00 55 AA).
    VERIFY:    LEN=0x40, payload = 4 addr-stub bytes + 64 expected bytes.
    READ:      LEN=4, payload = addr, u32 LE.
    GET_PROGRESS: LEN=4, payload = nonce, u32 LE.
    PROM:      LEN=0x40, payload = 64 data bytes.
    """
    if cmd == CMD_IAP_ERASE:
        payload = bytearray([cmd, 0]) + struct.pack("<I", addr)
        data = None
    elif cmd == CMD_IAP_END:
        payload = bytearray([cmd, 0])
        data = None
    elif cmd == CMD_IAP_PROM:
        payload = bytearray([cmd, len(data)])
    elif cmd == CMD_IAP_VERIFY:
        payload = bytearray([cmd, 0x40])
        payload += struct.pack("<I", addr)
    elif cmd == CMD_IAP_READ:
        payload = bytearray([cmd, 4])
        payload += struct.pack("<I", addr)
    elif cmd == CMD_IAP_PROGRESS:
        payload = bytearray([cmd, 4])
        payload += struct.pack("<I", addr)
    else:
        raise ValueError("unknown command 0x%02X" % cmd)

    if data is not None:
        payload += data

    checksum = sum(payload) & 0xFFFF
    return bytes([
        SYNC_HEAD1,
        SYNC_HEAD2,
        *payload,
        checksum & 0xFF,
        (checksum >> 8) & 0xFF,
        SYNC_HEAD2,
        SYNC_HEAD1,
    ])


def parse_base_response(raw):
    """Parse a 6-byte base response. Returns (ok, status).

    ok = True only for AA 55 00 00 55 AA (ST_OK). For other statuses ok=False,
    status carries the code so the caller can spell out the error.
    """
    if raw is None:
        return False, None
    if len(raw) < 6:
        return False, None
    if raw[0] != SYNC_HEAD1 or raw[1] != SYNC_HEAD2 or raw[2] != 0x00:
        return False, None
    status = raw[3]
    if raw[4] != SYNC_HEAD2 or raw[5] != SYNC_HEAD1:
        return False, None
    return status == ST_OK, status


def wait_response(ser, timeout=TIMEOUT_CMD):
    """Read one base response frame (6 bytes). Returns raw bytes or None."""
    buf = bytearray()
    deadline = time.time() + timeout
    while time.time() < deadline:
        if ser.in_waiting:
            buf += ser.read(min(ser.in_waiting, 6 - len(buf)))
            if len(buf) >= 6:
                break
        time.sleep(0.001)
    return bytes(buf)


def _check_data_frame(frame, cmd, nonce=None):
    """Validate a READ/GET_PROGRESS data frame and return its payload."""
    if len(frame) < 4 + BLOCK_SIZE + 4:
        return None
    if frame[:4] != bytes([SYNC_HEAD1, SYNC_HEAD2, cmd, 0]):
        return None

    skips = (0, 4) if cmd == CMD_IAP_READ else (0,)
    for skip in skips:
        if len(frame) < 4 + skip + BLOCK_SIZE + 4:
            continue
        data = frame[4 + skip:4 + skip + BLOCK_SIZE]
        checksum_offset = 4 + skip + BLOCK_SIZE
        checksum = (cmd + sum(data)) & 0xFFFF
        if (frame[checksum_offset] != (checksum & 0xFF)
                or frame[checksum_offset + 1] != (checksum >> 8)
                or frame[checksum_offset + 2:checksum_offset + 4] != bytes([SYNC_HEAD2, SYNC_HEAD1])):
            continue
        if cmd == CMD_IAP_PROGRESS:
            reply_nonce, session_id, prom_count, verify_count = struct.unpack_from("<IIBB", data)
            max_pages = MAX_FLASH_SIZE // BLOCK_SIZE
            if reply_nonce != nonce or prom_count > max_pages or verify_count > max_pages:
                continue
            if any(data[10:]):
                continue
            return (reply_nonce, session_id, prom_count, verify_count)
        return bytes(data)
    return None


def _wait_data_response(ser, cmd, timeout=TIMEOUT_CMD, nonce=None):
    """Scan UART frames until a valid READ or matching progress reply arrives.

    Base ACK/ERR frames and responses for other requests are discarded. This
    drains delayed ACKs ahead of the ordered response to the barrier/query.
    """
    frame_len = 4 + BLOCK_SIZE + 4
    buf = bytearray()
    deadline = time.time() + timeout
    bad_header = False
    bad_checksum = False
    while time.time() < deadline:
        if ser.in_waiting:
            buf += ser.read(min(ser.in_waiting, 256))

        while buf:
            sync = buf.find(bytes([SYNC_HEAD1, SYNC_HEAD2]))
            if sync < 0:
                buf[:] = bytes([SYNC_HEAD1]) if buf[-1] == SYNC_HEAD1 else b""
                break
            if sync:
                del buf[:sync]
            if len(buf) < 4:
                break

            response_cmd = buf[2]
            if response_cmd == 0:
                if len(buf) < 6:
                    break
                _, status = parse_base_response(buf[:6])
                if status is not None:
                    # Preserve the last 0xAA in case it starts the expected
                    # frame immediately after a truncated ACK.
                    del buf[:5]
                    continue

            if response_cmd == cmd:
                if cmd == CMD_IAP_READ and len(buf) >= frame_len + 4:
                    payload = _check_data_frame(buf[:frame_len + 4], cmd)
                    if payload is not None:
                        del buf[:frame_len + 4]
                        return payload, None
                if len(buf) < frame_len:
                    break
                payload = _check_data_frame(buf[:frame_len], cmd, nonce=nonce)
                if payload is not None:
                    del buf[:frame_len]
                    return payload, None
                bad_checksum = True
                if cmd == CMD_IAP_READ and len(buf) < frame_len + 4:
                    break
            else:
                bad_header = True

            del buf[0]
        time.sleep(0.001)
    if cmd == CMD_IAP_READ and bad_checksum:
        return None, "контрольная сумма READ не совпадает"
    if cmd == CMD_IAP_READ and bad_header:
        return None, "неверный заголовок кадра READ"
    if cmd == CMD_IAP_READ:
        return None, "неполный кадр READ (получено %d байт)" % len(buf)
    return None, "неполный или некорректный кадр 0x%02X" % cmd


def wait_read_response(ser, timeout=TIMEOUT_CMD):
    """Read a checksummed 64-byte READ response, tolerating split USB reads."""
    return _wait_data_response(ser, CMD_IAP_READ, timeout=timeout)


def wait_progress_response(ser, nonce, timeout=TIMEOUT_PROGRESS):
    """Wait for a GET_PROGRESS response echoing this request's nonce."""
    return _wait_data_response(ser, CMD_IAP_PROGRESS, timeout=timeout, nonce=nonce)


def new_session_id():
    """Return a nonzero session identifier distinct from the legacy stub."""
    session_id = secrets.randbits(32)
    while session_id in (0, FLASH_BASE):
        session_id = secrets.randbits(32)
    return session_id


class ProgressNonce:
    """Generate distinct progress nonces within one host operation."""

    def __init__(self):
        self.value = secrets.randbits(32)

    def next(self):
        self.value = (self.value + 1) & 0xFFFFFFFF
        return self.value


def get_progress(ser, nonces, timeout=TIMEOUT_PROGRESS):
    nonce = nonces.next()
    ser.write(make_packet(CMD_IAP_PROGRESS, addr=nonce))
    ser.flush()
    progress, error = wait_progress_response(ser, nonce, timeout=timeout)
    return progress, error


def probe_progress_support(ser, nonces, timeout=TIMEOUT_PROGRESS):
    """Detect GET_PROGRESS only from a valid response with the request nonce."""
    progress, error = get_progress(ser, nonces, timeout=timeout)
    return progress is not None, progress, error


def send_packet(ser, packet, timeout=TIMEOUT_CMD):
    """Send a packet with retries (3x, reset_input_buffer between attempts).

    Returns (ok, status_or_error):
      ok=True        -> ACK (ST_OK)
      ok=False, code -> ST code (0x01/0x02/0x03) or None if no response.
    """
    for _ in range(MAX_RETRIES):
        ser.reset_input_buffer()
        ser.write(packet)
        ser.flush()

        ok, status = parse_base_response(wait_response(ser, timeout))
        if ok:
            return True, status
        if status is not None:
            # Bootloader answered with an error code — no point retrying the
            # whole frame (guards/verify are idempotent, resend won't help).
            return False, status

    return False, None


def send_packet_once(ser, packet, timeout=TIMEOUT_CMD):
    """Send one stateful command without retransmitting it after a timeout."""
    ser.write(packet)
    ser.flush()
    return parse_base_response(wait_response(ser, timeout=timeout))


def send_read_barrier(ser, timeout=TIMEOUT_CMD):
    """Send exactly one READ and drain earlier ACKs before any ERASE."""
    packet = make_packet(CMD_IAP_READ, addr=FLASH_BASE)
    ser.write(packet)
    ser.flush()
    return wait_read_response(ser, timeout=timeout)


def erase_session(ser, session_id, progress_supported, nonces, timeout=TIMEOUT_ERASE, abort_check=None):
    """Erase once, confirming the new session or barriering every legacy retry."""
    # Rev 2 ignores the ERASE stub, but preserving its historical value keeps
    # every legacy-mode request byte-for-byte identical to earlier clients.
    packet = make_packet(CMD_IAP_ERASE, addr=session_id if progress_supported else FLASH_BASE)
    if abort_check is not None and abort_check():
        return False, None, "Операция отменена"
    if not progress_supported:
        barrier, error = send_read_barrier(ser)
        if barrier is None:
            return False, None, "READ-барьер перед ERASE не пройден: %s" % error
        if abort_check is not None and abort_check():
            return False, None, "Операция отменена"
    ok, status = send_packet_once(ser, packet, timeout=timeout)

    if progress_supported:
        if status is not None and not ok:
            return False, status, "ERASE отклонён загрузчиком"
        progress, error = get_progress(ser, nonces)
        expected = (session_id, 0, 0)
        if progress is None:
            return False, None, "нет достоверного ответа GET_PROGRESS после ERASE: %s" % error
        if progress[1:] != expected:
            return False, None, "GET_PROGRESS не подтвердил новую пустую сессию"
        return True, ST_OK, None

    if ok:
        return True, status, None
    if status is not None:
        return False, status, "ERASE отклонён загрузчиком"

    # Rev 2 has no session ID in its ACK. Require a valid READ response to
    # drain the old ACK before retrying ERASE, and bound the retry count.
    barrier, error = send_read_barrier(ser)
    if barrier is None:
        return False, None, "READ-барьер перед повторным ERASE не пройден: %s" % error
    if abort_check is not None and abort_check():
        return False, None, "Операция отменена"
    ok, status = send_packet_once(ser, packet, timeout=timeout)
    if ok:
        return True, status, None
    if status is not None:
        return False, status, "повторный ERASE отклонён загрузчиком"
    return False, None, "нет ACK ERASE после одного повтора с READ-барьером"


def send_page_with_recovery(
    ser, packet, expected_before, expected_after, session_id, progress_supported,
    nonces, timeout=TIMEOUT_CMD, abort_check=None,
):
    """Send one PROM/VERIFY once, then reconcile timeouts using progress or READ."""
    attempts = MAX_PAGE_RETRIES + 1 if progress_supported else 1
    for attempt in range(attempts):
        if abort_check is not None and abort_check():
            return False, None, False, "Операция отменена"
        ok, status = send_packet_once(ser, packet, timeout=timeout)
        if ok:
            return True, status, False, None
        if status is not None:
            return False, status, False, None
        if not progress_supported:
            barrier, error = send_read_barrier(ser)
            if barrier is None:
                return False, None, False, "READ-барьер не прошёл: %s" % error
            return False, None, True, "ACK Rev 2 потерян, требуется ERASE и возврат к блоку 0"

        if abort_check is not None and abort_check():
            return False, None, False, "Операция отменена"
        progress, error = get_progress(ser, nonces)
        if progress is None:
            return False, None, False, "нет валидного GET_PROGRESS: %s" % error
        if progress[1] != session_id:
            return False, None, False, "GET_PROGRESS сообщил другую сессию"
        counts = progress[2:]
        if counts == expected_after:
            return True, ST_OK, False, None
        if counts != expected_before:
            return False, None, False, "GET_PROGRESS сообщил неожиданный прогресс"
        if attempt + 1 == attempts:
            return False, None, False, "счётчик не продвинулся после ограниченных повторов"

    return False, None, False, "повтор страницы исчерпан"


def confirm_progress(ser, session_id, expected_counts, nonces):
    """Confirm the final extended-protocol session state before END."""
    progress, error = get_progress(ser, nonces)
    if progress is None:
        return False, "нет валидного GET_PROGRESS: %s" % error
    if progress[1] != session_id:
        return False, "GET_PROGRESS сообщил другую сессию"
    if progress[2:] != expected_counts:
        return False, "GET_PROGRESS не совпадает с итоговыми счётчиками"
    return True, None


def flash_image(
    ser, data, do_verify, session_id, progress_supported, nonces,
    abort_check=None, on_progress=None, on_stage=None,
):
    """Erase and transfer an image with shared ACK recovery for CLI and GUIs.

    Returns (ok, status, error, stage, block_index). A legacy Rev 2 timeout
    causes at most one READ-barriered ERASE and a complete restart at block 0.
    """
    if not data or len(data) > MAX_FLASH_SIZE or len(data) % BLOCK_SIZE:
        return False, None, "размер образа должен быть кратен 64 Б и не превышать 16128 Б", "image", None
    blocks = len(data) // BLOCK_SIZE
    if on_stage is not None:
        on_stage("erase")
    ok, status, error = erase_session(
        ser, session_id, progress_supported, nonces, abort_check=abort_check,
    )
    if not ok:
        return False, status, error, "erase", None

    session_restarts = 0
    while True:
        restart = False
        if on_stage is not None:
            on_stage("program")
        for idx in range(blocks):
            if abort_check is not None and abort_check():
                return False, None, "Операция отменена", "cancelled", idx
            offset = idx * BLOCK_SIZE
            packet = make_packet(CMD_IAP_PROM, data=data[offset:offset + BLOCK_SIZE])
            ok, status, restart_required, error = send_page_with_recovery(
                ser, packet, (idx, 0), (idx + 1, 0), session_id,
                progress_supported, nonces, abort_check=abort_check,
            )
            if restart_required:
                if session_restarts >= MAX_SESSION_RESTARTS:
                    return False, None, "лимит перезапуска сессии исчерпан", "program", idx
                ok, status, error = erase_session(
                    ser, session_id, progress_supported, nonces,
                    abort_check=abort_check,
                )
                if not ok:
                    return False, status, error, "erase", idx
                session_restarts += 1
                restart = True
                if on_progress is not None:
                    on_progress("restart", 0, blocks)
                break
            if not ok:
                return False, status, error, "program", idx
            if on_progress is not None:
                on_progress("program", idx + 1, blocks)
        if restart:
            continue

        if do_verify:
            if on_stage is not None:
                on_stage("verify")
            for idx in range(blocks):
                if abort_check is not None and abort_check():
                    return False, None, "Операция отменена", "cancelled", idx
                offset = idx * BLOCK_SIZE
                packet = make_packet(
                    CMD_IAP_VERIFY,
                    addr=FLASH_BASE + offset,
                    data=data[offset:offset + BLOCK_SIZE],
                )
                ok, status, restart_required, error = send_page_with_recovery(
                    ser, packet, (blocks, idx), (blocks, idx + 1), session_id,
                    progress_supported, nonces, abort_check=abort_check,
                )
                if restart_required:
                    if session_restarts >= MAX_SESSION_RESTARTS:
                        return False, None, "лимит перезапуска сессии исчерпан", "verify", idx
                    ok, status, error = erase_session(
                        ser, session_id, progress_supported, nonces,
                        abort_check=abort_check,
                    )
                    if not ok:
                        return False, status, error, "erase", idx
                    session_restarts += 1
                    restart = True
                    if on_progress is not None:
                        on_progress("restart", 0, blocks)
                    break
                if not ok:
                    return False, status, error, "verify", idx
                if on_progress is not None:
                    on_progress("verify", idx + 1, blocks)
            if restart:
                continue

        if abort_check is not None and abort_check():
            return False, None, "Операция отменена", "cancelled", None
        if progress_supported:
            expected = (blocks, blocks if do_verify else 0)
            ok, error = confirm_progress(ser, session_id, expected, nonces)
            if not ok:
                return False, None, error, "progress", None
        return True, ST_OK, None, None, None


def send_read_packet(ser, packet, timeout=TIMEOUT_CMD):
    """Send a READ request with retries and collect the data frame answer.

    Same transport policy as send_packet (MAX_RETRIES attempts,
    reset_input_buffer between attempts), but the expected answer is the
    72/76-byte READ data frame, not the 6-byte base response. Returns
    (data, None) on success, (None, error_message) otherwise.
    """
    err = None
    for _ in range(MAX_RETRIES):
        ser.reset_input_buffer()
        ser.write(packet)
        ser.flush()
        block, err = wait_read_response(ser, timeout=timeout)
        if block is not None:
            return block, None
    return None, err


def send_end_best_effort(ser, timeout=TIMEOUT_CMD):
    """Send END once (no retries) and wait for its ACK best-effort.

    The bootloader jumps into the application right after END, so the ACK
    can be lost on the wire; per TZ 4.3 p.5 a missing ACK is not an error.
    The wait uses TIMEOUT_CMD (3 s) like every other command, not a shorter
    hardcode. Returns (ok, status): ok=True only on a confirmed ST_OK ACK.
    """
    ser.reset_input_buffer()
    ser.write(make_packet(CMD_IAP_END))
    ser.flush()
    ok, status = parse_base_response(wait_response(ser, timeout=timeout))
    return ok, status


def probe_protocol_v2(ser, timeout=TIMEOUT_CMD):
    """Confirm the device runs bootloader rev 2 before any destructive command.

    READ (0x84) exists only in rev 2: a rev-2 device answers with a 72-byte
    data frame, rev 1 answers with an error frame or stays silent — and on
    rev 1 the identical ERASE/END frames damage WL_FLASH settings. Returns
    (data, None) on success, (None, error_message) otherwise.
    """
    ser.reset_input_buffer()
    ser.write(make_packet(CMD_IAP_READ, addr=FLASH_BASE))
    ser.flush()
    return wait_read_response(ser, timeout=timeout)


def _encode_swio_write(addr: int, data: int) -> bytes:
    """Encode one 41-bit WCH SWIO write as UART bytes at 8 Mbaud.

    At 8 Mbaud one 8N1 character holds the line low for 250 ns (one)
    or 875 ns (zero). Frame fields are sent most-significant bit
    first: start, 7-bit address, write flag, then 32-bit data.
    """
    if not 0 <= addr <= 0x7F:
        raise ValueError("SWIO address must fit in 7 bits")
    if not 0 <= data <= 0xFFFFFFFF:
        raise ValueError("SWIO data must fit in 32 bits")

    bits = [1]
    bits.extend((addr >> shift) & 1 for shift in range(6, -1, -1))
    bits.append(1)
    bits.extend((data >> shift) & 1 for shift in range(31, -1, -1))
    return bytes(SWIO_BIT_ONE if bit else SWIO_BIT_ZERO for bit in bits)


def swio_hardware_reset(ser, app_baud: int) -> bool:
    """Reset the CH32V003 through SWIO, restoring the UART application rate."""
    try:
        ser.baudrate = SWIO_BAUD
    except (serial.SerialException, ValueError, OSError):
        return False

    try:
        try:
            for addr, data in (
                (0x7E, 0x5AA50400),  # SHDWCFGR
                (0x7D, 0x5AA50400),  # CFGR
                (0x10, 0x00000001),  # DMACTIVE = 1
            ):
                ser.write(_encode_swio_write(addr, data))
                ser.flush()
            time.sleep(0.002)

            ser.write(_encode_swio_write(0x10, 0x00000003))  # NDMRESET = 1
            ser.flush()
            time.sleep(0.005)

            ser.write(_encode_swio_write(0x10, 0x00000001))  # NDMRESET = 0
            ser.flush()
        finally:
            ser.baudrate = app_baud
    except (serial.SerialException, ValueError, OSError):
        return False

    time.sleep(0.015)  # allow reset and USART1_CFG() to finish
    try:
        ser.reset_input_buffer()
    except (serial.SerialException, ValueError, OSError):
        return False
    return True


def connect_bootloader_v2(ser, app_baud: int = 460800, timeout: float = TIMEOUT_CMD):
    """Probe IAP, request BOOT with BREAK, then fall back to SWIO."""
    data, err = probe_protocol_v2(ser, timeout=IAP_PROBE_SECONDS)
    if data is not None:
        return data, None

    try:
        ser.send_break(IAP_BREAK_SECONDS)
    except (serial.SerialException, ValueError, OSError):
        pass
    else:
        data, err = probe_protocol_v2(ser, timeout=IAP_PROBE_SECONDS)
        if data is not None:
            return data, None

    if not swio_hardware_reset(ser, app_baud):
        return None, "не удалось выполнить SWIO-сброс на 8 Мбод"
    return probe_protocol_v2(ser, timeout=timeout)


def open_port(port, baudrate):
    return serial.Serial(
        port=port,
        baudrate=baudrate,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=2,
    )

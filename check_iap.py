"""Check automatic IAP entry using the selected UART signal and READ only."""

import argparse
import sys
import time

from proteus32_protocol import IAP_BREAK_SECONDS, open_port, probe_protocol_v2, serial


UART_BAUD = 460800
PULSE_BAUD = 1200


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="Serial port, e.g. COM5")
    parser.add_argument("method", choices=("break", "slow-zero"))
    args = parser.parse_args()

    try:
        with open_port(args.port, UART_BAUD) as port:
            data, _ = probe_protocol_v2(port, timeout=0.1)
            if data is not None:
                print("Already in IAP. Power-cycle without holding PC3 and retry.")
                return 2

            if args.method == "break":
                port.send_break(IAP_BREAK_SECONDS)
            else:
                port.baudrate = PULSE_BAUD
                port.write(b"\x00")
                port.flush()
                port.baudrate = UART_BAUD

            time.sleep(0.01)
            data, error = probe_protocol_v2(port, timeout=0.5)
    except (OSError, ValueError, serial.SerialException) as exc:
        print(f"{args.port} / {args.method}: serial error: {exc}", file=sys.stderr)
        return 2

    if data is None:
        print(f"{args.port} / {args.method}: READ failed: {error}")
        return 1

    print(f"{args.port} / {args.method}: IAP OK, READ returned {len(data)} bytes")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

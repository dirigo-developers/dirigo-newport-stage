"""Print raw SMC100 serial replies without commanding motion or changing settings."""

import argparse
import math

import serial

QUERIES = (
    "TS",   # Controller state and positioner faults. Reading clears the fault buffer.
    "VE",   # Firmware revision.
    "ID?",  # Configured stage identifier.
    "ZX?",  # SmartStage reference.
    "TP",   # Actual position.
    "SU?",  # Encoder increment.
    "SL?",  # Negative software travel limit.
    "SR?",  # Positive software travel limit.
    "VA?",  # Working velocity.
    "AC?",  # Working acceleration.
)


def exchange(port: serial.Serial, address: int, query: str) -> bytes:
    """Send an addressed query and print the bytes returned by the port."""
    request = f"{address}{query}\r\n".encode("ascii")
    print(f"TX {request!r}", flush=True)
    port.write(request)
    reply = port.read_until(b"\r\n", size=256)
    print(f"RX {reply!r}", flush=True)
    if not reply:
        print("   No reply before timeout.", flush=True)
    elif not reply.endswith(b"\r\n"):
        print("   Incomplete reply (missing CRLF).", flush=True)
    return reply


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="Serial port, e.g. COM5")
    parser.add_argument("--address", type=int, default=1, help="Controller address (default 1)")
    parser.add_argument("--timeout", type=float, default=1.0, help="I/O timeout in seconds (default 1)")
    args = parser.parse_args()
    if not 1 <= args.address <= 31:
        parser.error("--address must be between 1 and 31")
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be a finite positive number")

    try:
        with serial.Serial(
            port=args.port,
            baudrate=57600,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            xonxoff=True,
            timeout=args.timeout,
            write_timeout=args.timeout,
        ) as port:
            print(f"{port.port} | SMC100 address {args.address} | 57600 8N1 XON/XOFF")
            for query in QUERIES:
                reply = exchange(port, args.address, query)
                if not reply.endswith(b"\r\n"):
                    print("   Checking the controller's last command error.", flush=True)
                    exchange(port, args.address, "TE")
    except serial.SerialException as exc:
        parser.exit(1, f"Serial error on {args.port}: {exc}\n")


if __name__ == "__main__":
    main()

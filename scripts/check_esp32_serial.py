#!/usr/bin/env python3
"""Read the v8 ESP32 protocol without sending any motion command."""

import argparse
import time

import serial


DEFAULT_DEVICE = (
    "/dev/serial/by-id/"
    "usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default=DEFAULT_DEVICE)
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--seconds", type=float, default=3.0)
    args = parser.parse_args()

    with serial.Serial(
        port=args.device,
        baudrate=args.baud,
        timeout=0.1,
        write_timeout=0.2,
        exclusive=True,
    ) as port:
        time.sleep(0.5)
        for command in ("STOP", "PING", "STATUS"):
            port.write((command + "\n").encode("ascii"))
            port.flush()
            time.sleep(0.25)

        deadline = time.monotonic() + args.seconds
        data = bytearray()
        while time.monotonic() < deadline:
            chunk = port.read(4096)
            if chunk:
                data.extend(chunk)
        text = data.decode("ascii", errors="replace")
        print(text, end="" if text.endswith("\n") else "\n")


if __name__ == "__main__":
    main()

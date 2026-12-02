#!/usr/bin/env python3
"""candump-compatible SocketCAN sniffer/sender for hosts without can-utils.

    can_dump.py vcan0                      # like `candump vcan0`
    can_dump.py vcan0 -l out.log           # also write `candump -L` log lines
    can_dump.py vcan0 -f 200 -n 5          # filter ID 0x200, stop after 5 frames
    can_dump.py vcan0 --send 200#0001FFFF00000000   # like `cansend`

The output and log formats match can-utils, so the log can be replayed with
`canplayer -I out.log` on a machine that has can-utils installed.
"""
import argparse
import socket
import struct
import sys
import time

CAN_FRAME = struct.Struct("=IB3x8s")
CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000


def open_socket(iface):
    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.bind((iface,))
    return sock


def format_id(can_id):
    if can_id & CAN_EFF_FLAG:
        return "%08X" % (can_id & 0x1FFFFFFF)
    return "%03X" % (can_id & 0x7FF)


def parse_send(spec):
    ident, _, data = spec.partition("#")
    payload = bytes.fromhex(data)
    can_id = int(ident, 16)
    if len(ident) > 3:
        can_id |= CAN_EFF_FLAG
    return CAN_FRAME.pack(can_id, len(payload), payload.ljust(8, b"\0"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("iface")
    ap.add_argument("-l", "--log", help="write candump -L format to this file")
    ap.add_argument("-f", "--filter", action="append", default=[], help="hex CAN ID to keep (repeatable)")
    ap.add_argument("-n", "--count", type=int, default=0, help="exit after N frames")
    ap.add_argument("-t", "--duration", type=float, default=0.0, help="exit after N seconds")
    ap.add_argument("-q", "--quiet", action="store_true", help="do not print frames")
    ap.add_argument("--send", help="send one frame (cansend syntax) and exit")
    args = ap.parse_args()

    sock = open_socket(args.iface)
    if args.send:
        sock.send(parse_send(args.send))
        return 0

    keep = {int(x, 16) for x in args.filter}
    log = open(args.log, "w") if args.log else None
    deadline = time.monotonic() + args.duration if args.duration > 0 else None
    sock.settimeout(0.2)
    seen = 0
    try:
        while True:
            if deadline and time.monotonic() >= deadline:
                break
            try:
                raw = sock.recv(CAN_FRAME.size)
            except socket.timeout:
                continue
            stamp = time.time()
            can_id, dlc, data = CAN_FRAME.unpack(raw)
            if keep and (can_id & 0x1FFFFFFF) not in keep:
                continue
            ident = format_id(can_id)
            payload = data[:dlc]
            if not args.quiet:
                sys.stdout.write("  %s  %s  [%d]  %s\n" % (
                    args.iface, ident, dlc, " ".join("%02X" % b for b in payload)))
                sys.stdout.flush()
            if log:
                suffix = "R" if can_id & CAN_RTR_FLAG else payload.hex().upper()
                log.write("(%.6f) %s %s#%s\n" % (stamp, args.iface, ident, suffix))
            seen += 1
            if args.count and seen >= args.count:
                break
    except KeyboardInterrupt:
        pass
    finally:
        if log:
            log.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())

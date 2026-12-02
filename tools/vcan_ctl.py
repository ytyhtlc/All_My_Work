#!/usr/bin/env python3
"""Minimal rtnetlink client for virtual CAN interfaces (no iproute2 needed).

Usage (needs CAP_NET_ADMIN in the host network namespace):
    vcan_ctl.py add  vcan0      # create (if missing) and bring up
    vcan_ctl.py up   vcan0
    vcan_ctl.py down vcan0
    vcan_ctl.py del  vcan0
    vcan_ctl.py show vcan0      # prints present/up state, no privilege needed
"""
import os
import socket
import struct
import sys

NETLINK_ROUTE = 0
RTM_NEWLINK = 16
RTM_DELLINK = 17
NLMSG_ERROR = 2
NLM_F_REQUEST = 0x1
NLM_F_ACK = 0x4
NLM_F_EXCL = 0x200
NLM_F_CREATE = 0x400
IFLA_IFNAME = 3
IFLA_LINKINFO = 18
IFLA_INFO_KIND = 1
IFF_UP = 0x1


def _attr(kind, payload):
    length = 4 + len(payload)
    pad = (4 - length % 4) % 4
    return struct.pack("=HH", length, kind) + payload + b"\0" * pad


def _request(msg_type, flags, index=0, ifi_flags=0, ifi_change=0, attrs=b""):
    ifinfo = struct.pack("=BxHiII", socket.AF_UNSPEC, 0, index, ifi_flags, ifi_change)
    body = ifinfo + attrs
    header = struct.pack("=IHHII", 16 + len(body), msg_type, flags | NLM_F_REQUEST | NLM_F_ACK, 1, 0)
    with socket.socket(socket.AF_NETLINK, socket.SOCK_RAW, NETLINK_ROUTE) as sock:
        sock.bind((0, 0))
        sock.send(header + body)
        reply = sock.recv(65536)
    _, rtype, _, _, _ = struct.unpack("=IHHII", reply[:16])
    if rtype == NLMSG_ERROR:
        (err,) = struct.unpack("=i", reply[16:20])
        if err != 0:
            raise OSError(-err, os.strerror(-err))


def _index(name):
    try:
        return socket.if_nametoindex(name)
    except OSError:
        return 0


def _is_up(name):
    try:
        with open("/sys/class/net/%s/flags" % name) as f:
            return bool(int(f.read().strip(), 16) & IFF_UP)
    except OSError:
        return False


def add(name):
    if not _index(name):
        linkinfo = _attr(IFLA_LINKINFO, _attr(IFLA_INFO_KIND, b"vcan"))
        _request(RTM_NEWLINK, NLM_F_CREATE | NLM_F_EXCL,
                 attrs=_attr(IFLA_IFNAME, name.encode() + b"\0") + linkinfo)
    set_up(name, True)


def set_up(name, up):
    index = _index(name)
    if not index:
        raise OSError("interface %s does not exist" % name)
    _request(RTM_NEWLINK, 0, index=index, ifi_flags=IFF_UP if up else 0, ifi_change=IFF_UP)


def delete(name):
    index = _index(name)
    if index:
        _request(RTM_DELLINK, 0, index=index)


def main(argv):
    if len(argv) != 3 or argv[1] not in ("add", "up", "down", "del", "show"):
        sys.stderr.write(__doc__)
        return 2
    action, name = argv[1], argv[2]
    if action == "add":
        add(name)
    elif action == "up":
        set_up(name, True)
    elif action == "down":
        set_up(name, False)
    elif action == "del":
        delete(name)
    present = bool(_index(name))
    print("%s present=%s up=%s" % (name, present, present and _is_up(name)))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))

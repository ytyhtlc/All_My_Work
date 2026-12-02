"""C620 default CAN layout, written independently of the C++ codec on purpose.

If both ends shared one implementation, a symmetric byte-order or sign bug would cancel out
and the bench would still look healthy. Keeping two implementations lets the bus catch it.
"""
import struct

CAN_FRAME = struct.Struct("=IB3x8s")  # struct can_frame from linux/can.h
CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
CAN_SFF_MASK = 0x7FF

COMMAND = struct.Struct(">hhhh")
FEEDBACK = struct.Struct(">HhhBB")
ENCODER_COUNTS = 8192


def pack_can(can_id, data):
    if len(data) > 8:
        raise ValueError("classic CAN payload is at most 8 bytes")
    return CAN_FRAME.pack(can_id & CAN_SFF_MASK, len(data), bytes(data).ljust(8, b"\0"))


def unpack_can(raw):
    """Return (id, dlc, payload, is_plain_standard_data_frame)."""
    can_id, dlc, data = CAN_FRAME.unpack(raw)
    plain = not (can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG))
    return can_id & 0x1FFFFFFF, dlc, data[:dlc], plain


def decode_command(payload):
    if len(payload) != 8:
        return None
    return COMMAND.unpack(payload)


def encode_command(slots):
    return COMMAND.pack(*slots)


def encode_feedback(angle_raw, rotor_rpm, current_raw, temperature):
    return FEEDBACK.pack(int(angle_raw) % ENCODER_COUNTS, clamp_i16(rotor_rpm), clamp_i16(current_raw),
                         max(0, min(255, int(round(temperature)))), 0)


def decode_feedback(payload):
    if len(payload) != 8:
        return None
    angle, rpm, current, temp, _ = FEEDBACK.unpack(payload)
    return angle, rpm, current, temp


def clamp_i16(value):
    return max(-32768, min(32767, int(round(value))))

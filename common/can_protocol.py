"""CAN v1 wire codec. No motor control, no application-level safety decisions.
All payloads are little endian, 8 bytes. Physical units per field name.
"""
import struct
import socket
import math
from collections import namedtuple

VERSION = 1
UNAVAILABLE = -32768
GAIN_SCALE = 100_000_000
# ID: (direction, struct format, field names)
SCHEMA = {
    0x080: ('1>2','HHBBH','session request reason version reserved'),
    0x090: ('2>1','HHHBB','session command_seq faults state mode'),
    0x100: ('1>2','HHHBB','session command_seq target_rpm flags version'),
    0x101: ('1>2','HHBBBB','session request operation mode version reserved'),
    0x110: ('1>2','HHHH','session update kp_scaled ki_scaled'),
    0x180: ('2>1','HHHH','sample_seq speed_rpm target_rpm pwm_centi_percent'),
    0x181: ('2>1','HHhH','sample_seq supply_mv supply_ma acquisition_us'),
    0x182: ('2>1','HhhH','sample_seq motor_mv armature_ma raw_rpm'),
    0x183: ('2>1','HHHH','session update kp_scaled ki_scaled'),
    0x184: ('2>1','HIH','sample_seq timestamp_ms validity'),
    0x185: ('2>1','HHBBBB','session request operation result mode state'),
    0x186: ('2>1','HHHBB','session command_seq faults state mode'),
    0x200: ('2>1','HHhH','cpu_tenths_percent ram_tenths_percent temp_tenths_c health_flags'),
    0x201: ('2>1','II','uptime_s disk_free_mb'),
    0x202: ('2>1','II','rx_errors tx_errors'),
    0x203: ('2>1','BBBBI','protocol_version major minor patch boot_id'),
    0x204: ('2>1','II','rx_dropped tx_dropped'),
    0x205: ('2>1','II','bus_off_count missed_deadlines'),
    0x206: ('2>1','HHHH','can_state restarts_low16 warning_low16 passive_low16'),
}
CODECS = {i: struct.Struct('<'+v[1]) for i,v in SCHEMA.items()}
assert all(c.size == 8 for c in CODECS.values())
FRAME = struct.Struct('=IB3x8s') # Linux Classical CAN ABI: native ID, 16 bytes

def encode(can_id, *values):
    return CODECS[can_id].pack(*values)

def decode(can_id, payload):
    if len(payload) != 8:
        raise ValueError('Expected exactly eight bytes')
    return dict(zip(SCHEMA[can_id][2].split(), CODECS[can_id].unpack(payload)))

def gain_to_wire(gain):
    if not math.isfinite(gain) or not 0 <= gain <= 65535 / GAIN_SCALE:
        raise ValueError('Gain outside wire representation range')
    return round(gain * GAIN_SCALE)

def wire_to_gain(value):
    if not isinstance(value, int) or not 0 <= value <= 65535:
        raise ValueError('Invalid wire gain')
    return value / GAIN_SCALE

def is_newer(seq, previous):
    """16-bit modular sequence comparison; half-range is ambiguous/rejected."""
    if not all(isinstance(x,int) and 0<=x<=65535 for x in (seq,previous)):
        raise ValueError('Invalid sequence')
    return 0 < ((seq-previous)&0xffff) < 0x8000

def pack_frame(can_id, payload):
    if can_id not in SCHEMA or len(payload)!=8:
        raise ValueError('Not a v1 standard eight-byte frame')
    return FRAME.pack(can_id,8,payload)

def unpack_frame(frame):
    can_id, dlc, payload = FRAME.unpack(frame)
    # Reject extended IDs, RTR, error frames, unknown IDs, wrong length.
    if can_id not in SCHEMA or dlc != 8:
        raise ValueError('Not a v1 standard eight-byte frame')
    return can_id, payload

def open_can(interface='can0'):
    sock=socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW)
    try:
        sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,262144)
        sock.bind((interface,))
        sock.setblocking(False)
        return sock
    except BaseException:
        sock.close()
        raise

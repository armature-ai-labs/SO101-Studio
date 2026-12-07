"""
Feetech STS3215 Serial Bus Servo Protocol Implementation.
Standard Baudrate: 1,000,000 baud (1M) or 115,200 baud.
Full EEPROM and RAM register definitions matching ThinkRobotics SO-ARM101 specifications.
"""

import struct
import time

# Instructions
INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_REG_WRITE = 0x04
INST_ACTION = 0x05
INST_SYNC_READ = 0x82
INST_SYNC_WRITE = 0x83

# EEPROM Table Addresses (STS3215)
ADDR_SERVO_ID = 0x05            # 1 byte
ADDR_BAUD_RATE = 0x06           # 1 byte (0: 1M, 1: 500K, 2: 250K, 3: 128K, 4: 115200)
ADDR_MIN_ANGLE = 0x09           # 2 bytes
ADDR_MAX_ANGLE = 0x0B           # 2 bytes
ADDR_MAX_TEMPERATURE = 0x0D     # 1 byte
ADDR_MAX_VOLTAGE = 0x0E         # 1 byte
ADDR_MIN_VOLTAGE = 0x0F         # 1 byte
ADDR_TORQUE_LIMIT = 0x10        # 2 bytes (0..1000)
ADDR_UNLOAD_CONDITION = 0x13    # 1 byte
ADDR_LED_ALARM = 0x14           # 1 byte
ADDR_PID_P = 0x15               # 1 byte (Proportional Gain)
ADDR_PID_D = 0x16               # 1 byte (Derivative Gain)
ADDR_PID_I = 0x17               # 1 byte (Integral Gain)
ADDR_PID_MIN_F = 0x18           # 2 bytes (Minimum Starting Force)
ADDR_OFFSET = 0x1F              # 2 bytes (Zero-point calibration offset)
ADDR_MODE = 0x21                # 1 byte (0: Position, 1: Speed/Continuous, 2: PWM)
ADDR_PROTECT_TRIGGER_TIME = 0x22# 1 byte (10ms units)

# RAM Table Addresses (STS3215)
ADDR_TORQUE_ENABLE = 0x28       # 1 byte (0: Free, 1: Lock)
ADDR_ACCELERATION = 0x29        # 1 byte
ADDR_GOAL_POSITION = 0x2A       # 2 bytes (0..4095)
ADDR_GOAL_TIME = 0x2C           # 2 bytes
ADDR_GOAL_SPEED = 0x2E          # 2 bytes
ADDR_LOCK_EEPROM = 0x37         # 1 byte
ADDR_PRESENT_POSITION = 0x38    # 2 bytes (0..4095)
ADDR_PRESENT_SPEED = 0x3A       # 2 bytes
ADDR_PRESENT_LOAD = 0x3C        # 2 bytes
ADDR_PRESENT_VOLTAGE = 0x3E     # 1 byte
ADDR_PRESENT_TEMPERATURE = 0x3F # 1 byte
ADDR_PRESENT_CURRENT = 0x45     # 2 bytes (6.5 mA units)

def calc_checksum(byte_list):
    return (~sum(byte_list)) & 0xFF

def build_packet(servo_id, instruction, params):
    length = len(params) + 2
    body = [servo_id, length, instruction] + list(params)
    checksum = calc_checksum(body)
    packet = bytes([0xFF, 0xFF] + body + [checksum])
    return packet

def parse_response(raw_bytes):
    """
    Parses a response packet from STS3215.
    Returns: (servo_id, err_code, data_bytes) or None if invalid.
    """
    if len(raw_bytes) < 6:
        return None
    idx = raw_bytes.find(b'\xFF\xFF')
    if idx == -1 or len(raw_bytes) < idx + 6:
        return None
    
    pkt = raw_bytes[idx:]
    servo_id = pkt[2]
    length = pkt[3]
    if len(pkt) < 4 + length:
        return None
    
    err_code = pkt[4]
    data = pkt[5: 3 + length]
    checksum = pkt[3 + length]

    calc = calc_checksum(list(pkt[2: 3 + length]))
    if calc != checksum:
        return None
    return servo_id, err_code, data

def packet_read(servo_id, addr, length):
    return build_packet(servo_id, INST_READ, [addr, length])

def packet_read_position(servo_id):
    return packet_read(servo_id, ADDR_PRESENT_POSITION, 2)

def packet_write_position(servo_id, position_ticks, speed=0, acc=0):
    pos_low = position_ticks & 0xFF
    pos_high = (position_ticks >> 8) & 0xFF
    speed_low = speed & 0xFF
    speed_high = (speed >> 8) & 0xFF
    return build_packet(servo_id, INST_WRITE, [ADDR_GOAL_POSITION, pos_low, pos_high, 0, 0, speed_low, speed_high])

def packet_set_torque(servo_id, enable: bool):
    return build_packet(servo_id, INST_WRITE, [ADDR_TORQUE_ENABLE, 1 if enable else 0])

def packet_sync_write_positions(id_pos_dict, speed=0, acc=0):
    addr = ADDR_GOAL_POSITION
    data_len = 6
    params = [addr, data_len]
    speed_low = speed & 0xFF
    speed_high = (speed >> 8) & 0xFF

    for sid, pos in id_pos_dict.items():
        pos_low = pos & 0xFF
        pos_high = (pos >> 8) & 0xFF
        params.extend([sid, pos_low, pos_high, 0, 0, speed_low, speed_high])
        
    return build_packet(0xFE, INST_SYNC_WRITE, params)

# EEPROM Register Tuning Packets
def packet_write_pid(servo_id, p: int, i: int, d: int, min_f: int = 0):
    p = max(0, min(254, int(p)))
    d = max(0, min(254, int(d)))
    i = max(0, min(254, int(i)))
    min_f_low = min_f & 0xFF
    min_f_high = (min_f >> 8) & 0xFF
    # Unlock EEPROM write
    unlock = build_packet(servo_id, INST_WRITE, [ADDR_LOCK_EEPROM, 0])
    pid_pkt = build_packet(servo_id, INST_WRITE, [ADDR_PID_P, p, d, i, min_f_low, min_f_high])
    lock = build_packet(servo_id, INST_WRITE, [ADDR_LOCK_EEPROM, 1])
    return [unlock, pid_pkt, lock]

def packet_read_pid(servo_id):
    return build_packet(servo_id, INST_READ, [ADDR_PID_P, 5])

def packet_write_offset(servo_id, offset_ticks: int):
    val = int(offset_ticks)
    if val < 0:
        val = (1 << 16) + val
    low = val & 0xFF
    high = (val >> 8) & 0xFF
    unlock = build_packet(servo_id, INST_WRITE, [ADDR_LOCK_EEPROM, 0])
    offset_pkt = build_packet(servo_id, INST_WRITE, [ADDR_OFFSET, low, high])
    lock = build_packet(servo_id, INST_WRITE, [ADDR_LOCK_EEPROM, 1])
    return [unlock, offset_pkt, lock]

def packet_read_offset(servo_id):
    return build_packet(servo_id, INST_READ, [ADDR_OFFSET, 2])

def packet_write_overload_protection(servo_id, torque_limit: int, trigger_time: int = 20):
    torque_limit = max(0, min(1000, int(torque_limit)))
    t_low = torque_limit & 0xFF
    t_high = (torque_limit >> 8) & 0xFF
    unlock = build_packet(servo_id, INST_WRITE, [ADDR_LOCK_EEPROM, 0])
    t_pkt = build_packet(servo_id, INST_WRITE, [ADDR_TORQUE_LIMIT, t_low, t_high])
    trig_pkt = build_packet(servo_id, INST_WRITE, [ADDR_PROTECT_TRIGGER_TIME, int(trigger_time)])
    lock = build_packet(servo_id, INST_WRITE, [ADDR_LOCK_EEPROM, 1])
    return [unlock, t_pkt, trig_pkt, lock]

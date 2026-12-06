from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntEnum
import struct
from typing import Sequence, Union

ROVER2WD_SOF0 = 0xA5
ROVER2WD_SOF1 = 0x5A
ROVER2WD_PROTO_VERSION = 1
ROVER2WD_ESPNOW_MAGIC = 0xA7

ROVER2WD_UDP_CMD_PORT = 14550
ROVER2WD_UDP_TELEM_PORT = 14551

ROVER2WD_TOF_INVALID_MM = 4000
ROVER2WD_TOF_CELLS_4X4 = 16
ROVER2WD_TOF_CELLS_8X8 = 64


class RoverMode(IntEnum):
    MODE_MANUAL = 0
    MODE_HIGH_SPEED_SCURVE = 1
    MODE_SEMI_AUTO_ASSIST = 2
    MODE_ROS2_NAV = 3
    MODE_BENCH_TEST = 4
    MODE_TABLE = 5
    MODE_AUTO_MAP = 6
    MODE_ANIMAL = 7
    MODE_ESTOP = 255


MODE_MANUAL = int(RoverMode.MODE_MANUAL)
MODE_HIGH_SPEED_SCURVE = int(RoverMode.MODE_HIGH_SPEED_SCURVE)
MODE_SEMI_AUTO_ASSIST = int(RoverMode.MODE_SEMI_AUTO_ASSIST)
MODE_ROS2_NAV = int(RoverMode.MODE_ROS2_NAV)
MODE_BENCH_TEST = int(RoverMode.MODE_BENCH_TEST)
MODE_TABLE = int(RoverMode.MODE_TABLE)
MODE_AUTO_MAP = int(RoverMode.MODE_AUTO_MAP)
MODE_ANIMAL = int(RoverMode.MODE_ANIMAL)
MODE_ESTOP = int(RoverMode.MODE_ESTOP)


class RoverPktType(IntEnum):
    PKT_PC_TO_ROVER_CMD = 0x01
    PKT_PC_TO_ROVER_TUNING = 0x02
    PKT_ROVER_TO_PC_TELEM = 0x10
    PKT_ROVER_TO_PC_AUX = 0x11
    PKT_ESPNOW_S3_CMD = 0xE1
    PKT_ESPNOW_ROVER_TELEM = 0xE2
    PKT_ESPNOW_ROVER_TOF_GRID = 0xE3
    PKT_ESPNOW_ROVER_AUX = 0xE4


PKT_PC_TO_ROVER_CMD = int(RoverPktType.PKT_PC_TO_ROVER_CMD)
PKT_PC_TO_ROVER_TUNING = int(RoverPktType.PKT_PC_TO_ROVER_TUNING)
PKT_ROVER_TO_PC_TELEM = int(RoverPktType.PKT_ROVER_TO_PC_TELEM)
PKT_ROVER_TO_PC_AUX = int(RoverPktType.PKT_ROVER_TO_PC_AUX)
PKT_ESPNOW_S3_CMD = int(RoverPktType.PKT_ESPNOW_S3_CMD)
PKT_ESPNOW_ROVER_TELEM = int(RoverPktType.PKT_ESPNOW_ROVER_TELEM)
PKT_ESPNOW_ROVER_TOF_GRID = int(RoverPktType.PKT_ESPNOW_ROVER_TOF_GRID)
PKT_ESPNOW_ROVER_AUX = int(RoverPktType.PKT_ESPNOW_ROVER_AUX)

AUX_SENS_US_REAR = 1 << 0
AUX_SENS_L0X_REAR = 1 << 1
AUX_SENS_L0X_LEFT = 1 << 2
AUX_SENS_US_FRONT = AUX_SENS_L0X_LEFT
AUX_SENS_L0X_RIGHT = 1 << 3
AUX_SENS_CLIFF_REAR = 1 << 4
AUX_FLAG_REAR_STOP = 1 << 5

S3_RESV_REAR_GUARD_OFF = 1 << 0
S3_RESV_MODE_EXPLICIT = 1 << 1
S3_RESV_PWM_EXPLICIT = 1 << 2

CMD_FLAG_ESTOP = 1 << 0
CMD_FLAG_360_SCAN_SPIN = 1 << 1
CMD_FLAG_ZERO_ODOM = 1 << 2
CMD_FLAG_RECALIB_IMU = 1 << 3
CMD_FLAG_USE_MAG = 1 << 4
CMD_FLAG_I2C_1MHZ = 1 << 5
CMD_FLAG_EXPLICIT_MODE = 1 << 6

TUNE_FLAG_USE_MAG = 1 << 0
TUNE_FLAG_SINGLE_ENC = 1 << 1
TUNE_FLAG_I2C_1MHZ = 1 << 2
TUNE_FLAG_INVERT_LEFT = 1 << 3
TUNE_FLAG_INVERT_RIGHT = 1 << 4

STATUS_TOF_OK = 1 << 0
STATUS_IMU_OK = 1 << 1
STATUS_MAG_OK = 1 << 2
STATUS_USE_MAG = 1 << 3
STATUS_ESPNOW_READY = 1 << 4
STATUS_ENC_DUAL = 1 << 5
STATUS_ESTOP_ACTIVE = 1 << 6
STATUS_360_SPIN_ACTIVE = 1 << 7

S3_FLAG_ESTOP = 1 << 0
S3_FLAG_DEADMAN_HELD = 1 << 1
S3_FLAG_AIR_GESTURE = 1 << 2
S3_FLAG_360_SCAN = 1 << 3
S3_FLAG_RETURN_HOME = 1 << 4
S3_FLAG_USE_MAG = 1 << 5
S3_FLAG_INVERT_LEFT = 1 << 6
S3_FLAG_INVERT_RIGHT = 1 << 7


def _build_crc16_lut() -> tuple[int, ...]:
    lut = []
    for byte_val in range(256):
        crc = byte_val << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
        lut.append(crc)
    return tuple(lut)


_CRC16_LUT = _build_crc16_lut()


def rover2wd_crc16(data: Union[bytes, bytearray, memoryview]) -> int:
    crc = 0xFFFF
    lut = _CRC16_LUT
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ lut[((crc >> 8) ^ b) & 0xFF]
    return crc


FMT_PC_TO_ROVER_CMD = "<BBBBIBBffhhH"
FMT_PC_TO_ROVER_TUNING = "<BBBBBbbBfffHH6sH"
FMT_ROVER_TO_PC_TELEM = "<BBBBIIBBBB5f2i2h10fHBB64HH"
FMT_S3_TO_ROVER_CMD = "<BBHBBhhBBhhHH"
FMT_ROVER_TO_S3_TELEM = "<BBHiihBBBBHhhHHHH"
FMT_ROVER_TO_S3_TOF_GRID = "<BBHBBBBhhhh64BH"
FMT_ROVER_TO_AUX_SENSORS = "<BBHHHHBBHH"

SIZE_PC_TO_ROVER_CMD = struct.calcsize(FMT_PC_TO_ROVER_CMD)
SIZE_PC_TO_ROVER_TUNING = struct.calcsize(FMT_PC_TO_ROVER_TUNING)
SIZE_ROVER_TO_PC_TELEM = struct.calcsize(FMT_ROVER_TO_PC_TELEM)
SIZE_S3_TO_ROVER_CMD = struct.calcsize(FMT_S3_TO_ROVER_CMD)
SIZE_ROVER_TO_S3_TELEM = struct.calcsize(FMT_ROVER_TO_S3_TELEM)
SIZE_ROVER_TO_S3_TOF_GRID = struct.calcsize(FMT_ROVER_TO_S3_TOF_GRID)
SIZE_ROVER_TO_AUX_SENSORS = struct.calcsize(FMT_ROVER_TO_AUX_SENSORS)

assert SIZE_PC_TO_ROVER_CMD == 24, f"PcToRoverCmd size {SIZE_PC_TO_ROVER_CMD} != 24"
assert SIZE_PC_TO_ROVER_TUNING == 32, f"PcToRoverTuning size {SIZE_PC_TO_ROVER_TUNING} != 32"
assert SIZE_ROVER_TO_PC_TELEM == 222, f"RoverToPcTelemetry size {SIZE_ROVER_TO_PC_TELEM} != 222"
assert SIZE_S3_TO_ROVER_CMD == 20, f"S3ToRoverCmd size {SIZE_S3_TO_ROVER_CMD} != 20"
assert SIZE_ROVER_TO_S3_TELEM == 32, f"RoverToS3Telemetry size {SIZE_ROVER_TO_S3_TELEM} != 32"
assert SIZE_ROVER_TO_S3_TOF_GRID == 82, f"RoverToS3TofGrid size {SIZE_ROVER_TO_S3_TOF_GRID} != 82"
assert SIZE_ROVER_TO_AUX_SENSORS == 16, f"RoverToAuxSensors size {SIZE_ROVER_TO_AUX_SENSORS} != 16"

_STRUCT_PC_CMD_BODY = struct.Struct(FMT_PC_TO_ROVER_CMD[:-1])
_STRUCT_PC_CMD_FULL = struct.Struct(FMT_PC_TO_ROVER_CMD)
_STRUCT_PC_TUNING_BODY = struct.Struct(FMT_PC_TO_ROVER_TUNING[:-1])
_STRUCT_PC_TUNING_FULL = struct.Struct(FMT_PC_TO_ROVER_TUNING)
_STRUCT_PC_TELEM_BODY = struct.Struct(FMT_ROVER_TO_PC_TELEM[:-1])
_STRUCT_PC_TELEM_FULL = struct.Struct(FMT_ROVER_TO_PC_TELEM)
_STRUCT_S3_CMD_BODY = struct.Struct(FMT_S3_TO_ROVER_CMD[:-1])
_STRUCT_S3_CMD_FULL = struct.Struct(FMT_S3_TO_ROVER_CMD)
_STRUCT_S3_TELEM_BODY = struct.Struct(FMT_ROVER_TO_S3_TELEM[:-1])
_STRUCT_S3_TELEM_FULL = struct.Struct(FMT_ROVER_TO_S3_TELEM)
_STRUCT_S3_TOF_GRID_BODY = struct.Struct(FMT_ROVER_TO_S3_TOF_GRID[:-1])
_STRUCT_S3_TOF_GRID_FULL = struct.Struct(FMT_ROVER_TO_S3_TOF_GRID)
_STRUCT_AUX_BODY = struct.Struct(FMT_ROVER_TO_AUX_SENSORS[:-1])
_STRUCT_AUX_FULL = struct.Struct(FMT_ROVER_TO_AUX_SENSORS)
_STRUCT_CRC = struct.Struct("<H")


def _clamp_int(val: int, lo: int, hi: int) -> int:
    if val < lo:
        return lo
    if val > hi:
        return hi
    return int(val)


@dataclass
class PcToRoverCmd:
    seq: int = 0
    mode: int = MODE_MANUAL
    cmd_flags: int = 0
    linear_vel_mps: float = 0.0
    angular_vel_radps: float = 0.0
    throttle_permille: int = 0
    steer_permille: int = 0
    sof0: int = ROVER2WD_SOF0
    sof1: int = ROVER2WD_SOF1
    pkt_type: int = PKT_PC_TO_ROVER_CMD
    version: int = ROVER2WD_PROTO_VERSION
    crc16: int = 0

    STRUCT_SIZE = SIZE_PC_TO_ROVER_CMD

    def pack(self) -> bytes:
        body = _STRUCT_PC_CMD_BODY.pack(
            self.sof0 & 0xFF,
            self.sof1 & 0xFF,
            self.pkt_type & 0xFF,
            self.version & 0xFF,
            self.seq & 0xFFFFFFFF,
            self.mode & 0xFF,
            self.cmd_flags & 0xFF,
            float(self.linear_vel_mps),
            float(self.angular_vel_radps),
            _clamp_int(self.throttle_permille, -32768, 32767),
            _clamp_int(self.steer_permille, -32768, 32767),
        )
        self.crc16 = rover2wd_crc16(body)
        return body + _STRUCT_CRC.pack(self.crc16)

    @classmethod
    def unpack(cls, raw: Union[bytes, bytearray, memoryview], verify_crc: bool = True) -> "PcToRoverCmd":
        if len(raw) != SIZE_PC_TO_ROVER_CMD:
            raise ValueError(f"Expected {SIZE_PC_TO_ROVER_CMD} bytes for PcToRoverCmd, got {len(raw)}")
        vals = _STRUCT_PC_CMD_FULL.unpack(raw)
        sof0, sof1, pkt_type, version = vals[0], vals[1], vals[2], vals[3]
        if sof0 != ROVER2WD_SOF0 or sof1 != ROVER2WD_SOF1:
            raise ValueError(f"Invalid SOF bytes: {sof0:#x}, {sof1:#x}")
        if pkt_type != PKT_PC_TO_ROVER_CMD:
            raise ValueError(f"Unexpected pkt_type {pkt_type:#x} for PcToRoverCmd")
        if version != ROVER2WD_PROTO_VERSION:
            raise ValueError(f"Unsupported protocol version {version}")
        rx_crc = vals[-1]
        if verify_crc:
            calc_crc = rover2wd_crc16(memoryview(raw)[:-2])
            if rx_crc != calc_crc:
                raise ValueError(f"CRC16 mismatch: rx={rx_crc:#06x} != calc={calc_crc:#06x}")
        return cls(
            sof0=sof0,
            sof1=sof1,
            pkt_type=pkt_type,
            version=version,
            seq=vals[4],
            mode=vals[5],
            cmd_flags=vals[6],
            linear_vel_mps=vals[7],
            angular_vel_radps=vals[8],
            throttle_permille=vals[9],
            steer_permille=vals[10],
            crc16=rx_crc,
        )


@dataclass
class PcToRoverTuning:
    max_pwm_pct: int = 85
    left_trim_pct: int = 0
    right_trim_pct: int = 0
    flags: int = TUNE_FLAG_INVERT_LEFT
    scurve_kp: float = 0.85
    tof_pitch_deg: float = 0.0
    wheel_separation_m: float = 0.136
    encoder_slots: int = 20
    emergency_stop_mm: int = 250
    s3_peer_mac: bytes = b"\x00\x00\x00\x00\x00\x00"
    sof0: int = ROVER2WD_SOF0
    sof1: int = ROVER2WD_SOF1
    pkt_type: int = PKT_PC_TO_ROVER_TUNING
    version: int = ROVER2WD_PROTO_VERSION
    crc16: int = 0

    STRUCT_SIZE = SIZE_PC_TO_ROVER_TUNING

    def pack(self) -> bytes:
        mac = bytes(self.s3_peer_mac)
        if len(mac) != 6:
            raise ValueError("s3_peer_mac must be exactly 6 bytes")
        body = _STRUCT_PC_TUNING_BODY.pack(
            self.sof0 & 0xFF,
            self.sof1 & 0xFF,
            self.pkt_type & 0xFF,
            self.version & 0xFF,
            _clamp_int(self.max_pwm_pct, 0, 255),
            _clamp_int(self.left_trim_pct, -128, 127),
            _clamp_int(self.right_trim_pct, -128, 127),
            self.flags & 0xFF,
            float(self.scurve_kp),
            float(self.tof_pitch_deg),
            float(self.wheel_separation_m),
            _clamp_int(self.encoder_slots, 0, 65535),
            _clamp_int(self.emergency_stop_mm, 0, 65535),
            mac,
        )
        self.crc16 = rover2wd_crc16(body)
        return body + _STRUCT_CRC.pack(self.crc16)

    @classmethod
    def unpack(cls, raw: Union[bytes, bytearray, memoryview], verify_crc: bool = True) -> "PcToRoverTuning":
        if len(raw) != SIZE_PC_TO_ROVER_TUNING:
            raise ValueError(f"Expected {SIZE_PC_TO_ROVER_TUNING} bytes for PcToRoverTuning, got {len(raw)}")
        vals = _STRUCT_PC_TUNING_FULL.unpack(raw)
        sof0, sof1, pkt_type, version = vals[0], vals[1], vals[2], vals[3]
        if sof0 != ROVER2WD_SOF0 or sof1 != ROVER2WD_SOF1:
            raise ValueError(f"Invalid SOF bytes: {sof0:#x}, {sof1:#x}")
        if pkt_type != PKT_PC_TO_ROVER_TUNING:
            raise ValueError(f"Unexpected pkt_type {pkt_type:#x} for PcToRoverTuning")
        if version != ROVER2WD_PROTO_VERSION:
            raise ValueError(f"Unsupported protocol version {version}")
        rx_crc = vals[-1]
        if verify_crc:
            calc_crc = rover2wd_crc16(memoryview(raw)[:-2])
            if rx_crc != calc_crc:
                raise ValueError(f"CRC16 mismatch: rx={rx_crc:#06x} != calc={calc_crc:#06x}")
        return cls(
            sof0=sof0,
            sof1=sof1,
            pkt_type=pkt_type,
            version=version,
            max_pwm_pct=vals[4],
            left_trim_pct=vals[5],
            right_trim_pct=vals[6],
            flags=vals[7],
            scurve_kp=vals[8],
            tof_pitch_deg=vals[9],
            wheel_separation_m=vals[10],
            encoder_slots=vals[11],
            emergency_stop_mm=vals[12],
            s3_peer_mac=vals[13],
            crc16=rx_crc,
        )


def _default_tof_mm() -> list[int]:
    return [ROVER2WD_TOF_INVALID_MM] * ROVER2WD_TOF_CELLS_8X8


@dataclass
class RoverToPcTelemetry:
    seq: int = 0
    timestamp_ms: int = 0
    mode: int = MODE_MANUAL
    status_flags: int = 0
    wifi_channel: int = 1
    tof_resolution: int = ROVER2WD_TOF_CELLS_8X8
    odom_x_m: float = 0.0
    odom_y_m: float = 0.0
    odom_yaw_rad: float = 0.0
    linear_vel_mps: float = 0.0
    angular_vel_radps: float = 0.0
    enc_left_ticks: int = 0
    enc_right_ticks: int = 0
    pwm_left_permille: int = 0
    pwm_right_permille: int = 0
    quat_w: float = 1.0
    quat_x: float = 0.0
    quat_y: float = 0.0
    quat_z: float = 0.0
    gyro_x_radps: float = 0.0
    gyro_y_radps: float = 0.0
    gyro_z_radps: float = 0.0
    accel_x_mps2: float = 0.0
    accel_y_mps2: float = 0.0
    accel_z_mps2: float = 9.80665
    battery_mv: int = 7800
    imu_i2c_addr: int = 0x68
    mag_i2c_addr: int = 0x0D
    tof_mm: Sequence[int] = field(default_factory=_default_tof_mm)
    sof0: int = ROVER2WD_SOF0
    sof1: int = ROVER2WD_SOF1
    pkt_type: int = PKT_ROVER_TO_PC_TELEM
    version: int = ROVER2WD_PROTO_VERSION
    crc16: int = 0

    STRUCT_SIZE = SIZE_ROVER_TO_PC_TELEM

    def normalized_tof_64(self) -> list[int]:
        cells = [ _clamp_int(int(v), 0, 65535) for v in self.tof_mm[:ROVER2WD_TOF_CELLS_8X8] ]
        if len(cells) < ROVER2WD_TOF_CELLS_8X8:
            cells.extend([ROVER2WD_TOF_INVALID_MM] * (ROVER2WD_TOF_CELLS_8X8 - len(cells)))
        return cells

    def active_tof_cells(self) -> list[int]:
        count = ROVER2WD_TOF_CELLS_4X4 if self.tof_resolution == ROVER2WD_TOF_CELLS_4X4 else ROVER2WD_TOF_CELLS_8X8
        cells = self.normalized_tof_64()
        return cells[:count]

    def pack(self) -> bytes:
        cells = self.normalized_tof_64()
        body = _STRUCT_PC_TELEM_BODY.pack(
            self.sof0 & 0xFF,
            self.sof1 & 0xFF,
            self.pkt_type & 0xFF,
            self.version & 0xFF,
            self.seq & 0xFFFFFFFF,
            self.timestamp_ms & 0xFFFFFFFF,
            self.mode & 0xFF,
            self.status_flags & 0xFF,
            self.wifi_channel & 0xFF,
            self.tof_resolution & 0xFF,
            float(self.odom_x_m),
            float(self.odom_y_m),
            float(self.odom_yaw_rad),
            float(self.linear_vel_mps),
            float(self.angular_vel_radps),
            int(self.enc_left_ticks),
            int(self.enc_right_ticks),
            _clamp_int(self.pwm_left_permille, -32768, 32767),
            _clamp_int(self.pwm_right_permille, -32768, 32767),
            float(self.quat_w),
            float(self.quat_x),
            float(self.quat_y),
            float(self.quat_z),
            float(self.gyro_x_radps),
            float(self.gyro_y_radps),
            float(self.gyro_z_radps),
            float(self.accel_x_mps2),
            float(self.accel_y_mps2),
            float(self.accel_z_mps2),
            _clamp_int(self.battery_mv, 0, 65535),
            self.imu_i2c_addr & 0xFF,
            self.mag_i2c_addr & 0xFF,
            *cells,
        )
        self.crc16 = rover2wd_crc16(body)
        return body + _STRUCT_CRC.pack(self.crc16)

    @classmethod
    def unpack(cls, raw: Union[bytes, bytearray, memoryview], verify_crc: bool = True) -> "RoverToPcTelemetry":
        if len(raw) != SIZE_ROVER_TO_PC_TELEM:
            raise ValueError(f"Expected {SIZE_ROVER_TO_PC_TELEM} bytes for RoverToPcTelemetry, got {len(raw)}")
        vals = _STRUCT_PC_TELEM_FULL.unpack(raw)
        sof0, sof1, pkt_type, version = vals[0], vals[1], vals[2], vals[3]
        if sof0 != ROVER2WD_SOF0 or sof1 != ROVER2WD_SOF1:
            raise ValueError(f"Invalid SOF bytes: {sof0:#x}, {sof1:#x}")
        if pkt_type != PKT_ROVER_TO_PC_TELEM:
            raise ValueError(f"Unexpected pkt_type {pkt_type:#x} for RoverToPcTelemetry")
        if version != ROVER2WD_PROTO_VERSION:
            raise ValueError(f"Unsupported protocol version {version}")
        rx_crc = vals[-1]
        if verify_crc:
            calc_crc = rover2wd_crc16(memoryview(raw)[:-2])
            if rx_crc != calc_crc:
                raise ValueError(f"CRC16 mismatch: rx={rx_crc:#06x} != calc={calc_crc:#06x}")
        return cls(
            sof0=sof0,
            sof1=sof1,
            pkt_type=pkt_type,
            version=version,
            seq=vals[4],
            timestamp_ms=vals[5],
            mode=vals[6],
            status_flags=vals[7],
            wifi_channel=vals[8],
            tof_resolution=vals[9],
            odom_x_m=vals[10],
            odom_y_m=vals[11],
            odom_yaw_rad=vals[12],
            linear_vel_mps=vals[13],
            angular_vel_radps=vals[14],
            enc_left_ticks=vals[15],
            enc_right_ticks=vals[16],
            pwm_left_permille=vals[17],
            pwm_right_permille=vals[18],
            quat_w=vals[19],
            quat_x=vals[20],
            quat_y=vals[21],
            quat_z=vals[22],
            gyro_x_radps=vals[23],
            gyro_y_radps=vals[24],
            gyro_z_radps=vals[25],
            accel_x_mps2=vals[26],
            accel_y_mps2=vals[27],
            accel_z_mps2=vals[28],
            battery_mv=vals[29],
            imu_i2c_addr=vals[30],
            mag_i2c_addr=vals[31],
            tof_mm=list(vals[32:96]),
            crc16=rx_crc,
        )


@dataclass
class S3ToRoverCmd:
    seq: int = 0
    mode: int = MODE_MANUAL
    flags: int = 0
    throttle_permille: int = 0
    steer_permille: int = 0
    max_pwm_pct: int = 0
    wifi_channel_hint: int = 0
    air_pitch_cdeg: int = 0
    air_roll_cdeg: int = 0
    reserved: int = 0
    magic: int = ROVER2WD_ESPNOW_MAGIC
    pkt_type: int = PKT_ESPNOW_S3_CMD
    crc16: int = 0

    STRUCT_SIZE = SIZE_S3_TO_ROVER_CMD

    def pack(self) -> bytes:
        body = _STRUCT_S3_CMD_BODY.pack(
            self.magic & 0xFF,
            self.pkt_type & 0xFF,
            self.seq & 0xFFFF,
            self.mode & 0xFF,
            self.flags & 0xFF,
            _clamp_int(self.throttle_permille, -32768, 32767),
            _clamp_int(self.steer_permille, -32768, 32767),
            _clamp_int(self.max_pwm_pct, 0, 255),
            _clamp_int(self.wifi_channel_hint, 0, 255),
            _clamp_int(self.air_pitch_cdeg, -32768, 32767),
            _clamp_int(self.air_roll_cdeg, -32768, 32767),
            self.reserved & 0xFFFF,
        )
        self.crc16 = rover2wd_crc16(body)
        return body + _STRUCT_CRC.pack(self.crc16)

    @classmethod
    def unpack(cls, raw: Union[bytes, bytearray, memoryview], verify_crc: bool = True) -> "S3ToRoverCmd":
        if len(raw) != SIZE_S3_TO_ROVER_CMD:
            raise ValueError(f"Expected {SIZE_S3_TO_ROVER_CMD} bytes for S3ToRoverCmd, got {len(raw)}")
        vals = _STRUCT_S3_CMD_FULL.unpack(raw)
        magic, pkt_type = vals[0], vals[1]
        if magic != ROVER2WD_ESPNOW_MAGIC:
            raise ValueError(f"Invalid ESP-NOW magic: {magic:#x}")
        if pkt_type != PKT_ESPNOW_S3_CMD:
            raise ValueError(f"Unexpected pkt_type {pkt_type:#x} for S3ToRoverCmd")
        rx_crc = vals[-1]
        if verify_crc:
            calc_crc = rover2wd_crc16(memoryview(raw)[:-2])
            if rx_crc != calc_crc:
                raise ValueError(f"CRC16 mismatch: rx={rx_crc:#06x} != calc={calc_crc:#06x}")
        return cls(
            magic=magic,
            pkt_type=pkt_type,
            seq=vals[2],
            mode=vals[3],
            flags=vals[4],
            throttle_permille=vals[5],
            steer_permille=vals[6],
            max_pwm_pct=vals[7],
            wifi_channel_hint=vals[8],
            air_pitch_cdeg=vals[9],
            air_roll_cdeg=vals[10],
            reserved=vals[11],
            crc16=rx_crc,
        )


@dataclass
class RoverToS3Telemetry:
    seq: int = 0
    x_mm: int = 0
    y_mm: int = 0
    yaw_cdeg: int = 0
    mode: int = MODE_MANUAL
    wifi_channel: int = 1
    status_flags: int = 0
    battery_pct: int = 85
    battery_mv: int = 7800
    linear_vel_mms: int = 0
    angular_vel_dps10: int = 0
    min_front_mm: int = ROVER2WD_TOF_INVALID_MM
    left_clear_mm: int = ROVER2WD_TOF_INVALID_MM
    right_clear_mm: int = ROVER2WD_TOF_INVALID_MM
    magic: int = ROVER2WD_ESPNOW_MAGIC
    pkt_type: int = PKT_ESPNOW_ROVER_TELEM
    crc16: int = 0

    STRUCT_SIZE = SIZE_ROVER_TO_S3_TELEM

    def pack(self) -> bytes:
        body = _STRUCT_S3_TELEM_BODY.pack(
            self.magic & 0xFF,
            self.pkt_type & 0xFF,
            self.seq & 0xFFFF,
            int(self.x_mm),
            int(self.y_mm),
            _clamp_int(self.yaw_cdeg, -32768, 32767),
            self.mode & 0xFF,
            self.wifi_channel & 0xFF,
            self.status_flags & 0xFF,
            _clamp_int(self.battery_pct, 0, 255),
            _clamp_int(self.battery_mv, 0, 65535),
            _clamp_int(self.linear_vel_mms, -32768, 32767),
            _clamp_int(self.angular_vel_dps10, -32768, 32767),
            _clamp_int(self.min_front_mm, 0, 65535),
            _clamp_int(self.left_clear_mm, 0, 65535),
            _clamp_int(self.right_clear_mm, 0, 65535),
        )
        self.crc16 = rover2wd_crc16(body)
        return body + _STRUCT_CRC.pack(self.crc16)

    @classmethod
    def unpack(cls, raw: Union[bytes, bytearray, memoryview], verify_crc: bool = True) -> "RoverToS3Telemetry":
        if len(raw) != SIZE_ROVER_TO_S3_TELEM:
            raise ValueError(f"Expected {SIZE_ROVER_TO_S3_TELEM} bytes for RoverToS3Telemetry, got {len(raw)}")
        vals = _STRUCT_S3_TELEM_FULL.unpack(raw)
        magic, pkt_type = vals[0], vals[1]
        if magic != ROVER2WD_ESPNOW_MAGIC:
            raise ValueError(f"Invalid ESP-NOW magic: {magic:#x}")
        if pkt_type != PKT_ESPNOW_ROVER_TELEM:
            raise ValueError(f"Unexpected pkt_type {pkt_type:#x} for RoverToS3Telemetry")
        rx_crc = vals[-1]
        if verify_crc:
            calc_crc = rover2wd_crc16(memoryview(raw)[:-2])
            if rx_crc != calc_crc:
                raise ValueError(f"CRC16 mismatch: rx={rx_crc:#06x} != calc={calc_crc:#06x}")
        return cls(
            magic=magic,
            pkt_type=pkt_type,
            seq=vals[2],
            x_mm=vals[3],
            y_mm=vals[4],
            yaw_cdeg=vals[5],
            mode=vals[6],
            wifi_channel=vals[7],
            status_flags=vals[8],
            battery_pct=vals[9],
            battery_mv=vals[10],
            linear_vel_mms=vals[11],
            angular_vel_dps10=vals[12],
            min_front_mm=vals[13],
            left_clear_mm=vals[14],
            right_clear_mm=vals[15],
            crc16=rx_crc,
        )


@dataclass
class RoverToS3TofGrid:
    seq: int = 0
    resolution: int = ROVER2WD_TOF_CELLS_8X8
    imu_i2c_addr: int = 0
    mag_i2c_addr: int = 0
    i2c_dev_count: int = 0
    enc_left_ticks_lo: int = 0
    enc_right_ticks_lo: int = 0
    pitch_cdeg: int = 0
    roll_cdeg: int = 0
    cells_2cm: list[int] = field(default_factory=lambda: [255] * 64)
    magic: int = ROVER2WD_ESPNOW_MAGIC
    pkt_type: int = PKT_ESPNOW_ROVER_TOF_GRID
    crc16: int = 0

    def tof_mm(self) -> list[int]:
        return [
            ROVER2WD_TOF_INVALID_MM if c >= 255 else min(ROVER2WD_TOF_INVALID_MM, int(c) * 20)
            for c in self.cells_2cm[:64]
        ]

    def pack(self) -> bytes:
        cells = list(self.cells_2cm[:64]) + [255] * max(0, 64 - len(self.cells_2cm))
        body = _STRUCT_S3_TOF_GRID_BODY.pack(
            self.magic & 0xFF,
            self.pkt_type & 0xFF,
            self.seq & 0xFFFF,
            self.resolution & 0xFF,
            self.imu_i2c_addr & 0xFF,
            self.mag_i2c_addr & 0xFF,
            self.i2c_dev_count & 0xFF,
            _clamp_int(self.enc_left_ticks_lo, -32768, 32767),
            _clamp_int(self.enc_right_ticks_lo, -32768, 32767),
            _clamp_int(self.pitch_cdeg, -32768, 32767),
            _clamp_int(self.roll_cdeg, -32768, 32767),
            *(_clamp_int(c, 0, 255) for c in cells),
        )
        self.crc16 = rover2wd_crc16(body)
        return body + _STRUCT_CRC.pack(self.crc16)

    @classmethod
    def unpack(cls, raw: Union[bytes, bytearray, memoryview], verify_crc: bool = True) -> "RoverToS3TofGrid":
        if len(raw) != SIZE_ROVER_TO_S3_TOF_GRID:
            raise ValueError(f"Expected {SIZE_ROVER_TO_S3_TOF_GRID} bytes for RoverToS3TofGrid, got {len(raw)}")
        vals = _STRUCT_S3_TOF_GRID_FULL.unpack(raw)
        magic, pkt_type = vals[0], vals[1]
        if magic != ROVER2WD_ESPNOW_MAGIC:
            raise ValueError(f"Invalid ESP-NOW magic: {magic:#x}")
        if pkt_type != PKT_ESPNOW_ROVER_TOF_GRID:
            raise ValueError(f"Unexpected pkt_type {pkt_type:#x} for RoverToS3TofGrid")
        rx_crc = vals[-1]
        if verify_crc:
            calc_crc = rover2wd_crc16(memoryview(raw)[:-2])
            if rx_crc != calc_crc:
                raise ValueError(f"CRC16 mismatch: rx={rx_crc:#06x} != calc={calc_crc:#06x}")
        return cls(
            magic=magic,
            pkt_type=pkt_type,
            seq=vals[2],
            resolution=vals[3],
            imu_i2c_addr=vals[4],
            mag_i2c_addr=vals[5],
            i2c_dev_count=vals[6],
            enc_left_ticks_lo=vals[7],
            enc_right_ticks_lo=vals[8],
            pitch_cdeg=vals[9],
            roll_cdeg=vals[10],
            cells_2cm=list(vals[11:75]),
            crc16=rx_crc,
        )


@dataclass
class RoverToAuxSensors:
    seq: int = 0
    rear_mm: int = ROVER2WD_TOF_INVALID_MM
    side_left_mm: int = ROVER2WD_TOF_INVALID_MM
    side_right_mm: int = ROVER2WD_TOF_INVALID_MM
    sensor_mask: int = 0
    cliff_mask: int = 0
    reserved: int = 0
    magic: int = ROVER2WD_SOF0
    pkt_type: int = PKT_ROVER_TO_PC_AUX
    crc16: int = 0

    STRUCT_SIZE = SIZE_ROVER_TO_AUX_SENSORS

    def pack(self) -> bytes:
        body = _STRUCT_AUX_BODY.pack(
            self.magic & 0xFF,
            self.pkt_type & 0xFF,
            self.seq & 0xFFFF,
            _clamp_int(self.rear_mm, 0, 65535),
            _clamp_int(self.side_left_mm, 0, 65535),
            _clamp_int(self.side_right_mm, 0, 65535),
            self.sensor_mask & 0xFF,
            self.cliff_mask & 0xFF,
            self.reserved & 0xFFFF,
        )
        self.crc16 = rover2wd_crc16(body)
        return body + _STRUCT_CRC.pack(self.crc16)

    @classmethod
    def unpack(cls, raw: Union[bytes, bytearray, memoryview], verify_crc: bool = True) -> "RoverToAuxSensors":
        if len(raw) != SIZE_ROVER_TO_AUX_SENSORS:
            raise ValueError(f"Expected {SIZE_ROVER_TO_AUX_SENSORS} bytes for RoverToAuxSensors, got {len(raw)}")
        vals = _STRUCT_AUX_FULL.unpack(raw)
        magic, pkt_type = vals[0], vals[1]
        if not (
            (magic == ROVER2WD_SOF0 and pkt_type == PKT_ROVER_TO_PC_AUX)
            or (magic == ROVER2WD_ESPNOW_MAGIC and pkt_type == PKT_ESPNOW_ROVER_AUX)
        ):
            raise ValueError(f"Unexpected aux header: {magic:#x}, {pkt_type:#x}")
        rx_crc = vals[-1]
        if verify_crc:
            calc_crc = rover2wd_crc16(memoryview(raw)[:-2])
            if rx_crc != calc_crc:
                raise ValueError(f"CRC16 mismatch: rx={rx_crc:#06x} != calc={calc_crc:#06x}")
        return cls(
            magic=magic,
            pkt_type=pkt_type,
            seq=vals[2],
            rear_mm=vals[3],
            side_left_mm=vals[4],
            side_right_mm=vals[5],
            sensor_mask=vals[6],
            cliff_mask=vals[7],
            reserved=vals[8],
            crc16=rx_crc,
        )


PacketType = Union[
    PcToRoverCmd,
    PcToRoverTuning,
    RoverToPcTelemetry,
    S3ToRoverCmd,
    RoverToS3Telemetry,
    RoverToS3TofGrid,
    RoverToAuxSensors,
]


def decode_packet(raw: Union[bytes, bytearray, memoryview], verify_crc: bool = True) -> PacketType:
    if len(raw) < 4:
        raise ValueError("Packet too short")
    b0, b1, b2 = raw[0], raw[1], raw[2]
    if b0 == ROVER2WD_SOF0 and b1 == PKT_ROVER_TO_PC_AUX:
        return RoverToAuxSensors.unpack(raw, verify_crc=verify_crc)
    if b0 == ROVER2WD_SOF0 and b1 == ROVER2WD_SOF1:
        if b2 == PKT_PC_TO_ROVER_CMD:
            return PcToRoverCmd.unpack(raw, verify_crc=verify_crc)
        if b2 == PKT_PC_TO_ROVER_TUNING:
            return PcToRoverTuning.unpack(raw, verify_crc=verify_crc)
        if b2 == PKT_ROVER_TO_PC_TELEM:
            return RoverToPcTelemetry.unpack(raw, verify_crc=verify_crc)
    if b0 == ROVER2WD_ESPNOW_MAGIC:
        if b1 == PKT_ESPNOW_S3_CMD:
            return S3ToRoverCmd.unpack(raw, verify_crc=verify_crc)
        if b1 == PKT_ESPNOW_ROVER_TELEM:
            return RoverToS3Telemetry.unpack(raw, verify_crc=verify_crc)
        if b1 == PKT_ESPNOW_ROVER_TOF_GRID:
            return RoverToS3TofGrid.unpack(raw, verify_crc=verify_crc)
        if b1 == PKT_ESPNOW_ROVER_AUX:
            return RoverToAuxSensors.unpack(raw, verify_crc=verify_crc)
    raise ValueError(f"Unrecognized packet header: {bytes(raw[:4]).hex()}")


class SerialPacketFramer:
    """CRC-verified stream resync framer for mixed ASCII logs + raw binary packets."""

    def __init__(self, max_buffer_bytes: int = 4096) -> None:
        self._buf = bytearray()
        self._max_buffer_bytes = max(512, int(max_buffer_bytes))

    def reset(self) -> None:
        self._buf.clear()

    def feed(self, data: Union[bytes, bytearray, memoryview]) -> list[PacketType]:
        if data:
            self._buf.extend(data)
        packets: list[PacketType] = []
        buf = self._buf
        while len(buf) >= 2:
            idx_a5 = buf.find(ROVER2WD_SOF0)
            idx_a7 = buf.find(ROVER2WD_ESPNOW_MAGIC)
            if idx_a5 < 0 and idx_a7 < 0:
                buf.clear()
                break
            sof_idx = idx_a7 if idx_a5 < 0 else (idx_a5 if idx_a7 < 0 else min(idx_a5, idx_a7))
            if sof_idx > 0:
                del buf[:sof_idx]
            if len(buf) < 2:
                break

            b0, b1 = buf[0], buf[1]
            if b0 == ROVER2WD_ESPNOW_MAGIC:
                if b1 == PKT_ESPNOW_ROVER_TELEM:
                    exp_len = SIZE_ROVER_TO_S3_TELEM
                elif b1 == PKT_ESPNOW_ROVER_TOF_GRID:
                    exp_len = SIZE_ROVER_TO_S3_TOF_GRID
                elif b1 == PKT_ESPNOW_ROVER_AUX:
                    exp_len = SIZE_ROVER_TO_AUX_SENSORS
                elif b1 == PKT_ESPNOW_S3_CMD:
                    exp_len = SIZE_S3_TO_ROVER_CMD
                else:
                    del buf[:1]
                    continue
                if len(buf) < exp_len:
                    break
                try:
                    packets.append(decode_packet(memoryview(buf)[:exp_len], verify_crc=True))
                    del buf[:exp_len]
                    continue
                except ValueError:
                    del buf[:1]
                    continue

            if b1 == PKT_ROVER_TO_PC_AUX:
                if len(buf) < SIZE_ROVER_TO_AUX_SENSORS:
                    break
                try:
                    packets.append(RoverToAuxSensors.unpack(memoryview(buf)[:SIZE_ROVER_TO_AUX_SENSORS], verify_crc=True))
                    del buf[:SIZE_ROVER_TO_AUX_SENSORS]
                    continue
                except ValueError:
                    del buf[:1]
                    continue

            if b1 == ROVER2WD_SOF1:
                if len(buf) < 4:
                    break
                pkt_type, ver = buf[2], buf[3]
                if ver != ROVER2WD_PROTO_VERSION:
                    del buf[:1]
                    continue
                if pkt_type == PKT_ROVER_TO_PC_TELEM:
                    exp_len = SIZE_ROVER_TO_PC_TELEM
                elif pkt_type == PKT_PC_TO_ROVER_CMD:
                    exp_len = SIZE_PC_TO_ROVER_CMD
                elif pkt_type == PKT_PC_TO_ROVER_TUNING:
                    exp_len = SIZE_PC_TO_ROVER_TUNING
                else:
                    del buf[:1]
                    continue
                if len(buf) < exp_len:
                    break
                try:
                    packets.append(decode_packet(memoryview(buf)[:exp_len], verify_crc=True))
                    del buf[:exp_len]
                    continue
                except ValueError:
                    del buf[:1]
                    continue

            del buf[:1]

        if len(buf) > self._max_buffer_bytes:
            del buf[:-512]
        return packets

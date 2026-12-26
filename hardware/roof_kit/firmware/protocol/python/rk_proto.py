# SPDX-License-Identifier: Apache-2.0
"""Messages between the module and the boards RK-PWR and RK-NAV. Written by gen_protocol.py from protocol.yaml. Do not edit."""
import enum
import struct
import zlib
from dataclasses import dataclass, field

VERSION = 1
SCHEMA = 0x8015a760
BAUD = 921600
PAYLOAD_MAX = 240
FLAG_TIME_LOCKED = 1
FLAG_TIME_HOLDOVER = 2


class Board(enum.IntEnum):
    """Board number."""
    NAV = 1
    PWR = 2
    CAB = 3


class ResetCause(enum.IntEnum):
    """Why the microcontroller started."""
    UNKNOWN = 0
    POWER = 1
    PIN = 2
    SOFTWARE = 3
    WATCHDOG = 4
    BROWN_OUT = 5
    LOW_POWER = 6
    OPTION_BYTES = 7
    CRASH = 8
    UPDATE = 9


class Slot(enum.IntEnum):
    """Where the running image came from."""
    NO_LOADER = 0
    SLOT_RUN = 1
    SLOT_TRIAL = 2
    SLOT_PREVIOUS = 3


class Result(enum.IntEnum):
    """Answer to a command."""
    OK = 0
    UNKNOWN = 1
    BAD_VALUE = 2
    NOT_NOW = 3
    BUSY = 4
    FAILED = 5
    NOT_ALLOWED = 6


class Level(enum.IntEnum):
    """Severity of log lines and events."""
    DEBUG = 0
    INFO = 1
    WARN = 2
    ERROR = 3
    FATAL = 4


class ValueType(enum.IntEnum):
    """How the 4 value bytes of a parameter are read."""
    U32 = 0
    I32 = 1
    F32 = 2


class FwAction(enum.IntEnum):
    """Action in FW_END."""
    ABORT = 0
    VERIFY_AND_USE = 1


class FwState(enum.IntEnum):
    """State of a firmware update."""
    IDLE = 0
    ERASING = 1
    RECEIVING = 2
    VERIFYING = 3
    READY = 4
    FAILED = 5


class FwError(enum.IntEnum):
    """Why an update failed."""
    NONE = 0
    WRONG_TARGET = 1
    TOO_LARGE = 2
    FLASH = 3
    OFFSET = 4
    HASH = 5
    SIGNATURE = 6
    TIMEOUT = 7
    OLDER = 8


class HoldAction(enum.IntEnum):
    """Action in SERVICE_HOLD."""
    END = 0
    START = 1


class ResetMode(enum.IntEnum):
    """Mode in RESET."""
    NORMAL = 1
    BOOT_LOADER = 2
    FACTORY_PARAMETERS = 3


class LogAction(enum.IntEnum):
    """Action in EVENT_LOG_REQ."""
    READ = 0
    CLEAR = 1


class TimeState(enum.IntEnum):
    """State of the time base of RK-NAV."""
    FREE_RUN = 0
    ACQUIRING = 1
    LOCKED = 2
    HOLDOVER = 3


class Fix(enum.IntEnum):
    """GNSS position type."""
    NO_FIX = 0
    FIX_2D = 1
    SINGLE = 2
    DGNSS = 3
    SBAS = 4
    RTK_FLOAT = 5
    RTK_FIXED = 6


class HeadingMode(enum.IntEnum):
    """Heading solution."""
    NO_HEADING = 0
    FLOAT = 1
    FIXED = 2


class PowerState(enum.IntEnum):
    """State of the power sequence."""
    OFF = 0
    STANDBY = 1
    STARTING = 2
    RUNNING = 3
    STOPPING = 4
    FAULT = 5
    SERVICE_HOLD = 6


class PowerReason(enum.IntEnum):
    """Why the power state changed last."""
    NONE = 0
    BATTERY_CONNECTED = 1
    PWR_EN_HIGH = 2
    IGNITION_ON = 3
    PWR_EN_LOW = 4
    IGNITION_OFF = 5
    BATTERY_LOW = 6
    HOST_REQUEST = 7
    OVER_TEMPERATURE = 8
    FANS_STOPPED = 9
    BUS_FAULT = 10
    OVER_VOLTAGE = 11
    CARRIER_FAULT = 12
    HOST_SILENT = 13
    SEQUENCE_TIMEOUT = 14
    SERVICE_HOLD = 15


class Channel(enum.IntEnum):
    """Switched outputs of RK-PWR."""
    LIDAR_A = 0
    LIDAR_B = 1
    LIDAR_C = 2
    RADAR_0 = 3
    RADAR_1 = 4
    RADAR_2 = 5
    RADAR_3 = 6
    RADAR_4 = 7
    CAMERA_A = 8
    CAMERA_B = 9
    CARRIER = 10
    FAN_0 = 11
    FAN_1 = 12


class ChannelStatus(enum.IntEnum):
    """State of one output."""
    OFF = 0
    ON = 1
    TRIPPED = 2
    RETRY = 3
    LOCKED_OFF = 4
    NOT_FITTED = 5


class ChannelAction(enum.IntEnum):
    """Action in CHANNEL_SET."""
    OFF = 0
    ON = 1
    CLEAR_TRIP = 2


class LimitRequest(enum.IntEnum):
    """What RK-PWR asks of the module."""
    NORMAL = 0
    REDUCE = 1
    SHUT_DOWN = 2


class HostState(enum.IntEnum):
    """State of the software on the module."""
    STARTING = 0
    READY = 1
    RECORDING = 2
    STOPPING = 3


class ModuleType(enum.IntEnum):
    """Fitted module."""
    UNKNOWN = 0
    T4000 = 1
    T5000 = 2


class ShutdownAction(enum.IntEnum):
    """Action in SHUTDOWN."""
    POWER_OFF = 1
    POWER_CYCLE = 2
    CANCEL = 3


class Event(enum.IntEnum):
    """Codes in EVENT. A fault bit n of the board gives 0x0100 + n when it starts and 0x0200 + n when it ends. SERVICE_MODE has the value 1 when it opens and 0 when it closes. SERVICE_HOLD has 1 when it was asked for, 2 when it begins and 0 when it ends."""
    START = 1
    CRASH = 2
    WATCHDOG = 3
    PARAMETER_STORED = 4
    UPDATE = 5
    LOG_CLEARED = 6
    SERVICE_MODE = 7
    CLOCK_FALLBACK = 8
    STATE = 16
    CARRIER_RESTART = 17
    CHANNEL_TRIP = 18
    CHANNEL_SET = 19
    STOP_PRESSED = 20
    STOP_RELEASED = 21
    SHUTDOWN_REQUEST = 22
    SERVICE_HOLD = 23
    TIME_STATE = 32
    PPS_REJECTED = 33
    GNSS_RESET = 34
    TIME_STEP = 35
    FAULT_SET = 256
    FAULT_CLEARED = 512


class PowerInputs(enum.IntFlag):
    """Bits of PWR_STATE.inputs. MOTION_PERMITTED is the contact on J14: it is closed while SUP_OK is high and the stop loop is closed. LOOP_SEEN is 1 when the loop was closed at least once since the battery was connected. LOOP_SEEN 0 can mean that no stop switch is fitted, or that it has been pressed since then. Look at the switch."""
    PWR_EN = 1 << 0
    IGNITION = 1 << 1
    LOOP_CLOSED = 1 << 2
    MOTION_PERMITTED = 1 << 3
    CABIN_UNIT = 1 << 4
    HOST_ALIVE = 1 << 5
    LOOP_SEEN = 1 << 6
    IGNITION_SEEN = 1 << 7
    FE_PG = 1 << 8
    PG_A = 1 << 9
    PG_B = 1 << 10
    PG_12V = 1 << 11
    CAR_PG = 1 << 12
    OVP = 1 << 13
    FRONT_END_FAULT = 1 << 14
    SERVICE_MODE = 1 << 15


class PowerFaults(enum.IntFlag):
    """Fault bits of RK-PWR."""
    BATTERY_LOW = 1 << 0
    BATTERY_HIGH = 1 << 1
    BATTERY_CURRENT = 1 << 2
    FRONT_END = 1 << 3
    BUS_LOW = 1 << 4
    BUS_HIGH = 1 << 5
    PHASE_SHARING = 1 << 6
    PHASE_A = 1 << 7
    PHASE_B = 1 << 8
    CAMERA_BUS = 1 << 9
    CARRIER_CURRENT = 1 << 10
    CARRIER_PG = 1 << 11
    CARRIER_NO_LOAD = 1 << 12
    HOST_SILENT = 1 << 13
    CARRIER_LOCKED = 1 << 14
    CHANNEL_TRIP = 1 << 15
    STANDBY_5V = 1 << 16
    FAN_0 = 1 << 17
    FAN_1 = 1 << 18
    HOT = 1 << 19
    TOO_HOT = 1 << 20
    THERMISTOR = 1 << 21
    EXPANDER = 1 << 22
    ADC = 1 << 23
    CLOCK = 1 << 24
    SETTINGS = 1 << 25
    EVENT_LOG = 1 << 26
    CAN_BUS = 1 << 27
    SEQUENCE = 1 << 28
    LOOP = 1 << 29
    FLASH = 1 << 30
    SELF_TEST = 1 << 31


class NavFaults(enum.IntFlag):
    """Fault bits of RK-NAV. PPS_MISSING also comes when there are pulses but none that can be used. PPS_JITTER also comes when the crystal is more than 50 ppm off. PPS_NOISE comes when so many other edges are on the wire of the pulse that the board has stopped to listen for up to a second. It stays for 10 s."""
    INPUT_VOLTAGE = 1 << 0
    RAIL_3V3A = 1 << 1
    GNSS_SILENT = 1 << 2
    GNSS_CONFIG = 1 << 3
    GNSS_ERROR = 1 << 4
    PPS_MISSING = 1 << 5
    PPS_JITTER = 1 << 6
    HOLDOVER_EXPIRED = 1 << 7
    IMU_SILENT = 1 << 8
    IMU_ID = 1 << 9
    IMU_RANGE = 1 << 10
    HOT = 1 << 11
    TEMP_SENSOR = 1 << 12
    ANTENNA_MAIN = 1 << 13
    ANTENNA_HEADING = 1 << 14
    INTERFERENCE = 1 << 15
    SPOOFING = 1 << 16
    HOST_SILENT = 1 << 17
    TRIGGER_LATE = 1 << 18
    PPS_NOISE = 1 << 19
    CLOCK = 1 << 24
    SETTINGS = 1 << 25
    EVENT_LOG = 1 << 26
    FLASH = 1 << 30
    SELF_TEST = 1 << 31


class ThermalFlags(enum.IntFlag):
    """Bits of PWR_THERMAL.flags."""
    SENSOR_A_BAD = 1 << 0
    SENSOR_B_BAD = 1 << 1
    SENSOR_FE_BAD = 1 << 2
    FAN_0_STOPPED = 1 << 3
    FAN_1_STOPPED = 1 << 4
    FANS_FULL = 1 << 5
    HOST_TEMPERATURE_USED = 1 << 6


class HostFlags(enum.IntFlag):
    """Bits of HOST_STATE.flags."""
    TIME_LOCKED = 1 << 0
    HOST_FAULT = 1 << 1
    PERMIT_MOTION = 1 << 2
    UPDATE_RUNNING = 1 << 3


class EventFlags(enum.IntFlag):
    """Bits of EVENT.flags."""
    REPLAY = 1 << 0
    TIME_IS_TAI = 1 << 1


class PvtFlags(enum.IntFlag):
    """Bits of GNSS_PVT.flags."""
    VELOCITY_VALID = 1 << 0
    COVARIANCE_VALID = 1 << 1
    CORRECTIONS_USED = 1 << 2
    TIME_VALID = 1 << 3
    HEIGHT_VALID = 1 << 4


class TrigFlags(enum.IntFlag):
    """Bits of CAM_TRIG.flags."""
    EVENT_TIME_VALID = 1 << 0
    LATE = 1 << 1
    HOLDOVER = 1 << 2
    EDGE_SKIPPED = 1 << 3


class TimeFlags(enum.IntFlag):
    """Bits of TIME_STATUS.flags."""
    OWN_PPS_ON_CABLE = 1 << 0
    LEAP_KNOWN = 1 << 1
    EVENT_CHECK_VALID = 1 << 2


class NavStatus(enum.IntFlag):
    """Bits of NAV_HEALTH.status."""
    RAIL_3V3A_GOOD = 1 << 0
    GNSS_CONFIGURED = 1 << 1
    IMU_RUNNING = 1 << 2
    TRIGGER_ON = 1 << 3
    CORRECTIONS_FLOWING = 1 << 4
    RAW_ON = 1 << 5
    SERVICE_MODE = 1 << 6


class ImuStatus(enum.IntFlag):
    """Bits of IMU.status."""
    SAMPLE_LOST = 1 << 0
    RANGE_ACCEL = 1 << 1
    RANGE_GYRO = 1 << 2
    BIAS_APPLIED = 1 << 3


class ProtocolError(ValueError):
    """A frame or payload that does not fit the protocol."""


class VersionError(ProtocolError):
    """A good frame of another protocol version."""

    def __init__(self, frame):
        super().__init__(f'protocol version {frame.version}, this side has {VERSION}')
        self.frame = frame


@dataclass
class Info:
    """0x01, up. The first 8 bytes and this message number stay the same in all protocol versions."""
    board: int = 0  # enum board
    hw_rev: int = 0  # board revision as a letter, 65 is A
    reset_cause: int = 0  # enum reset_cause
    slot: int = 0  # enum slot
    fw_major: int = 0
    fw_minor: int = 0
    fw_patch: int = 0
    build_id: int = 0  # first 8 hex digits of the source revision, 0 if unknown
    uid: bytes = bytes(12)  # unique number of the microcontroller
    uptime_s: int = 0  # s
    schema: int = 0  # RKP_SCHEMA of the sender. A different value means another protocol.yaml

    ID = 0x01
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<B', self.board),
            struct.pack('<B', self.hw_rev),
            struct.pack('<B', self.reset_cause),
            struct.pack('<B', self.slot),
            struct.pack('<B', self.fw_major),
            struct.pack('<B', self.fw_minor),
            struct.pack('<H', self.fw_patch),
            struct.pack('<I', self.build_id),
            struct.pack('<12s', bytes(self.uid)),
            struct.pack('<I', self.uptime_s),
            struct.pack('<I', self.schema),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 32:
            raise ProtocolError(f'INFO: {len(data)} bytes')
        return cls(
            board=struct.unpack_from('<B', data, 0)[0],
            hw_rev=struct.unpack_from('<B', data, 1)[0],
            reset_cause=struct.unpack_from('<B', data, 2)[0],
            slot=struct.unpack_from('<B', data, 3)[0],
            fw_major=struct.unpack_from('<B', data, 4)[0],
            fw_minor=struct.unpack_from('<B', data, 5)[0],
            fw_patch=struct.unpack_from('<H', data, 6)[0],
            build_id=struct.unpack_from('<I', data, 8)[0],
            uid=bytes(data[12:24]),
            uptime_s=struct.unpack_from('<I', data, 24)[0],
            schema=struct.unpack_from('<I', data, 28)[0],
        )


@dataclass
class Ack:
    """0x02, both. See PROTOCOL.md."""
    acked_type: int = 0
    result: int = 0  # enum result
    acked_seq: int = 0

    ID = 0x02
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<B', self.acked_type),
            struct.pack('<B', self.result),
            struct.pack('<H', self.acked_seq),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 4:
            raise ProtocolError(f'ACK: {len(data)} bytes')
        return cls(
            acked_type=struct.unpack_from('<B', data, 0)[0],
            result=struct.unpack_from('<B', data, 1)[0],
            acked_seq=struct.unpack_from('<H', data, 2)[0],
        )


@dataclass
class Log:
    """0x03, up. See PROTOCOL.md."""
    level: int = 0  # enum level
    text: bytes = b''  # UTF-8, no closing zero

    ID = 0x03
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<B', self.level),
            _limit(self.text, 239),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 1 or len(data) > 240:
            raise ProtocolError(f'LOG: {len(data)} bytes')
        return cls(
            level=struct.unpack_from('<B', data, 0)[0],
            text=bytes(data[1:]),
        )


@dataclass
class TimeReq:
    """0x04, down. See PROTOCOL.md."""
    t1: int = 0  # ns, host time TAI

    ID = 0x04
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<Q', self.t1),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 8:
            raise ProtocolError(f'TIME_REQ: {len(data)} bytes')
        return cls(
            t1=struct.unpack_from('<Q', data, 0)[0],
        )


@dataclass
class TimeResp:
    """0x05, up. See PROTOCOL.md."""
    t1: int = 0  # ns, copied from TIME_REQ
    t2: int = 0  # ns, board time when the closing zero arrived
    t3: int = 0  # ns, board time when the answer left

    ID = 0x05
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<Q', self.t1),
            struct.pack('<Q', self.t2),
            struct.pack('<Q', self.t3),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 24:
            raise ProtocolError(f'TIME_RESP: {len(data)} bytes')
        return cls(
            t1=struct.unpack_from('<Q', data, 0)[0],
            t2=struct.unpack_from('<Q', data, 8)[0],
            t3=struct.unpack_from('<Q', data, 16)[0],
        )


@dataclass
class Get:
    """0x06, down. The board sends the wanted message once. A message or parameter it does not have gives ACK with UNKNOWN."""
    type: int = 0  # message to send once
    reserved: int = field(default=0, kw_only=True)
    param_id: int = 0  # for PARAM_VALUE, else 0

    ID = 0x06
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<B', self.type),
            struct.pack('<B', self.reserved),
            struct.pack('<H', self.param_id),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 4:
            raise ProtocolError(f'GET: {len(data)} bytes')
        return cls(
            type=struct.unpack_from('<B', data, 0)[0],
            reserved=struct.unpack_from('<B', data, 1)[0],
            param_id=struct.unpack_from('<H', data, 2)[0],
        )


@dataclass
class ParamSet:
    """0x07, down. To save the flash, the board stores 8 times at once and then once per minute. Else it answers BUSY to store 1 and leaves the value as it was. Try again later with a new seq."""
    param_id: int = 0  # table of parameters
    value_type: int = 0  # enum value_type
    store: int = 0  # 1 also writes the flash
    value: int = 0  # the 4 bytes of the value

    ID = 0x07
    ACK = True

    def pack(self):
        return b''.join((
            struct.pack('<H', self.param_id),
            struct.pack('<B', self.value_type),
            struct.pack('<B', self.store),
            struct.pack('<I', self.value),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 8:
            raise ProtocolError(f'PARAM_SET: {len(data)} bytes')
        return cls(
            param_id=struct.unpack_from('<H', data, 0)[0],
            value_type=struct.unpack_from('<B', data, 2)[0],
            store=struct.unpack_from('<B', data, 3)[0],
            value=struct.unpack_from('<I', data, 4)[0],
        )


@dataclass
class ParamValue:
    """0x08, up. See PROTOCOL.md."""
    param_id: int = 0
    value_type: int = 0  # enum value_type
    stored: int = 0  # 1 if the value in flash is the same
    value: int = 0

    ID = 0x08
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<H', self.param_id),
            struct.pack('<B', self.value_type),
            struct.pack('<B', self.stored),
            struct.pack('<I', self.value),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 8:
            raise ProtocolError(f'PARAM_VALUE: {len(data)} bytes')
        return cls(
            param_id=struct.unpack_from('<H', data, 0)[0],
            value_type=struct.unpack_from('<B', data, 2)[0],
            stored=struct.unpack_from('<B', data, 3)[0],
            value=struct.unpack_from('<I', data, 4)[0],
        )


@dataclass
class FwBegin:
    """0x09, down. The board erases the download slot and reports with FW_STATUS. An image with a lower version than the running one ends with the error OLDER, unless service mode is on for the same link when this message comes. An equal version is taken."""
    target: int = 0  # enum board. The board refuses an image for another board
    reserved: bytes = field(default=bytes(3), kw_only=True)
    image_size: int = 0  # byte
    sha256: bytes = bytes(32)  # over the image
    signature: bytes = bytes(64)  # Ed25519 over the image hash. Checked by the boot loader

    ID = 0x09
    ACK = True

    def pack(self):
        return b''.join((
            struct.pack('<B', self.target),
            struct.pack('<3s', bytes(self.reserved)),
            struct.pack('<I', self.image_size),
            struct.pack('<32s', bytes(self.sha256)),
            struct.pack('<64s', bytes(self.signature)),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 104:
            raise ProtocolError(f'FW_BEGIN: {len(data)} bytes')
        return cls(
            target=struct.unpack_from('<B', data, 0)[0],
            reserved=bytes(data[1:4]),
            image_size=struct.unpack_from('<I', data, 4)[0],
            sha256=bytes(data[8:40]),
            signature=bytes(data[40:104]),
        )


@dataclass
class FwData:
    """0x0a, down. See PROTOCOL.md."""
    offset: int = 0  # byte, must be next_offset of FW_STATUS, a multiple of 8
    data: bytes = b''  # multiple of 8 bytes, except the last piece

    ID = 0x0a
    ACK = True

    def pack(self):
        return b''.join((
            struct.pack('<I', self.offset),
            _limit(self.data, 232),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 4 or len(data) > 236:
            raise ProtocolError(f'FW_DATA: {len(data)} bytes')
        return cls(
            offset=struct.unpack_from('<I', data, 0)[0],
            data=bytes(data[4:]),
        )


@dataclass
class FwEnd:
    """0x0b, down. See PROTOCOL.md."""
    action: int = 0  # enum fw_action

    ID = 0x0b
    ACK = True

    def pack(self):
        return b''.join((
            struct.pack('<B', self.action),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 1:
            raise ProtocolError(f'FW_END: {len(data)} bytes')
        return cls(
            action=struct.unpack_from('<B', data, 0)[0],
        )


@dataclass
class Reset:
    """0x0c, down. RK-PWR refuses with NOT_NOW while the carrier is on, except for an update that keeps the outputs."""
    mode: int = 0  # enum reset_mode

    ID = 0x0c
    ACK = True

    def pack(self):
        return b''.join((
            struct.pack('<B', self.mode),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 1:
            raise ProtocolError(f'RESET: {len(data)} bytes')
        return cls(
            mode=struct.unpack_from('<B', data, 0)[0],
        )


@dataclass
class Heartbeat:
    """0x0d, up. The board lives. A host that misses three of them treats the board as lost."""
    uptime_ms: int = 0  # ms, wraps after 49.7 days
    faults: int = 0  # bits power_faults or nav_faults
    rx_frames: int = 0  # good frames received
    rx_damaged: int = 0  # frames with a COBS, length or CRC error
    tx_dropped: int = 0  # frames not sent because the buffer was full
    rx_lost: int = 0  # gaps in the sequence number
    rx_version: int = 0  # frames with another protocol version
    cpu_load: int = 0  # %
    reserved: int = field(default=0, kw_only=True)
    stack_free: int = 0  # byte, never used part of the stack

    ID = 0x0d
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<I', self.uptime_ms),
            struct.pack('<I', self.faults),
            struct.pack('<I', self.rx_frames),
            struct.pack('<I', self.rx_damaged),
            struct.pack('<I', self.tx_dropped),
            struct.pack('<H', self.rx_lost),
            struct.pack('<H', self.rx_version),
            struct.pack('<B', self.cpu_load),
            struct.pack('<B', self.reserved),
            struct.pack('<H', self.stack_free),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 28:
            raise ProtocolError(f'HEARTBEAT: {len(data)} bytes')
        return cls(
            uptime_ms=struct.unpack_from('<I', data, 0)[0],
            faults=struct.unpack_from('<I', data, 4)[0],
            rx_frames=struct.unpack_from('<I', data, 8)[0],
            rx_damaged=struct.unpack_from('<I', data, 12)[0],
            tx_dropped=struct.unpack_from('<I', data, 16)[0],
            rx_lost=struct.unpack_from('<H', data, 20)[0],
            rx_version=struct.unpack_from('<H', data, 22)[0],
            cpu_load=struct.unpack_from('<B', data, 24)[0],
            reserved=struct.unpack_from('<B', data, 25)[0],
            stack_free=struct.unpack_from('<H', data, 26)[0],
        )


@dataclass
class FwStatus:
    """0x0e, up. See PROTOCOL.md."""
    state: int = 0  # enum fw_state
    error: int = 0  # enum fw_error
    reserved: int = field(default=0, kw_only=True)
    next_offset: int = 0  # byte, the host continues here after a break
    image_size: int = 0  # byte

    ID = 0x0e
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<B', self.state),
            struct.pack('<B', self.error),
            struct.pack('<H', self.reserved),
            struct.pack('<I', self.next_offset),
            struct.pack('<I', self.image_size),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 12:
            raise ProtocolError(f'FW_STATUS: {len(data)} bytes')
        return cls(
            state=struct.unpack_from('<B', data, 0)[0],
            error=struct.unpack_from('<B', data, 1)[0],
            reserved=struct.unpack_from('<H', data, 2)[0],
            next_offset=struct.unpack_from('<I', data, 4)[0],
            image_size=struct.unpack_from('<I', data, 8)[0],
        )


@dataclass
class Service:
    """0x0f, down. Service mode ends by itself. RK-PWR accepts it from the CAN bus only while the carrier is off and does not wait for its start. What the CAN bus has opened ends before the carrier gets power. While a service hold is on, RK-PWR also takes it with the carrier on. Every link has its own service mode: what the UART opens gives no right to the CAN bus, and the other way round."""
    mode: int = 0  # 0 off, 1 on
    reserved: int = field(default=0, kw_only=True)
    timeout_s: int = 0  # s, 1 to 3600
    key: int = 0  # 0x4B523153. Protects against accidents, not against people

    ID = 0x0f
    ACK = True

    def pack(self):
        return b''.join((
            struct.pack('<B', self.mode),
            struct.pack('<B', self.reserved),
            struct.pack('<H', self.timeout_s),
            struct.pack('<I', self.key),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 8:
            raise ProtocolError(f'SERVICE: {len(data)} bytes')
        return cls(
            mode=struct.unpack_from('<B', data, 0)[0],
            reserved=struct.unpack_from('<B', data, 1)[0],
            timeout_s=struct.unpack_from('<H', data, 2)[0],
            key=struct.unpack_from('<I', data, 4)[0],
        )


@dataclass
class Imu:
    """0x10, up. The header time is the capture of the data ready edge. Axes of imu_link, x forward, y left, z up. At rest z reads about +9.81."""
    gyro: list = field(default_factory=lambda: [0] * 3)  # rad/s
    accel: list = field(default_factory=lambda: [0] * 3)  # m/s2
    temperature: int = 0  # 0.01 C, of the sensor
    status: int = 0  # bits imu_status
    sample: int = 0  # counts every data ready edge

    ID = 0x10
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<3f', *self.gyro),
            struct.pack('<3f', *self.accel),
            struct.pack('<h', self.temperature),
            struct.pack('<H', self.status),
            struct.pack('<I', self.sample),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 32:
            raise ProtocolError(f'IMU: {len(data)} bytes')
        return cls(
            gyro=list(struct.unpack_from('<3f', data, 0)),
            accel=list(struct.unpack_from('<3f', data, 12)),
            temperature=struct.unpack_from('<h', data, 24)[0],
            status=struct.unpack_from('<H', data, 26)[0],
            sample=struct.unpack_from('<I', data, 28)[0],
        )


@dataclass
class GnssPvt:
    """0x11, up. The header time is the time of the position."""
    fix: int = 0  # enum fix
    satellites: int = 0
    flags: int = 0  # bits pvt_flags
    latitude: float = 0  # deg
    longitude: float = 0  # deg
    height: int = 0  # mm, above the ellipsoid
    velocity: list = field(default_factory=lambda: [0] * 3)  # m/s, east, north, up
    position_cov: list = field(default_factory=lambda: [0] * 6)  # m2, ee, nn, uu, en, eu, nu
    velocity_cov: list = field(default_factory=lambda: [0] * 6)  # m2/s2, same order
    correction_age: int = 0  # 0.01 s
    latency: int = 0  # ms, from the header time to sending

    ID = 0x11
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<B', self.fix),
            struct.pack('<B', self.satellites),
            struct.pack('<H', self.flags),
            struct.pack('<d', self.latitude),
            struct.pack('<d', self.longitude),
            struct.pack('<i', self.height),
            struct.pack('<3f', *self.velocity),
            struct.pack('<6f', *self.position_cov),
            struct.pack('<6f', *self.velocity_cov),
            struct.pack('<H', self.correction_age),
            struct.pack('<H', self.latency),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 88:
            raise ProtocolError(f'GNSS_PVT: {len(data)} bytes')
        return cls(
            fix=struct.unpack_from('<B', data, 0)[0],
            satellites=struct.unpack_from('<B', data, 1)[0],
            flags=struct.unpack_from('<H', data, 2)[0],
            latitude=struct.unpack_from('<d', data, 4)[0],
            longitude=struct.unpack_from('<d', data, 12)[0],
            height=struct.unpack_from('<i', data, 20)[0],
            velocity=list(struct.unpack_from('<3f', data, 24)),
            position_cov=list(struct.unpack_from('<6f', data, 36)),
            velocity_cov=list(struct.unpack_from('<6f', data, 60)),
            correction_age=struct.unpack_from('<H', data, 84)[0],
            latency=struct.unpack_from('<H', data, 86)[0],
        )


@dataclass
class GnssHeading:
    """0x12, up. See PROTOCOL.md."""
    mode: int = 0  # enum heading_mode
    satellites: int = 0
    flags: int = 0  # 0
    heading: float = 0  # rad, clockwise from true north. ROS yaw is pi/2 minus this
    pitch: float = 0  # rad, nose up is positive. The antennas are in line with the vehicle, so there is no roll here
    heading_sd: float = 0  # rad, one sigma
    pitch_sd: float = 0  # rad, one sigma
    baseline: float = 0  # m, measured distance of the antennas, 0.236 m in the pod

    ID = 0x12
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<B', self.mode),
            struct.pack('<B', self.satellites),
            struct.pack('<H', self.flags),
            struct.pack('<f', self.heading),
            struct.pack('<f', self.pitch),
            struct.pack('<f', self.heading_sd),
            struct.pack('<f', self.pitch_sd),
            struct.pack('<f', self.baseline),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 24:
            raise ProtocolError(f'GNSS_HEADING: {len(data)} bytes')
        return cls(
            mode=struct.unpack_from('<B', data, 0)[0],
            satellites=struct.unpack_from('<B', data, 1)[0],
            flags=struct.unpack_from('<H', data, 2)[0],
            heading=struct.unpack_from('<f', data, 4)[0],
            pitch=struct.unpack_from('<f', data, 8)[0],
            heading_sd=struct.unpack_from('<f', data, 12)[0],
            pitch_sd=struct.unpack_from('<f', data, 16)[0],
            baseline=struct.unpack_from('<f', data, 20)[0],
        )


@dataclass
class TimeStatus:
    """0x13, up. The header time is the PPS edge."""
    state: int = 0  # enum time_state
    flags: int = 0  # bits time_flags
    tai_minus_utc: int = 0  # s
    leap_pending: int = 0  # s, +1 or -1 at the end of the UTC day
    pps_count: int = 0
    pps_error: float = 0  # ns, last PPS against the filtered time base
    oscillator_offset: float = 0  # ppb
    holdover_s: int = 0  # s
    phase_error: int = 0  # ns, EVENTB stamp of the receiver minus the plan

    ID = 0x13
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<B', self.state),
            struct.pack('<B', self.flags),
            struct.pack('<b', self.tai_minus_utc),
            struct.pack('<b', self.leap_pending),
            struct.pack('<I', self.pps_count),
            struct.pack('<f', self.pps_error),
            struct.pack('<f', self.oscillator_offset),
            struct.pack('<I', self.holdover_s),
            struct.pack('<i', self.phase_error),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 24:
            raise ProtocolError(f'TIME_STATUS: {len(data)} bytes')
        return cls(
            state=struct.unpack_from('<B', data, 0)[0],
            flags=struct.unpack_from('<B', data, 1)[0],
            tai_minus_utc=struct.unpack_from('<b', data, 2)[0],
            leap_pending=struct.unpack_from('<b', data, 3)[0],
            pps_count=struct.unpack_from('<I', data, 4)[0],
            pps_error=struct.unpack_from('<f', data, 8)[0],
            oscillator_offset=struct.unpack_from('<f', data, 12)[0],
            holdover_s=struct.unpack_from('<I', data, 16)[0],
            phase_error=struct.unpack_from('<i', data, 20)[0],
        )


@dataclass
class CamTrig:
    """0x14, up. The header time is the planned edge."""
    frame: int = 0  # counts every edge since the trigger was started
    event_time: int = 0  # ns, TAI, EVENTA stamp of the receiver, 0 if none
    width: int = 0  # us
    flags: int = 0  # bits trig_flags

    ID = 0x14
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<I', self.frame),
            struct.pack('<Q', self.event_time),
            struct.pack('<H', self.width),
            struct.pack('<H', self.flags),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 16:
            raise ProtocolError(f'CAM_TRIG: {len(data)} bytes')
        return cls(
            frame=struct.unpack_from('<I', data, 0)[0],
            event_time=struct.unpack_from('<Q', data, 4)[0],
            width=struct.unpack_from('<H', data, 12)[0],
            flags=struct.unpack_from('<H', data, 14)[0],
        )


@dataclass
class NavHealth:
    """0x15, up. See PROTOCOL.md."""
    input: int = 0  # mV, after fuse and diode
    board_temperature: int = 0  # 0.01 C, TMP102
    imu_temperature: int = 0  # 0.01 C
    chip_temperature: int = 0  # 0.01 C, microcontroller
    cn0_main: int = 0  # dBHz, mean
    cn0_heading: int = 0  # dBHz, mean
    rf_flags: int = 0  # bit 0 interference, bit 1 spoofing
    status: int = 0  # bits nav_status
    gnss_crc_errors: int = 0  # damaged blocks from the receiver
    pps_rejected: int = 0
    gnss_resets: int = 0
    receiver_cpu: int = 0  # %
    receiver_error: int = 0
    receiver_temperature: int = 0  # 0.01 C, 0x7fff if unknown

    ID = 0x15
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<H', self.input),
            struct.pack('<h', self.board_temperature),
            struct.pack('<h', self.imu_temperature),
            struct.pack('<h', self.chip_temperature),
            struct.pack('<B', self.cn0_main),
            struct.pack('<B', self.cn0_heading),
            struct.pack('<H', self.rf_flags),
            struct.pack('<H', self.status),
            struct.pack('<I', self.gnss_crc_errors),
            struct.pack('<H', self.pps_rejected),
            struct.pack('<H', self.gnss_resets),
            struct.pack('<B', self.receiver_cpu),
            struct.pack('<B', self.receiver_error),
            struct.pack('<h', self.receiver_temperature),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 26:
            raise ProtocolError(f'NAV_HEALTH: {len(data)} bytes')
        return cls(
            input=struct.unpack_from('<H', data, 0)[0],
            board_temperature=struct.unpack_from('<h', data, 2)[0],
            imu_temperature=struct.unpack_from('<h', data, 4)[0],
            chip_temperature=struct.unpack_from('<h', data, 6)[0],
            cn0_main=struct.unpack_from('<B', data, 8)[0],
            cn0_heading=struct.unpack_from('<B', data, 9)[0],
            rf_flags=struct.unpack_from('<H', data, 10)[0],
            status=struct.unpack_from('<H', data, 12)[0],
            gnss_crc_errors=struct.unpack_from('<I', data, 14)[0],
            pps_rejected=struct.unpack_from('<H', data, 18)[0],
            gnss_resets=struct.unpack_from('<H', data, 20)[0],
            receiver_cpu=struct.unpack_from('<B', data, 22)[0],
            receiver_error=struct.unpack_from('<B', data, 23)[0],
            receiver_temperature=struct.unpack_from('<h', data, 24)[0],
        )


@dataclass
class GnssRaw:
    """0x16, up. Unchanged receiver output in pieces."""
    data: bytes = b''

    ID = 0x16
    ACK = False

    def pack(self):
        return b''.join((
            _limit(self.data, 240),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 0 or len(data) > 240:
            raise ProtocolError(f'GNSS_RAW: {len(data)} bytes')
        return cls(
            data=bytes(data[0:]),
        )


@dataclass
class Rtcm:
    """0x20, down. Passed to the receiver."""
    data: bytes = b''

    ID = 0x20
    ACK = False

    def pack(self):
        return b''.join((
            _limit(self.data, 240),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 0 or len(data) > 240:
            raise ProtocolError(f'RTCM: {len(data)} bytes')
        return cls(
            data=bytes(data[0:]),
        )


@dataclass
class TrigSet:
    """0x21, down. See PROTOCOL.md."""
    enable: int = 0
    rate: int = 0  # Hz, 10, 15, 20 or 30
    width: int = 0  # us, 100 to 5000
    phase: int = 0  # ns, after the PPS

    ID = 0x21
    ACK = True

    def pack(self):
        return b''.join((
            struct.pack('<B', self.enable),
            struct.pack('<B', self.rate),
            struct.pack('<H', self.width),
            struct.pack('<i', self.phase),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 8:
            raise ProtocolError(f'TRIG_SET: {len(data)} bytes')
        return cls(
            enable=struct.unpack_from('<B', data, 0)[0],
            rate=struct.unpack_from('<B', data, 1)[0],
            width=struct.unpack_from('<H', data, 2)[0],
            phase=struct.unpack_from('<i', data, 4)[0],
        )


@dataclass
class GnssText:
    """0x22, down. Command line for the receiver. Only in service mode."""
    text: bytes = b''

    ID = 0x22
    ACK = True

    def pack(self):
        return b''.join((
            _limit(self.text, 240),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 0 or len(data) > 240:
            raise ProtocolError(f'GNSS_TEXT: {len(data)} bytes')
        return cls(
            text=bytes(data[0:]),
        )


@dataclass
class PwrState:
    """0x30, up. STOPPING with a running timer is the request to the module to shut down. SERVICE_HOLD: a service hold was asked for. With step 0 the kit is still off and the next start is a held one, with a higher step the bus is on and the carrier is held. The timer then runs to the end of the request or of the hold."""
    state: int = 0  # enum power_state
    reason: int = 0  # enum power_reason
    inputs: int = 0  # bits power_inputs
    faults: int = 0  # bits power_faults, now
    faults_latched: int = 0  # since the start or the last FAULT_CLEAR
    timer: int = 0  # s, until the power goes off, 0xffff if no stop is planned. In SERVICE_HOLD until that ends
    step: int = 0  # step of the sequence, for service
    carrier_restarts: int = 0  # in a row

    ID = 0x30
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<B', self.state),
            struct.pack('<B', self.reason),
            struct.pack('<H', self.inputs),
            struct.pack('<I', self.faults),
            struct.pack('<I', self.faults_latched),
            struct.pack('<H', self.timer),
            struct.pack('<B', self.step),
            struct.pack('<B', self.carrier_restarts),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 16:
            raise ProtocolError(f'PWR_STATE: {len(data)} bytes')
        return cls(
            state=struct.unpack_from('<B', data, 0)[0],
            reason=struct.unpack_from('<B', data, 1)[0],
            inputs=struct.unpack_from('<H', data, 2)[0],
            faults=struct.unpack_from('<I', data, 4)[0],
            faults_latched=struct.unpack_from('<I', data, 8)[0],
            timer=struct.unpack_from('<H', data, 12)[0],
            step=struct.unpack_from('<B', data, 14)[0],
            carrier_restarts=struct.unpack_from('<B', data, 15)[0],
        )


@dataclass
class PwrRails:
    """0x31, up. See PROTOCOL.md."""
    battery: int = 0  # 10 mV, J1
    battery_current: int = 0  # mA, 65535 is 65.5 A or more
    input: int = 0  # 10 mV, after the surge stopper
    bus: int = 0  # mV, 23.5 V main bus
    phase_a: int = 0  # mA
    phase_b: int = 0  # mA
    camera_bus: int = 0  # mV, 12 V bus
    ignition: int = 0  # 10 mV, J11 pin 8
    stop_loop: int = 0  # mV, J11 pin 6
    vdda: int = 0  # mV, supply of the microcontroller
    energy: float = 0  # Wh, from the battery since the start

    ID = 0x31
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<H', self.battery),
            struct.pack('<H', self.battery_current),
            struct.pack('<H', self.input),
            struct.pack('<H', self.bus),
            struct.pack('<H', self.phase_a),
            struct.pack('<H', self.phase_b),
            struct.pack('<H', self.camera_bus),
            struct.pack('<H', self.ignition),
            struct.pack('<H', self.stop_loop),
            struct.pack('<H', self.vdda),
            struct.pack('<f', self.energy),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 24:
            raise ProtocolError(f'PWR_RAILS: {len(data)} bytes')
        return cls(
            battery=struct.unpack_from('<H', data, 0)[0],
            battery_current=struct.unpack_from('<H', data, 2)[0],
            input=struct.unpack_from('<H', data, 4)[0],
            bus=struct.unpack_from('<H', data, 6)[0],
            phase_a=struct.unpack_from('<H', data, 8)[0],
            phase_b=struct.unpack_from('<H', data, 10)[0],
            camera_bus=struct.unpack_from('<H', data, 12)[0],
            ignition=struct.unpack_from('<H', data, 14)[0],
            stop_loop=struct.unpack_from('<H', data, 16)[0],
            vdda=struct.unpack_from('<H', data, 18)[0],
            energy=struct.unpack_from('<f', data, 20)[0],
        )


@dataclass
class PwrChannels:
    """0x32, up. See PROTOCOL.md."""
    channel: list = field(default_factory=lambda: [(0, 0)] * 13)  # 13 times (current, status), index is enum channel
    standby_5v: int = 0  # enum channel_status of the 5 V output on J11

    ID = 0x32
    ACK = False

    def pack(self):
        return b''.join((
            b''.join(struct.pack('<HB', *x) for x in _count(self.channel, 13)),
            struct.pack('<B', self.standby_5v),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 40:
            raise ProtocolError(f'PWR_CHANNELS: {len(data)} bytes')
        return cls(
            channel=[struct.unpack_from('<HB', data, 0 + i * 3) for i in range(13)],
            standby_5v=struct.unpack_from('<B', data, 39)[0],
        )


@dataclass
class PwrThermal:
    """0x33, up. See PROTOCOL.md."""
    phase_a: int = 0  # 0.01 C, 0x7fff if unknown, also below
    phase_b: int = 0  # 0.01 C
    front_end: int = 0  # 0.01 C
    chip: int = 0  # 0.01 C, microcontroller
    fan_speed: list = field(default_factory=lambda: [0] * 2)  # rpm
    fan_duty: bytes = bytes(2)  # %
    flags: int = 0  # bits thermal_flags

    ID = 0x33
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<h', self.phase_a),
            struct.pack('<h', self.phase_b),
            struct.pack('<h', self.front_end),
            struct.pack('<h', self.chip),
            struct.pack('<2H', *self.fan_speed),
            struct.pack('<2s', bytes(self.fan_duty)),
            struct.pack('<H', self.flags),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 16:
            raise ProtocolError(f'PWR_THERMAL: {len(data)} bytes')
        return cls(
            phase_a=struct.unpack_from('<h', data, 0)[0],
            phase_b=struct.unpack_from('<h', data, 2)[0],
            front_end=struct.unpack_from('<h', data, 4)[0],
            chip=struct.unpack_from('<h', data, 6)[0],
            fan_speed=list(struct.unpack_from('<2H', data, 8)),
            fan_duty=bytes(data[12:14]),
            flags=struct.unpack_from('<H', data, 14)[0],
        )


@dataclass
class PwrLimit:
    """0x38, up. REDUCE comes when one fan stops or a converter is hot. SHUT_DOWN comes when both fans stop and the vehicle stands."""
    request: int = 0  # enum limit_request
    reason: int = 0  # enum power_reason
    module_power: int = 0  # 0.1 W, 0xffff if there is no limit

    ID = 0x38
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<B', self.request),
            struct.pack('<B', self.reason),
            struct.pack('<H', self.module_power),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 4:
            raise ProtocolError(f'PWR_LIMIT: {len(data)} bytes')
        return cls(
            request=struct.unpack_from('<B', data, 0)[0],
            reason=struct.unpack_from('<B', data, 1)[0],
            module_power=struct.unpack_from('<H', data, 2)[0],
        )


@dataclass
class HostState:
    """0x50, down. Heartbeat of the host, for both boards. RK-NAV uses only state and flags."""
    state: int = 0  # enum host_state
    flags: int = 0  # bits host_flags
    module_type: int = 0  # enum module_type
    fan_request: int = 0  # %, 255 is automatic. The board can always go higher
    module_temperature: int = 0  # 0.01 C, 0x7fff if unknown
    module_power: int = 0  # 0.1 W, 0xffff if unknown
    vehicle_speed: int = 0  # cm/s, 0xffff if unknown, then the board takes it as standing
    reserved: int = field(default=0, kw_only=True)

    ID = 0x50
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<B', self.state),
            struct.pack('<B', self.flags),
            struct.pack('<B', self.module_type),
            struct.pack('<B', self.fan_request),
            struct.pack('<h', self.module_temperature),
            struct.pack('<H', self.module_power),
            struct.pack('<H', self.vehicle_speed),
            struct.pack('<H', self.reserved),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 12:
            raise ProtocolError(f'HOST_STATE: {len(data)} bytes')
        return cls(
            state=struct.unpack_from('<B', data, 0)[0],
            flags=struct.unpack_from('<B', data, 1)[0],
            module_type=struct.unpack_from('<B', data, 2)[0],
            fan_request=struct.unpack_from('<B', data, 3)[0],
            module_temperature=struct.unpack_from('<h', data, 4)[0],
            module_power=struct.unpack_from('<H', data, 6)[0],
            vehicle_speed=struct.unpack_from('<H', data, 8)[0],
            reserved=struct.unpack_from('<H', data, 10)[0],
        )


@dataclass
class ChannelSet:
    """0x51, down. The host cannot switch the carrier and the fans."""
    channel: int = 0  # enum channel, 0 to 9
    action: int = 0  # enum channel_action

    ID = 0x51
    ACK = True

    def pack(self):
        return b''.join((
            struct.pack('<B', self.channel),
            struct.pack('<B', self.action),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 2:
            raise ProtocolError(f'CHANNEL_SET: {len(data)} bytes')
        return cls(
            channel=struct.unpack_from('<B', data, 0)[0],
            action=struct.unpack_from('<B', data, 1)[0],
        )


@dataclass
class Shutdown:
    """0x52, down. The host sends it when it stops, also as the answer to STOPPING. Sending it again does not move the end without limit: outputs go off at the latest 300 s after the first one, or SHUTDOWN_TIMEOUT after STOPPING if the board has asked."""
    action: int = 0  # enum shutdown_action
    reserved: int = field(default=0, kw_only=True)
    timeout: int = 0  # s, longest wait for the end of the operating system, 5 to 300

    ID = 0x52
    ACK = True

    def pack(self):
        return b''.join((
            struct.pack('<B', self.action),
            struct.pack('<B', self.reserved),
            struct.pack('<H', self.timeout),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 4:
            raise ProtocolError(f'SHUTDOWN: {len(data)} bytes')
        return cls(
            action=struct.unpack_from('<B', data, 0)[0],
            reserved=struct.unpack_from('<B', data, 1)[0],
            timeout=struct.unpack_from('<H', data, 2)[0],
        )


@dataclass
class FaultClear:
    """0x54, down. Clears latched faults and lets the carrier restart again. A fault that is still there comes back."""
    mask: int = 0  # bits power_faults

    ID = 0x54
    ACK = True

    def pack(self):
        return b''.join((
            struct.pack('<I', self.mask),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 4:
            raise ProtocolError(f'FAULT_CLEAR: {len(data)} bytes')
        return cls(
            mask=struct.unpack_from('<I', data, 0)[0],
        )


@dataclass
class ServiceHold:
    """0x55, down. Keeps the carrier on without a running host, to flash the module in the pod. Motion stays forbidden and the sensors stay off. START needs service mode on the same link (else NOT_ALLOWED) and the kit off, or a console on J12 in the place of a module that has not spoken since its start (else NOT_NOW). It ends with END, with SERVICE_HOLD_LIMIT, with every stop and with the loss of the supply. See rk-pwr/README.md."""
    action: int = 0  # enum hold_action
    reserved: bytes = field(default=bytes(3), kw_only=True)

    ID = 0x55
    ACK = True

    def pack(self):
        return b''.join((
            struct.pack('<B', self.action),
            struct.pack('<3s', bytes(self.reserved)),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 4:
            raise ProtocolError(f'SERVICE_HOLD: {len(data)} bytes')
        return cls(
            action=struct.unpack_from('<B', data, 0)[0],
            reserved=bytes(data[1:4]),
        )


@dataclass
class Event:
    """0x70, up. The header time is the time of the event, also in a replay."""
    index: int = 0  # counts all events of the board, survives a restart
    start: int = 0  # number of the start of the board
    code: int = 0  # enum event
    source: int = 0  # channel or fan, 255 if none. SERVICE_MODE: the link, 1 UART, 2 CAN
    severity: int = 0  # enum level
    flags: int = 0  # bits event_flags
    reserved: int = field(default=0, kw_only=True)
    value: int = 0  # depends on the code
    uptime_ms: int = 0  # ms, of that start

    ID = 0x70
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<I', self.index),
            struct.pack('<H', self.start),
            struct.pack('<H', self.code),
            struct.pack('<B', self.source),
            struct.pack('<B', self.severity),
            struct.pack('<B', self.flags),
            struct.pack('<B', self.reserved),
            struct.pack('<i', self.value),
            struct.pack('<I', self.uptime_ms),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 20:
            raise ProtocolError(f'EVENT: {len(data)} bytes')
        return cls(
            index=struct.unpack_from('<I', data, 0)[0],
            start=struct.unpack_from('<H', data, 4)[0],
            code=struct.unpack_from('<H', data, 6)[0],
            source=struct.unpack_from('<B', data, 8)[0],
            severity=struct.unpack_from('<B', data, 9)[0],
            flags=struct.unpack_from('<B', data, 10)[0],
            reserved=struct.unpack_from('<B', data, 11)[0],
            value=struct.unpack_from('<i', data, 12)[0],
            uptime_ms=struct.unpack_from('<I', data, 16)[0],
        )


@dataclass
class EventLogReq:
    """0x71, down. Clearing needs the UART or service mode. Entries come as EVENT with REPLAY set, at most 50 per second."""
    first: int = 0  # index to start with
    count: int = 0  # 0 is all
    action: int = 0  # enum log_action
    reserved: int = field(default=0, kw_only=True)

    ID = 0x71
    ACK = True

    def pack(self):
        return b''.join((
            struct.pack('<I', self.first),
            struct.pack('<H', self.count),
            struct.pack('<B', self.action),
            struct.pack('<B', self.reserved),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 8:
            raise ProtocolError(f'EVENT_LOG_REQ: {len(data)} bytes')
        return cls(
            first=struct.unpack_from('<I', data, 0)[0],
            count=struct.unpack_from('<H', data, 4)[0],
            action=struct.unpack_from('<B', data, 6)[0],
            reserved=struct.unpack_from('<B', data, 7)[0],
        )


@dataclass
class EventLogInfo:
    """0x72, up. See PROTOCOL.md."""
    oldest: int = 0  # first index still stored
    next: int = 0  # index of the next event
    starts: int = 0  # number of starts of the board
    capacity: int = 0

    ID = 0x72
    ACK = False

    def pack(self):
        return b''.join((
            struct.pack('<I', self.oldest),
            struct.pack('<I', self.next),
            struct.pack('<H', self.starts),
            struct.pack('<H', self.capacity),
        ))

    @classmethod
    def unpack(cls, data):
        if len(data) < 12:
            raise ProtocolError(f'EVENT_LOG_INFO: {len(data)} bytes')
        return cls(
            oldest=struct.unpack_from('<I', data, 0)[0],
            next=struct.unpack_from('<I', data, 4)[0],
            starts=struct.unpack_from('<H', data, 8)[0],
            capacity=struct.unpack_from('<H', data, 10)[0],
        )


MESSAGES = {c.ID: c for c in (Info, Ack, Log, TimeReq, TimeResp, Get, ParamSet, ParamValue, FwBegin, FwData, FwEnd, Reset, Heartbeat, FwStatus, Service, Imu, GnssPvt, GnssHeading, TimeStatus, CamTrig, NavHealth, GnssRaw, Rtcm, TrigSet, GnssText, PwrState, PwrRails, PwrChannels, PwrThermal, PwrLimit, HostState, ChannelSet, Shutdown, FaultClear, ServiceHold, Event, EventLogReq, EventLogInfo)}
DIRECTION = {0x01: 'up', 0x02: 'both', 0x03: 'up', 0x04: 'down', 0x05: 'up', 0x06: 'down', 0x07: 'down', 0x08: 'up', 0x09: 'down', 0x0a: 'down', 0x0b: 'down', 0x0c: 'down', 0x0d: 'up', 0x0e: 'up', 0x0f: 'down', 0x10: 'up', 0x11: 'up', 0x12: 'up', 0x13: 'up', 0x14: 'up', 0x15: 'up', 0x16: 'up', 0x20: 'down', 0x21: 'down', 0x22: 'down', 0x30: 'up', 0x31: 'up', 0x32: 'up', 0x33: 'up', 0x38: 'up', 0x50: 'down', 0x51: 'down', 0x52: 'down', 0x54: 'down', 0x55: 'down', 0x70: 'up', 0x71: 'down', 0x72: 'up'}
BOARDS = {'NAV': 1, 'PWR': 2, 'CAB': 3}
MESSAGE_BOARDS = {0x01: ('NAV', 'PWR'), 0x02: ('NAV', 'PWR'), 0x03: ('NAV', 'PWR'), 0x04: ('NAV', 'PWR'), 0x05: ('NAV', 'PWR'), 0x06: ('NAV', 'PWR'), 0x07: ('NAV', 'PWR'), 0x08: ('NAV', 'PWR'), 0x09: ('NAV', 'PWR'), 0x0a: ('NAV', 'PWR'), 0x0b: ('NAV', 'PWR'), 0x0c: ('NAV', 'PWR'), 0x0d: ('NAV', 'PWR'), 0x0e: ('NAV', 'PWR'), 0x0f: ('NAV', 'PWR'), 0x10: ('NAV',), 0x11: ('NAV',), 0x12: ('NAV',), 0x13: ('NAV',), 0x14: ('NAV',), 0x15: ('NAV',), 0x16: ('NAV',), 0x20: ('NAV',), 0x21: ('NAV',), 0x22: ('NAV',), 0x30: ('PWR',), 0x31: ('PWR',), 0x32: ('PWR',), 0x33: ('PWR',), 0x38: ('PWR',), 0x50: ('NAV', 'PWR'), 0x51: ('PWR',), 0x52: ('PWR',), 0x54: ('PWR',), 0x55: ('PWR',), 0x70: ('NAV', 'PWR'), 0x71: ('NAV', 'PWR'), 0x72: ('NAV', 'PWR')}

# name: (id, type, default, smallest, largest, unit, text)
PARAMETERS = {
    'IMU_RATE': (0x0001, 'u32', 200, 50, 200, 'Hz', 'IMU messages per second'),
    'PPS_DELAY': (0x0002, 'i32', 0, -100000, 100000, 'ns', 'Delay of cable and buffers, set at the board test'),
    'RAW_OUTPUT': (0x0003, 'u32', 0, 0, 1, '', 'Send GNSS_RAW'),
    'TRIGGER_RATE': (0x0004, 'u32', 30, 0, 30, 'Hz', 'Camera trigger after a start, 0 is off. Allowed 0, 10, 15, 20, 30'),
    'TRIGGER_WIDTH': (0x0005, 'u32', 1000, 100, 5000, 'us', ''),
    'TRIGGER_PHASE': (0x0006, 'i32', 0, 0, 100000000, 'ns', 'After the PPS'),
    'HOLDOVER_LIMIT': (0x0007, 'u32', 155, 1, 3600, 's', 'Time until the state goes to FREE_RUN. 155 s is the camera limit of the timing analysis'),
    'GYRO_BIAS_X': (0x0010, 'f32', 0.0, -0.2, 0.2, 'rad/s', 'Subtracted from the reading'),
    'GYRO_BIAS_Y': (0x0011, 'f32', 0.0, -0.2, 0.2, 'rad/s', ''),
    'GYRO_BIAS_Z': (0x0012, 'f32', 0.0, -0.2, 0.2, 'rad/s', ''),
    'ACCEL_BIAS_X': (0x0013, 'f32', 0.0, -2.0, 2.0, 'm/s2', ''),
    'ACCEL_BIAS_Y': (0x0014, 'f32', 0.0, -2.0, 2.0, 'm/s2', ''),
    'ACCEL_BIAS_Z': (0x0015, 'f32', 0.0, -2.0, 2.0, 'm/s2', ''),
    'IGNITION_OFF_DELAY': (0x0101, 'u32', 60, 0, 3600, 's', 'From ignition off to the stop'),
    'BATTERY_STOP': (0x0102, 'u32', 11500, 9000, 15000, 'mV', 'Stop below this'),
    'CHANNELS_AT_START': (0x0103, 'u32', 2041, 0, 2047, '', 'Bit mask of enum channel: lidar A, five radars, both camera boards, carrier'),
    'BATTERY_STOP_DELAY': (0x0104, 'u32', 60, 1, 600, 's', 'Time below BATTERY_STOP'),
    'BATTERY_START': (0x0105, 'u32', 12800, 9000, 15000, 'mV', 'Start again above this'),
    'IGNITION_THRESHOLD': (0x0106, 'u32', 8000, 3000, 15000, 'mV', 'Ignition counts as on above this'),
    'HOST_TIMEOUT': (0x0107, 'u32', 10, 3, 60, 's', 'Host counts as silent after this'),
    'HOST_START_LIMIT': (0x0108, 'u32', 180, 30, 900, 's', 'Restart the carrier when the host is silent this long after a start'),
    'HOST_RESTARTS': (0x0109, 'u32', 3, 0, 10, '', 'Restarts in a row'),
    'SHUTDOWN_TIMEOUT': (0x010a, 'u32', 60, 5, 300, 's', 'Longest wait for the shutdown of the module'),
    'CARRIER_CURRENT_LIMIT': (0x010b, 'u32', 12500, 1000, 20000, 'mA', 'Carrier off above this for 100 ms'),
    'TEMPERATURE_REDUCE': (0x010c, 'i32', 9500, 5000, 11000, '0.01 C', 'Ask for less power above this'),
    'TEMPERATURE_OFF': (0x010d, 'i32', 11000, 6000, 12000, '0.01 C', 'Shut down above this'),
    'LIMIT_T4000': (0x010e, 'u32', 860, 100, 2000, '0.1 W', 'Module power with one fan'),
    'LIMIT_T5000': (0x010f, 'u32', 1000, 100, 2000, '0.1 W', 'Module power with one fan. Above 100 W it has no effect, see rk-pwr/src/limits.h'),
    'STOP_LOOP_THRESHOLD': (0x0110, 'u32', 1500, 500, 4000, 'mV', 'Loop counts as closed above this at J11 pin 6'),
    'SERVICE_HOLD_LIMIT': (0x0111, 'u32', 7200, 60, 14400, 's', 'Longest service hold'),
    'GAIN_LIDAR_A': (0x0120, 'f32', 1.0, 0.8, 1.25, '', 'Correction of the current monitor, set at the end of line test'),
    'GAIN_LIDAR_B': (0x0121, 'f32', 1.0, 0.8, 1.25, '', 'Correction of the current monitor, set at the end of line test'),
    'GAIN_LIDAR_C': (0x0122, 'f32', 1.0, 0.8, 1.25, '', 'Correction of the current monitor, set at the end of line test'),
    'GAIN_RADAR_0': (0x0123, 'f32', 1.0, 0.8, 1.25, '', 'Correction of the current monitor, set at the end of line test'),
    'GAIN_RADAR_1': (0x0124, 'f32', 1.0, 0.8, 1.25, '', 'Correction of the current monitor, set at the end of line test'),
    'GAIN_RADAR_2': (0x0125, 'f32', 1.0, 0.8, 1.25, '', 'Correction of the current monitor, set at the end of line test'),
    'GAIN_RADAR_3': (0x0126, 'f32', 1.0, 0.8, 1.25, '', 'Correction of the current monitor, set at the end of line test'),
    'GAIN_RADAR_4': (0x0127, 'f32', 1.0, 0.8, 1.25, '', 'Correction of the current monitor, set at the end of line test'),
    'GAIN_CAMERA_A': (0x0128, 'f32', 1.0, 0.8, 1.25, '', 'Correction of the current monitor, set at the end of line test'),
    'GAIN_CAMERA_B': (0x0129, 'f32', 1.0, 0.8, 1.25, '', 'Correction of the current monitor, set at the end of line test'),
    'GAIN_CARRIER': (0x012a, 'f32', 1.0, 0.8, 1.25, '', 'Correction of the current monitor, set at the end of line test'),
    'GAIN_FAN_0': (0x012b, 'f32', 1.0, 0.8, 1.25, '', 'Correction of the current monitor, set at the end of line test'),
    'GAIN_FAN_1': (0x012c, 'f32', 1.0, 0.8, 1.25, '', 'Correction of the current monitor, set at the end of line test'),
    'GAIN_PHASE_A': (0x012d, 'f32', 1.0, 0.8, 1.25, '', 'Correction of the current monitor, set at the end of line test'),
    'GAIN_PHASE_B': (0x012e, 'f32', 1.0, 0.8, 1.25, '', 'Correction of the current monitor, set at the end of line test'),
    'GAIN_BATTERY': (0x012f, 'f32', 1.0, 0.8, 1.25, '', 'Correction of the current monitor, set at the end of line test'),
}

def _count(items, n):
    if len(items) != n:
        raise ProtocolError(f'{len(items)} entries, {n} expected')
    return items


def _limit(data, n):
    if len(data) > n:
        raise ProtocolError(f'{len(data)} bytes, at most {n}')
    return bytes(data)


def param_bits(kind, value):
    """The value field of PARAM_SET as an integer. kind is u32, i32 or f32."""
    return struct.unpack('<I', struct.pack({'u32': '<I', 'i32': '<i', 'f32': '<f'}[kind], value))[0]


def param_value(kind, bits):
    return struct.unpack({'u32': '<I', 'i32': '<i', 'f32': '<f'}[kind], struct.pack('<I', bits))[0]


def cobs_encode(data):
    out, block = bytearray(), bytearray()
    for b in bytes(data) + b'\0':
        if b:
            block.append(b)
            if len(block) < 254:
                continue
        out += bytes([len(block) + 1]) + block
        block.clear()
    return bytes(out)


def cobs_decode(data):
    out, i = bytearray(), 0
    while i < len(data):
        n = data[i]
        if n == 0 or i + n > len(data) or 0 in data[i + 1:i + n]:
            raise ProtocolError('bad COBS block')
        out += data[i + 1:i + n]
        i += n
        if n < 255 and i < len(data):
            out.append(0)
    return bytes(out)


@dataclass
class Frame:
    type: int
    seq: int
    time_ns: int
    payload: bytes
    flags: int = 0
    version: int = VERSION

    def body(self):
        """Header, payload and CRC-32, before COBS."""
        if len(self.payload) > PAYLOAD_MAX:
            raise ProtocolError('payload too long')
        body = struct.pack('<BBHQ', self.type, self.version << 4 | self.flags & 15, self.seq & 0xffff, self.time_ns) + self.payload
        return body + struct.pack('<I', zlib.crc32(body))

    def wire(self):
        return cobs_encode(self.body()) + b'\0'

    @classmethod
    def from_body(cls, data):
        if not 16 <= len(data) <= 16 + PAYLOAD_MAX:
            raise ProtocolError('frame length')
        body, (crc,) = data[:-4], struct.unpack('<I', data[-4:])
        if zlib.crc32(body) != crc:
            raise ProtocolError('CRC')
        kind, vf, seq, t = struct.unpack_from('<BBHQ', body)
        frame = cls(kind, seq, t, bytes(body[12:]), vf & 15, vf >> 4)
        if frame.version != VERSION:
            raise VersionError(frame)
        return frame

    @classmethod
    def from_wire(cls, raw):
        """raw is one frame without the closing zero."""
        return cls.from_body(cobs_decode(raw))

    def message(self):
        """The payload as a message object. KeyError for an unknown type."""
        return MESSAGES[self.type].unpack(self.payload)


class Receiver:
    """Cuts a byte stream into frames. Counts what is damaged, lost or of another version."""

    def __init__(self):
        self.buf, self.skip = bytearray(), False
        self.good = self.damaged = self.other_version = self.lost = 0
        self.last_seq = None

    def push(self, data):
        out = []
        for b in data:
            if b:
                if len(self.buf) >= 16 + PAYLOAD_MAX + 2:
                    self.skip = True
                else:
                    self.buf.append(b)
                continue
            raw, skip = bytes(self.buf), self.skip
            self.buf.clear()
            self.skip = False
            if not raw:
                continue
            try:
                if skip:
                    raise ProtocolError('too long')
                frame = Frame.from_wire(raw)
            except VersionError:
                self.other_version += 1
                continue
            except ProtocolError:
                self.damaged += 1
                continue
            self.good += 1
            if self.last_seq is not None:
                gap = (frame.seq - self.last_seq - 1) & 0xffff
                self.lost += gap if gap < 0x8000 else 0
            self.last_seq = frame.seq
            out.append(frame)
        return out


FD_SIZES = (0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64)


def can_id(board, down, kind, index, last):
    return 0x15 << 24 | board << 20 | bool(down) << 19 | kind << 8 | bool(last) << 7 | index


def can_split(frame, board, down):
    """List of (29 bit ID, data) for one frame."""
    body, out = frame.body(), []
    for i in range(0, len(body), 62):
        part = body[i:i + 62]
        data = bytes([frame.seq & 255, len(part)]) + part
        size = next(s for s in FD_SIZES if s >= len(data))
        out.append((can_id(board, down, frame.type, i // 62, i + 62 >= len(body)), data + bytes(size - len(data))))
    return out


class CanJoiner:
    """Puts the CAN FD frames of one sender back together."""

    def __init__(self, board, down):
        self.match, self.buf, self.next, self.key = can_id(board, down, 0, 0, 0), bytearray(), 0, None
        self.damaged = 0

    def push(self, ident, data):
        if ident & 0x1ff80000 != self.match or len(data) < 2 or data[1] > len(data) - 2 or data[1] > 62:
            return None
        index, last, key = ident & 127, ident >> 7 & 1, (ident >> 8 & 255, data[0])
        if index == 0:
            self.damaged += self.next != 0
            self.buf, self.next, self.key = bytearray(), 0, key
        if index != self.next or key != self.key:
            self.damaged += 1
            self.next, self.key = 0, None
            return None
        self.buf += data[2:2 + data[1]]
        self.next = index + 1
        if not last:
            return None
        self.next, self.key = 0, None
        try:
            frame = Frame.from_body(bytes(self.buf))
        except ProtocolError:
            self.damaged += 1
            return None
        if frame.type != key[0]:
            self.damaged += 1
            return None
        return frame

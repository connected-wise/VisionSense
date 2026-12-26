/* SPDX-License-Identifier: Apache-2.0 */
/* Written by gen_protocol.py from protocol.yaml. Do not edit. C11 and C++17. */
#ifndef RK_PROTO_H
#define RK_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RKP_VERSION 1u
#define RKP_SCHEMA 0x8015a760u /* CRC-32 over the layout of all messages */
#define RKP_BAUD 921600u
#define RKP_HEADER_SIZE 12u
#define RKP_CRC_SIZE 4u
#define RKP_PAYLOAD_MAX 240u
#define RKP_RAW_MAX 256u /* header, payload, CRC */
#define RKP_WIRE_MAX 259u /* after COBS, with the closing zero */
#define RKP_CAN_NOMINAL 500000u
#define RKP_CAN_DATA 2000000u
#define RKP_FLAG_TIME_LOCKED 1u /* The header time is TAI and the time base is locked to GNSS */
#define RKP_FLAG_TIME_HOLDOVER 2u /* The header time is TAI in holdover */

/* Results of the encode and decode functions. A positive result of an encode function is the length. */
enum { RKP_OK = 0, RKP_ERR_SPACE = -1, RKP_ERR_LENGTH = -2, RKP_ERR_COBS = -3, RKP_ERR_CRC = -4, RKP_ERR_VERSION = -5 };

/* Message numbers */
enum {
    RKP_ID_INFO = 0x01,
    RKP_ID_ACK = 0x02,
    RKP_ID_LOG = 0x03,
    RKP_ID_TIME_REQ = 0x04,
    RKP_ID_TIME_RESP = 0x05,
    RKP_ID_GET = 0x06,
    RKP_ID_PARAM_SET = 0x07,
    RKP_ID_PARAM_VALUE = 0x08,
    RKP_ID_FW_BEGIN = 0x09,
    RKP_ID_FW_DATA = 0x0a,
    RKP_ID_FW_END = 0x0b,
    RKP_ID_RESET = 0x0c,
    RKP_ID_HEARTBEAT = 0x0d,
    RKP_ID_FW_STATUS = 0x0e,
    RKP_ID_SERVICE = 0x0f,
    RKP_ID_IMU = 0x10,
    RKP_ID_GNSS_PVT = 0x11,
    RKP_ID_GNSS_HEADING = 0x12,
    RKP_ID_TIME_STATUS = 0x13,
    RKP_ID_CAM_TRIG = 0x14,
    RKP_ID_NAV_HEALTH = 0x15,
    RKP_ID_GNSS_RAW = 0x16,
    RKP_ID_RTCM = 0x20,
    RKP_ID_TRIG_SET = 0x21,
    RKP_ID_GNSS_TEXT = 0x22,
    RKP_ID_PWR_STATE = 0x30,
    RKP_ID_PWR_RAILS = 0x31,
    RKP_ID_PWR_CHANNELS = 0x32,
    RKP_ID_PWR_THERMAL = 0x33,
    RKP_ID_PWR_LIMIT = 0x38,
    RKP_ID_HOST_STATE = 0x50,
    RKP_ID_CHANNEL_SET = 0x51,
    RKP_ID_SHUTDOWN = 0x52,
    RKP_ID_FAULT_CLEAR = 0x54,
    RKP_ID_SERVICE_HOLD = 0x55,
    RKP_ID_EVENT = 0x70,
    RKP_ID_EVENT_LOG_REQ = 0x71,
    RKP_ID_EVENT_LOG_INFO = 0x72,
};

/* Board number */
enum rkp_board {
    RKP_BOARD_NAV = 1,
    RKP_BOARD_PWR = 2,
    RKP_BOARD_CAB = 3,
};
/* Why the microcontroller started */
enum rkp_reset_cause {
    RKP_RESET_CAUSE_UNKNOWN = 0,
    RKP_RESET_CAUSE_POWER = 1,
    RKP_RESET_CAUSE_PIN = 2,
    RKP_RESET_CAUSE_SOFTWARE = 3,
    RKP_RESET_CAUSE_WATCHDOG = 4,
    RKP_RESET_CAUSE_BROWN_OUT = 5,
    RKP_RESET_CAUSE_LOW_POWER = 6,
    RKP_RESET_CAUSE_OPTION_BYTES = 7,
    RKP_RESET_CAUSE_CRASH = 8,
    RKP_RESET_CAUSE_UPDATE = 9,
};
/* Where the running image came from */
enum rkp_slot {
    RKP_SLOT_NO_LOADER = 0,
    RKP_SLOT_SLOT_RUN = 1,
    RKP_SLOT_SLOT_TRIAL = 2,
    RKP_SLOT_SLOT_PREVIOUS = 3,
};
/* Answer to a command */
enum rkp_result {
    RKP_RESULT_OK = 0,
    RKP_RESULT_UNKNOWN = 1,
    RKP_RESULT_BAD_VALUE = 2,
    RKP_RESULT_NOT_NOW = 3,
    RKP_RESULT_BUSY = 4,
    RKP_RESULT_FAILED = 5,
    RKP_RESULT_NOT_ALLOWED = 6,
};
/* Severity of log lines and events */
enum rkp_level {
    RKP_LEVEL_DEBUG = 0,
    RKP_LEVEL_INFO = 1,
    RKP_LEVEL_WARN = 2,
    RKP_LEVEL_ERROR = 3,
    RKP_LEVEL_FATAL = 4,
};
/* How the 4 value bytes of a parameter are read */
enum rkp_value_type {
    RKP_VALUE_TYPE_U32 = 0,
    RKP_VALUE_TYPE_I32 = 1,
    RKP_VALUE_TYPE_F32 = 2,
};
/* Action in FW_END */
enum rkp_fw_action {
    RKP_FW_ACTION_ABORT = 0,
    RKP_FW_ACTION_VERIFY_AND_USE = 1,
};
/* State of a firmware update */
enum rkp_fw_state {
    RKP_FW_STATE_IDLE = 0,
    RKP_FW_STATE_ERASING = 1,
    RKP_FW_STATE_RECEIVING = 2,
    RKP_FW_STATE_VERIFYING = 3,
    RKP_FW_STATE_READY = 4,
    RKP_FW_STATE_FAILED = 5,
};
/* Why an update failed */
enum rkp_fw_error {
    RKP_FW_ERROR_NONE = 0,
    RKP_FW_ERROR_WRONG_TARGET = 1,
    RKP_FW_ERROR_TOO_LARGE = 2,
    RKP_FW_ERROR_FLASH = 3,
    RKP_FW_ERROR_OFFSET = 4,
    RKP_FW_ERROR_HASH = 5,
    RKP_FW_ERROR_SIGNATURE = 6,
    RKP_FW_ERROR_TIMEOUT = 7,
    RKP_FW_ERROR_OLDER = 8,
};
/* Action in SERVICE_HOLD */
enum rkp_hold_action {
    RKP_HOLD_ACTION_END = 0,
    RKP_HOLD_ACTION_START = 1,
};
/* Mode in RESET */
enum rkp_reset_mode {
    RKP_RESET_MODE_NORMAL = 1,
    RKP_RESET_MODE_BOOT_LOADER = 2,
    RKP_RESET_MODE_FACTORY_PARAMETERS = 3,
};
/* Action in EVENT_LOG_REQ */
enum rkp_log_action {
    RKP_LOG_ACTION_READ = 0,
    RKP_LOG_ACTION_CLEAR = 1,
};
/* State of the time base of RK-NAV */
enum rkp_time_state {
    RKP_TIME_STATE_FREE_RUN = 0,
    RKP_TIME_STATE_ACQUIRING = 1,
    RKP_TIME_STATE_LOCKED = 2,
    RKP_TIME_STATE_HOLDOVER = 3,
};
/* GNSS position type */
enum rkp_fix {
    RKP_FIX_NO_FIX = 0,
    RKP_FIX_FIX_2D = 1,
    RKP_FIX_SINGLE = 2,
    RKP_FIX_DGNSS = 3,
    RKP_FIX_SBAS = 4,
    RKP_FIX_RTK_FLOAT = 5,
    RKP_FIX_RTK_FIXED = 6,
};
/* Heading solution */
enum rkp_heading_mode {
    RKP_HEADING_MODE_NO_HEADING = 0,
    RKP_HEADING_MODE_FLOAT = 1,
    RKP_HEADING_MODE_FIXED = 2,
};
/* State of the power sequence */
enum rkp_power_state {
    RKP_POWER_STATE_OFF = 0,
    RKP_POWER_STATE_STANDBY = 1,
    RKP_POWER_STATE_STARTING = 2,
    RKP_POWER_STATE_RUNNING = 3,
    RKP_POWER_STATE_STOPPING = 4,
    RKP_POWER_STATE_FAULT = 5,
    RKP_POWER_STATE_SERVICE_HOLD = 6,
};
/* Why the power state changed last */
enum rkp_power_reason {
    RKP_POWER_REASON_NONE = 0,
    RKP_POWER_REASON_BATTERY_CONNECTED = 1,
    RKP_POWER_REASON_PWR_EN_HIGH = 2,
    RKP_POWER_REASON_IGNITION_ON = 3,
    RKP_POWER_REASON_PWR_EN_LOW = 4,
    RKP_POWER_REASON_IGNITION_OFF = 5,
    RKP_POWER_REASON_BATTERY_LOW = 6,
    RKP_POWER_REASON_HOST_REQUEST = 7,
    RKP_POWER_REASON_OVER_TEMPERATURE = 8,
    RKP_POWER_REASON_FANS_STOPPED = 9,
    RKP_POWER_REASON_BUS_FAULT = 10,
    RKP_POWER_REASON_OVER_VOLTAGE = 11,
    RKP_POWER_REASON_CARRIER_FAULT = 12,
    RKP_POWER_REASON_HOST_SILENT = 13,
    RKP_POWER_REASON_SEQUENCE_TIMEOUT = 14,
    RKP_POWER_REASON_SERVICE_HOLD = 15,
};
/* Switched outputs of RK-PWR */
enum rkp_channel {
    RKP_CHANNEL_LIDAR_A = 0,
    RKP_CHANNEL_LIDAR_B = 1,
    RKP_CHANNEL_LIDAR_C = 2,
    RKP_CHANNEL_RADAR_0 = 3,
    RKP_CHANNEL_RADAR_1 = 4,
    RKP_CHANNEL_RADAR_2 = 5,
    RKP_CHANNEL_RADAR_3 = 6,
    RKP_CHANNEL_RADAR_4 = 7,
    RKP_CHANNEL_CAMERA_A = 8,
    RKP_CHANNEL_CAMERA_B = 9,
    RKP_CHANNEL_CARRIER = 10,
    RKP_CHANNEL_FAN_0 = 11,
    RKP_CHANNEL_FAN_1 = 12,
};
/* State of one output */
enum rkp_channel_status {
    RKP_CHANNEL_STATUS_OFF = 0,
    RKP_CHANNEL_STATUS_ON = 1,
    RKP_CHANNEL_STATUS_TRIPPED = 2,
    RKP_CHANNEL_STATUS_RETRY = 3,
    RKP_CHANNEL_STATUS_LOCKED_OFF = 4,
    RKP_CHANNEL_STATUS_NOT_FITTED = 5,
};
/* Action in CHANNEL_SET */
enum rkp_channel_action {
    RKP_CHANNEL_ACTION_OFF = 0,
    RKP_CHANNEL_ACTION_ON = 1,
    RKP_CHANNEL_ACTION_CLEAR_TRIP = 2,
};
/* What RK-PWR asks of the module */
enum rkp_limit_request {
    RKP_LIMIT_REQUEST_NORMAL = 0,
    RKP_LIMIT_REQUEST_REDUCE = 1,
    RKP_LIMIT_REQUEST_SHUT_DOWN = 2,
};
/* State of the software on the module */
enum rkp_host_state {
    RKP_HOST_STATE_STARTING = 0,
    RKP_HOST_STATE_READY = 1,
    RKP_HOST_STATE_RECORDING = 2,
    RKP_HOST_STATE_STOPPING = 3,
};
/* Fitted module */
enum rkp_module_type {
    RKP_MODULE_TYPE_UNKNOWN = 0,
    RKP_MODULE_TYPE_T4000 = 1,
    RKP_MODULE_TYPE_T5000 = 2,
};
/* Action in SHUTDOWN */
enum rkp_shutdown_action {
    RKP_SHUTDOWN_ACTION_POWER_OFF = 1,
    RKP_SHUTDOWN_ACTION_POWER_CYCLE = 2,
    RKP_SHUTDOWN_ACTION_CANCEL = 3,
};
/* Codes in EVENT. A fault bit n of the board gives 0x0100 + n when it starts and 0x0200 + n when it ends. SERVICE_MODE has the value 1 when it opens and 0 when it closes. SERVICE_HOLD has 1 when it was asked for, 2 when it begins and 0 when it ends */
enum rkp_event {
    RKP_EVENT_START = 1,
    RKP_EVENT_CRASH = 2,
    RKP_EVENT_WATCHDOG = 3,
    RKP_EVENT_PARAMETER_STORED = 4,
    RKP_EVENT_UPDATE = 5,
    RKP_EVENT_LOG_CLEARED = 6,
    RKP_EVENT_SERVICE_MODE = 7,
    RKP_EVENT_CLOCK_FALLBACK = 8,
    RKP_EVENT_STATE = 16,
    RKP_EVENT_CARRIER_RESTART = 17,
    RKP_EVENT_CHANNEL_TRIP = 18,
    RKP_EVENT_CHANNEL_SET = 19,
    RKP_EVENT_STOP_PRESSED = 20,
    RKP_EVENT_STOP_RELEASED = 21,
    RKP_EVENT_SHUTDOWN_REQUEST = 22,
    RKP_EVENT_SERVICE_HOLD = 23,
    RKP_EVENT_TIME_STATE = 32,
    RKP_EVENT_PPS_REJECTED = 33,
    RKP_EVENT_GNSS_RESET = 34,
    RKP_EVENT_TIME_STEP = 35,
    RKP_EVENT_FAULT_SET = 256,
    RKP_EVENT_FAULT_CLEARED = 512,
};

/* Bits of PWR_STATE.inputs. MOTION_PERMITTED is the contact on J14: it is closed while SUP_OK is high and the stop loop is closed. LOOP_SEEN is 1 when the loop was closed at least once since the battery was connected. LOOP_SEEN 0 can mean that no stop switch is fitted, or that it has been pressed since then. Look at the switch */
#define RKP_POWER_INPUTS_PWR_EN (UINT32_C(1) << 0)
#define RKP_POWER_INPUTS_IGNITION (UINT32_C(1) << 1)
#define RKP_POWER_INPUTS_LOOP_CLOSED (UINT32_C(1) << 2)
#define RKP_POWER_INPUTS_MOTION_PERMITTED (UINT32_C(1) << 3)
#define RKP_POWER_INPUTS_CABIN_UNIT (UINT32_C(1) << 4)
#define RKP_POWER_INPUTS_HOST_ALIVE (UINT32_C(1) << 5)
#define RKP_POWER_INPUTS_LOOP_SEEN (UINT32_C(1) << 6)
#define RKP_POWER_INPUTS_IGNITION_SEEN (UINT32_C(1) << 7)
#define RKP_POWER_INPUTS_FE_PG (UINT32_C(1) << 8)
#define RKP_POWER_INPUTS_PG_A (UINT32_C(1) << 9)
#define RKP_POWER_INPUTS_PG_B (UINT32_C(1) << 10)
#define RKP_POWER_INPUTS_PG_12V (UINT32_C(1) << 11)
#define RKP_POWER_INPUTS_CAR_PG (UINT32_C(1) << 12)
#define RKP_POWER_INPUTS_OVP (UINT32_C(1) << 13)
#define RKP_POWER_INPUTS_FRONT_END_FAULT (UINT32_C(1) << 14)
#define RKP_POWER_INPUTS_SERVICE_MODE (UINT32_C(1) << 15)
/* Fault bits of RK-PWR */
#define RKP_POWER_FAULTS_BATTERY_LOW (UINT32_C(1) << 0)
#define RKP_POWER_FAULTS_BATTERY_HIGH (UINT32_C(1) << 1)
#define RKP_POWER_FAULTS_BATTERY_CURRENT (UINT32_C(1) << 2)
#define RKP_POWER_FAULTS_FRONT_END (UINT32_C(1) << 3)
#define RKP_POWER_FAULTS_BUS_LOW (UINT32_C(1) << 4)
#define RKP_POWER_FAULTS_BUS_HIGH (UINT32_C(1) << 5)
#define RKP_POWER_FAULTS_PHASE_SHARING (UINT32_C(1) << 6)
#define RKP_POWER_FAULTS_PHASE_A (UINT32_C(1) << 7)
#define RKP_POWER_FAULTS_PHASE_B (UINT32_C(1) << 8)
#define RKP_POWER_FAULTS_CAMERA_BUS (UINT32_C(1) << 9)
#define RKP_POWER_FAULTS_CARRIER_CURRENT (UINT32_C(1) << 10)
#define RKP_POWER_FAULTS_CARRIER_PG (UINT32_C(1) << 11)
#define RKP_POWER_FAULTS_CARRIER_NO_LOAD (UINT32_C(1) << 12)
#define RKP_POWER_FAULTS_HOST_SILENT (UINT32_C(1) << 13)
#define RKP_POWER_FAULTS_CARRIER_LOCKED (UINT32_C(1) << 14)
#define RKP_POWER_FAULTS_CHANNEL_TRIP (UINT32_C(1) << 15)
#define RKP_POWER_FAULTS_STANDBY_5V (UINT32_C(1) << 16)
#define RKP_POWER_FAULTS_FAN_0 (UINT32_C(1) << 17)
#define RKP_POWER_FAULTS_FAN_1 (UINT32_C(1) << 18)
#define RKP_POWER_FAULTS_HOT (UINT32_C(1) << 19)
#define RKP_POWER_FAULTS_TOO_HOT (UINT32_C(1) << 20)
#define RKP_POWER_FAULTS_THERMISTOR (UINT32_C(1) << 21)
#define RKP_POWER_FAULTS_EXPANDER (UINT32_C(1) << 22)
#define RKP_POWER_FAULTS_ADC (UINT32_C(1) << 23)
#define RKP_POWER_FAULTS_CLOCK (UINT32_C(1) << 24)
#define RKP_POWER_FAULTS_SETTINGS (UINT32_C(1) << 25)
#define RKP_POWER_FAULTS_EVENT_LOG (UINT32_C(1) << 26)
#define RKP_POWER_FAULTS_CAN_BUS (UINT32_C(1) << 27)
#define RKP_POWER_FAULTS_SEQUENCE (UINT32_C(1) << 28)
#define RKP_POWER_FAULTS_LOOP (UINT32_C(1) << 29)
#define RKP_POWER_FAULTS_FLASH (UINT32_C(1) << 30)
#define RKP_POWER_FAULTS_SELF_TEST (UINT32_C(1) << 31)
/* Fault bits of RK-NAV. PPS_MISSING also comes when there are pulses but none that can be used. PPS_JITTER also comes when the crystal is more than 50 ppm off. PPS_NOISE comes when so many other edges are on the wire of the pulse that the board has stopped to listen for up to a second. It stays for 10 s */
#define RKP_NAV_FAULTS_INPUT_VOLTAGE (UINT32_C(1) << 0)
#define RKP_NAV_FAULTS_RAIL_3V3A (UINT32_C(1) << 1)
#define RKP_NAV_FAULTS_GNSS_SILENT (UINT32_C(1) << 2)
#define RKP_NAV_FAULTS_GNSS_CONFIG (UINT32_C(1) << 3)
#define RKP_NAV_FAULTS_GNSS_ERROR (UINT32_C(1) << 4)
#define RKP_NAV_FAULTS_PPS_MISSING (UINT32_C(1) << 5)
#define RKP_NAV_FAULTS_PPS_JITTER (UINT32_C(1) << 6)
#define RKP_NAV_FAULTS_HOLDOVER_EXPIRED (UINT32_C(1) << 7)
#define RKP_NAV_FAULTS_IMU_SILENT (UINT32_C(1) << 8)
#define RKP_NAV_FAULTS_IMU_ID (UINT32_C(1) << 9)
#define RKP_NAV_FAULTS_IMU_RANGE (UINT32_C(1) << 10)
#define RKP_NAV_FAULTS_HOT (UINT32_C(1) << 11)
#define RKP_NAV_FAULTS_TEMP_SENSOR (UINT32_C(1) << 12)
#define RKP_NAV_FAULTS_ANTENNA_MAIN (UINT32_C(1) << 13)
#define RKP_NAV_FAULTS_ANTENNA_HEADING (UINT32_C(1) << 14)
#define RKP_NAV_FAULTS_INTERFERENCE (UINT32_C(1) << 15)
#define RKP_NAV_FAULTS_SPOOFING (UINT32_C(1) << 16)
#define RKP_NAV_FAULTS_HOST_SILENT (UINT32_C(1) << 17)
#define RKP_NAV_FAULTS_TRIGGER_LATE (UINT32_C(1) << 18)
#define RKP_NAV_FAULTS_PPS_NOISE (UINT32_C(1) << 19)
#define RKP_NAV_FAULTS_CLOCK (UINT32_C(1) << 24)
#define RKP_NAV_FAULTS_SETTINGS (UINT32_C(1) << 25)
#define RKP_NAV_FAULTS_EVENT_LOG (UINT32_C(1) << 26)
#define RKP_NAV_FAULTS_FLASH (UINT32_C(1) << 30)
#define RKP_NAV_FAULTS_SELF_TEST (UINT32_C(1) << 31)
/* Bits of PWR_THERMAL.flags */
#define RKP_THERMAL_FLAGS_SENSOR_A_BAD (UINT32_C(1) << 0)
#define RKP_THERMAL_FLAGS_SENSOR_B_BAD (UINT32_C(1) << 1)
#define RKP_THERMAL_FLAGS_SENSOR_FE_BAD (UINT32_C(1) << 2)
#define RKP_THERMAL_FLAGS_FAN_0_STOPPED (UINT32_C(1) << 3)
#define RKP_THERMAL_FLAGS_FAN_1_STOPPED (UINT32_C(1) << 4)
#define RKP_THERMAL_FLAGS_FANS_FULL (UINT32_C(1) << 5)
#define RKP_THERMAL_FLAGS_HOST_TEMPERATURE_USED (UINT32_C(1) << 6)
/* Bits of HOST_STATE.flags */
#define RKP_HOST_FLAGS_TIME_LOCKED (UINT32_C(1) << 0)
#define RKP_HOST_FLAGS_HOST_FAULT (UINT32_C(1) << 1)
#define RKP_HOST_FLAGS_PERMIT_MOTION (UINT32_C(1) << 2)
#define RKP_HOST_FLAGS_UPDATE_RUNNING (UINT32_C(1) << 3)
/* Bits of EVENT.flags */
#define RKP_EVENT_FLAGS_REPLAY (UINT32_C(1) << 0)
#define RKP_EVENT_FLAGS_TIME_IS_TAI (UINT32_C(1) << 1)
/* Bits of GNSS_PVT.flags */
#define RKP_PVT_FLAGS_VELOCITY_VALID (UINT32_C(1) << 0)
#define RKP_PVT_FLAGS_COVARIANCE_VALID (UINT32_C(1) << 1)
#define RKP_PVT_FLAGS_CORRECTIONS_USED (UINT32_C(1) << 2)
#define RKP_PVT_FLAGS_TIME_VALID (UINT32_C(1) << 3)
#define RKP_PVT_FLAGS_HEIGHT_VALID (UINT32_C(1) << 4)
/* Bits of CAM_TRIG.flags */
#define RKP_TRIG_FLAGS_EVENT_TIME_VALID (UINT32_C(1) << 0)
#define RKP_TRIG_FLAGS_LATE (UINT32_C(1) << 1)
#define RKP_TRIG_FLAGS_HOLDOVER (UINT32_C(1) << 2)
#define RKP_TRIG_FLAGS_EDGE_SKIPPED (UINT32_C(1) << 3)
/* Bits of TIME_STATUS.flags */
#define RKP_TIME_FLAGS_OWN_PPS_ON_CABLE (UINT32_C(1) << 0)
#define RKP_TIME_FLAGS_LEAP_KNOWN (UINT32_C(1) << 1)
#define RKP_TIME_FLAGS_EVENT_CHECK_VALID (UINT32_C(1) << 2)
/* Bits of NAV_HEALTH.status */
#define RKP_NAV_STATUS_RAIL_3V3A_GOOD (UINT32_C(1) << 0)
#define RKP_NAV_STATUS_GNSS_CONFIGURED (UINT32_C(1) << 1)
#define RKP_NAV_STATUS_IMU_RUNNING (UINT32_C(1) << 2)
#define RKP_NAV_STATUS_TRIGGER_ON (UINT32_C(1) << 3)
#define RKP_NAV_STATUS_CORRECTIONS_FLOWING (UINT32_C(1) << 4)
#define RKP_NAV_STATUS_RAW_ON (UINT32_C(1) << 5)
#define RKP_NAV_STATUS_SERVICE_MODE (UINT32_C(1) << 6)
/* Bits of IMU.status */
#define RKP_IMU_STATUS_SAMPLE_LOST (UINT32_C(1) << 0)
#define RKP_IMU_STATUS_RANGE_ACCEL (UINT32_C(1) << 1)
#define RKP_IMU_STATUS_RANGE_GYRO (UINT32_C(1) << 2)
#define RKP_IMU_STATUS_BIAS_APPLIED (UINT32_C(1) << 3)

static inline void rkp_put_u8(uint8_t *p, uint8_t v) { p[0] = v; }
static inline void rkp_put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)(v >> 8);
}
static inline void rkp_put_u32(uint8_t *p, uint32_t v)
{
    for (unsigned i = 0; i < 4u; i++)
        p[i] = (uint8_t)((v >> (8u * i)) & 0xffu);
}
static inline void rkp_put_u64(uint8_t *p, uint64_t v)
{
    for (unsigned i = 0; i < 8u; i++)
        p[i] = (uint8_t)((v >> (8u * i)) & 0xffu);
}
static inline uint8_t rkp_get_u8(const uint8_t *p) { return p[0]; }
static inline uint16_t rkp_get_u16(const uint8_t *p) { return (uint16_t)((unsigned)p[0] | ((unsigned)p[1] << 8)); }
static inline uint32_t rkp_get_u32(const uint8_t *p)
{
    uint32_t v = 0;
    for (unsigned i = 0; i < 4u; i++)
        v |= (uint32_t)p[i] << (8u * i);
    return v;
}
static inline uint64_t rkp_get_u64(const uint8_t *p)
{
    uint64_t v = 0;
    for (unsigned i = 0; i < 8u; i++)
        v |= (uint64_t)p[i] << (8u * i);
    return v;
}
/* Signed and floating point values go through memcpy, so no conversion depends on the compiler. */
#define RKP_SCALAR(name, type, raw) \
    static inline void rkp_put_##name(uint8_t *p, type v) \
    { \
        uint##raw##_t u; \
        memcpy(&u, &v, sizeof u); \
        rkp_put_u##raw(p, u); \
    } \
    static inline type rkp_get_##name(const uint8_t *p) \
    { \
        uint##raw##_t u = rkp_get_u##raw(p); \
        type v; \
        memcpy(&v, &u, sizeof v); \
        return v; \
    }
RKP_SCALAR(i8, int8_t, 8)
RKP_SCALAR(i16, int16_t, 16)
RKP_SCALAR(i32, int32_t, 32)
RKP_SCALAR(i64, int64_t, 64)
RKP_SCALAR(f32, float, 32)
RKP_SCALAR(f64, double, 64)
#undef RKP_SCALAR

/* 0x01 INFO, up. The first 8 bytes and this message number stay the same in all protocol versions */
#define RKP_INFO_SIZE 32u
typedef struct {
    uint8_t board; /* enum board */
    uint8_t hw_rev; /* board revision as a letter, 65 is A */
    uint8_t reset_cause; /* enum reset_cause */
    uint8_t slot; /* enum slot */
    uint8_t fw_major;
    uint8_t fw_minor;
    uint16_t fw_patch;
    uint32_t build_id; /* first 8 hex digits of the source revision, 0 if unknown */
    uint8_t uid[12]; /* unique number of the microcontroller */
    uint32_t uptime_s; /* s */
    uint32_t schema; /* RKP_SCHEMA of the sender. A different value means another protocol.yaml */
} rkp_info_t;
static inline int rkp_info_encode(const rkp_info_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 32u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u8(p, m->board);
    p += 1;
    rkp_put_u8(p, m->hw_rev);
    p += 1;
    rkp_put_u8(p, m->reset_cause);
    p += 1;
    rkp_put_u8(p, m->slot);
    p += 1;
    rkp_put_u8(p, m->fw_major);
    p += 1;
    rkp_put_u8(p, m->fw_minor);
    p += 1;
    rkp_put_u16(p, m->fw_patch);
    p += 2;
    rkp_put_u32(p, m->build_id);
    p += 4;
    memcpy(p, m->uid, 12);
    p += 12;
    rkp_put_u32(p, m->uptime_s);
    p += 4;
    rkp_put_u32(p, m->schema);
    p += 4;
    (void)p;
    return (int)size;
}
static inline int rkp_info_decode(rkp_info_t *m, const uint8_t *buf, size_t len)
{
    if (len < 32u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->board = rkp_get_u8(p);
    p += 1;
    m->hw_rev = rkp_get_u8(p);
    p += 1;
    m->reset_cause = rkp_get_u8(p);
    p += 1;
    m->slot = rkp_get_u8(p);
    p += 1;
    m->fw_major = rkp_get_u8(p);
    p += 1;
    m->fw_minor = rkp_get_u8(p);
    p += 1;
    m->fw_patch = rkp_get_u16(p);
    p += 2;
    m->build_id = rkp_get_u32(p);
    p += 4;
    memcpy(m->uid, p, 12);
    p += 12;
    m->uptime_s = rkp_get_u32(p);
    p += 4;
    m->schema = rkp_get_u32(p);
    p += 4;
    (void)p;
    return RKP_OK;
}

/* 0x02 ACK, both.  */
#define RKP_ACK_SIZE 4u
typedef struct {
    uint8_t acked_type;
    uint8_t result; /* enum result */
    uint16_t acked_seq;
} rkp_ack_t;
static inline int rkp_ack_encode(const rkp_ack_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 4u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u8(p, m->acked_type);
    p += 1;
    rkp_put_u8(p, m->result);
    p += 1;
    rkp_put_u16(p, m->acked_seq);
    p += 2;
    (void)p;
    return (int)size;
}
static inline int rkp_ack_decode(rkp_ack_t *m, const uint8_t *buf, size_t len)
{
    if (len < 4u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->acked_type = rkp_get_u8(p);
    p += 1;
    m->result = rkp_get_u8(p);
    p += 1;
    m->acked_seq = rkp_get_u16(p);
    p += 2;
    (void)p;
    return RKP_OK;
}

/* 0x03 LOG, up.  */
#define RKP_LOG_SIZE 1u /* without the tail */
typedef struct {
    uint8_t level; /* enum level */
    uint16_t text_len;
    uint8_t text[239]; /* UTF-8, no closing zero */
} rkp_log_t;
static inline int rkp_log_encode(const rkp_log_t *m, uint8_t *buf, size_t cap)
{
    if (m->text_len > 239u)
        return RKP_ERR_LENGTH;
    const size_t size = 1u + (size_t)m->text_len;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u8(p, m->level);
    p += 1;
    memcpy(p, m->text, m->text_len);
    return (int)size;
}
static inline int rkp_log_decode(rkp_log_t *m, const uint8_t *buf, size_t len)
{
    if (len < 1u || len > 240u)
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->level = rkp_get_u8(p);
    p += 1;
    m->text_len = (uint16_t)(len - 1u);
    memset(m->text, 0, sizeof m->text);
    if (m->text_len > 0u)
        memcpy(m->text, p, m->text_len);
    return RKP_OK;
}

/* 0x04 TIME_REQ, down.  */
#define RKP_TIME_REQ_SIZE 8u
typedef struct {
    uint64_t t1; /* ns, host time TAI */
} rkp_time_req_t;
static inline int rkp_time_req_encode(const rkp_time_req_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 8u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u64(p, m->t1);
    p += 8;
    (void)p;
    return (int)size;
}
static inline int rkp_time_req_decode(rkp_time_req_t *m, const uint8_t *buf, size_t len)
{
    if (len < 8u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->t1 = rkp_get_u64(p);
    p += 8;
    (void)p;
    return RKP_OK;
}

/* 0x05 TIME_RESP, up.  */
#define RKP_TIME_RESP_SIZE 24u
typedef struct {
    uint64_t t1; /* ns, copied from TIME_REQ */
    uint64_t t2; /* ns, board time when the closing zero arrived */
    uint64_t t3; /* ns, board time when the answer left */
} rkp_time_resp_t;
static inline int rkp_time_resp_encode(const rkp_time_resp_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 24u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u64(p, m->t1);
    p += 8;
    rkp_put_u64(p, m->t2);
    p += 8;
    rkp_put_u64(p, m->t3);
    p += 8;
    (void)p;
    return (int)size;
}
static inline int rkp_time_resp_decode(rkp_time_resp_t *m, const uint8_t *buf, size_t len)
{
    if (len < 24u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->t1 = rkp_get_u64(p);
    p += 8;
    m->t2 = rkp_get_u64(p);
    p += 8;
    m->t3 = rkp_get_u64(p);
    p += 8;
    (void)p;
    return RKP_OK;
}

/* 0x06 GET, down. The board sends the wanted message once. A message or parameter it does not have gives ACK with UNKNOWN */
#define RKP_GET_SIZE 4u
typedef struct {
    uint8_t type; /* message to send once */
    uint8_t reserved;
    uint16_t param_id; /* for PARAM_VALUE, else 0 */
} rkp_get_t;
static inline int rkp_get_encode(const rkp_get_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 4u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u8(p, m->type);
    p += 1;
    rkp_put_u8(p, m->reserved);
    p += 1;
    rkp_put_u16(p, m->param_id);
    p += 2;
    (void)p;
    return (int)size;
}
static inline int rkp_get_decode(rkp_get_t *m, const uint8_t *buf, size_t len)
{
    if (len < 4u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->type = rkp_get_u8(p);
    p += 1;
    m->reserved = rkp_get_u8(p);
    p += 1;
    m->param_id = rkp_get_u16(p);
    p += 2;
    (void)p;
    return RKP_OK;
}

/* 0x07 PARAM_SET, down. To save the flash, the board stores 8 times at once and then once per minute. Else it answers BUSY to store 1 and leaves the value as it was. Try again later with a new seq */
#define RKP_PARAM_SET_SIZE 8u
typedef struct {
    uint16_t param_id; /* table of parameters */
    uint8_t value_type; /* enum value_type */
    uint8_t store; /* 1 also writes the flash */
    uint32_t value; /* the 4 bytes of the value */
} rkp_param_set_t;
static inline int rkp_param_set_encode(const rkp_param_set_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 8u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u16(p, m->param_id);
    p += 2;
    rkp_put_u8(p, m->value_type);
    p += 1;
    rkp_put_u8(p, m->store);
    p += 1;
    rkp_put_u32(p, m->value);
    p += 4;
    (void)p;
    return (int)size;
}
static inline int rkp_param_set_decode(rkp_param_set_t *m, const uint8_t *buf, size_t len)
{
    if (len < 8u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->param_id = rkp_get_u16(p);
    p += 2;
    m->value_type = rkp_get_u8(p);
    p += 1;
    m->store = rkp_get_u8(p);
    p += 1;
    m->value = rkp_get_u32(p);
    p += 4;
    (void)p;
    return RKP_OK;
}

/* 0x08 PARAM_VALUE, up.  */
#define RKP_PARAM_VALUE_SIZE 8u
typedef struct {
    uint16_t param_id;
    uint8_t value_type; /* enum value_type */
    uint8_t stored; /* 1 if the value in flash is the same */
    uint32_t value;
} rkp_param_value_t;
static inline int rkp_param_value_encode(const rkp_param_value_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 8u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u16(p, m->param_id);
    p += 2;
    rkp_put_u8(p, m->value_type);
    p += 1;
    rkp_put_u8(p, m->stored);
    p += 1;
    rkp_put_u32(p, m->value);
    p += 4;
    (void)p;
    return (int)size;
}
static inline int rkp_param_value_decode(rkp_param_value_t *m, const uint8_t *buf, size_t len)
{
    if (len < 8u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->param_id = rkp_get_u16(p);
    p += 2;
    m->value_type = rkp_get_u8(p);
    p += 1;
    m->stored = rkp_get_u8(p);
    p += 1;
    m->value = rkp_get_u32(p);
    p += 4;
    (void)p;
    return RKP_OK;
}

/* 0x09 FW_BEGIN, down. The board erases the download slot and reports with FW_STATUS. An image with a lower version than the running one ends with the error OLDER, unless service mode is on for the same link when this message comes. An equal version is taken */
#define RKP_FW_BEGIN_SIZE 104u
typedef struct {
    uint8_t target; /* enum board. The board refuses an image for another board */
    uint8_t reserved[3];
    uint32_t image_size; /* byte */
    uint8_t sha256[32]; /* over the image */
    uint8_t signature[64]; /* Ed25519 over the image hash. Checked by the boot loader */
} rkp_fw_begin_t;
static inline int rkp_fw_begin_encode(const rkp_fw_begin_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 104u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u8(p, m->target);
    p += 1;
    memcpy(p, m->reserved, 3);
    p += 3;
    rkp_put_u32(p, m->image_size);
    p += 4;
    memcpy(p, m->sha256, 32);
    p += 32;
    memcpy(p, m->signature, 64);
    p += 64;
    (void)p;
    return (int)size;
}
static inline int rkp_fw_begin_decode(rkp_fw_begin_t *m, const uint8_t *buf, size_t len)
{
    if (len < 104u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->target = rkp_get_u8(p);
    p += 1;
    memcpy(m->reserved, p, 3);
    p += 3;
    m->image_size = rkp_get_u32(p);
    p += 4;
    memcpy(m->sha256, p, 32);
    p += 32;
    memcpy(m->signature, p, 64);
    p += 64;
    (void)p;
    return RKP_OK;
}

/* 0x0a FW_DATA, down.  */
#define RKP_FW_DATA_SIZE 4u /* without the tail */
typedef struct {
    uint32_t offset; /* byte, must be next_offset of FW_STATUS, a multiple of 8 */
    uint16_t data_len;
    uint8_t data[232]; /* multiple of 8 bytes, except the last piece */
} rkp_fw_data_t;
static inline int rkp_fw_data_encode(const rkp_fw_data_t *m, uint8_t *buf, size_t cap)
{
    if (m->data_len > 232u)
        return RKP_ERR_LENGTH;
    const size_t size = 4u + (size_t)m->data_len;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u32(p, m->offset);
    p += 4;
    memcpy(p, m->data, m->data_len);
    return (int)size;
}
static inline int rkp_fw_data_decode(rkp_fw_data_t *m, const uint8_t *buf, size_t len)
{
    if (len < 4u || len > 236u)
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->offset = rkp_get_u32(p);
    p += 4;
    m->data_len = (uint16_t)(len - 4u);
    memset(m->data, 0, sizeof m->data);
    if (m->data_len > 0u)
        memcpy(m->data, p, m->data_len);
    return RKP_OK;
}

/* 0x0b FW_END, down.  */
#define RKP_FW_END_SIZE 1u
typedef struct {
    uint8_t action; /* enum fw_action */
} rkp_fw_end_t;
static inline int rkp_fw_end_encode(const rkp_fw_end_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 1u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u8(p, m->action);
    p += 1;
    (void)p;
    return (int)size;
}
static inline int rkp_fw_end_decode(rkp_fw_end_t *m, const uint8_t *buf, size_t len)
{
    if (len < 1u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->action = rkp_get_u8(p);
    p += 1;
    (void)p;
    return RKP_OK;
}

/* 0x0c RESET, down. RK-PWR refuses with NOT_NOW while the carrier is on, except for an update that keeps the outputs */
#define RKP_RESET_SIZE 1u
typedef struct {
    uint8_t mode; /* enum reset_mode */
} rkp_reset_t;
static inline int rkp_reset_encode(const rkp_reset_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 1u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u8(p, m->mode);
    p += 1;
    (void)p;
    return (int)size;
}
static inline int rkp_reset_decode(rkp_reset_t *m, const uint8_t *buf, size_t len)
{
    if (len < 1u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->mode = rkp_get_u8(p);
    p += 1;
    (void)p;
    return RKP_OK;
}

/* 0x0d HEARTBEAT, up. The board lives. A host that misses three of them treats the board as lost */
#define RKP_HEARTBEAT_SIZE 28u
typedef struct {
    uint32_t uptime_ms; /* ms, wraps after 49.7 days */
    uint32_t faults; /* bits power_faults or nav_faults */
    uint32_t rx_frames; /* good frames received */
    uint32_t rx_damaged; /* frames with a COBS, length or CRC error */
    uint32_t tx_dropped; /* frames not sent because the buffer was full */
    uint16_t rx_lost; /* gaps in the sequence number */
    uint16_t rx_version; /* frames with another protocol version */
    uint8_t cpu_load; /* % */
    uint8_t reserved;
    uint16_t stack_free; /* byte, never used part of the stack */
} rkp_heartbeat_t;
static inline int rkp_heartbeat_encode(const rkp_heartbeat_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 28u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u32(p, m->uptime_ms);
    p += 4;
    rkp_put_u32(p, m->faults);
    p += 4;
    rkp_put_u32(p, m->rx_frames);
    p += 4;
    rkp_put_u32(p, m->rx_damaged);
    p += 4;
    rkp_put_u32(p, m->tx_dropped);
    p += 4;
    rkp_put_u16(p, m->rx_lost);
    p += 2;
    rkp_put_u16(p, m->rx_version);
    p += 2;
    rkp_put_u8(p, m->cpu_load);
    p += 1;
    rkp_put_u8(p, m->reserved);
    p += 1;
    rkp_put_u16(p, m->stack_free);
    p += 2;
    (void)p;
    return (int)size;
}
static inline int rkp_heartbeat_decode(rkp_heartbeat_t *m, const uint8_t *buf, size_t len)
{
    if (len < 28u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->uptime_ms = rkp_get_u32(p);
    p += 4;
    m->faults = rkp_get_u32(p);
    p += 4;
    m->rx_frames = rkp_get_u32(p);
    p += 4;
    m->rx_damaged = rkp_get_u32(p);
    p += 4;
    m->tx_dropped = rkp_get_u32(p);
    p += 4;
    m->rx_lost = rkp_get_u16(p);
    p += 2;
    m->rx_version = rkp_get_u16(p);
    p += 2;
    m->cpu_load = rkp_get_u8(p);
    p += 1;
    m->reserved = rkp_get_u8(p);
    p += 1;
    m->stack_free = rkp_get_u16(p);
    p += 2;
    (void)p;
    return RKP_OK;
}

/* 0x0e FW_STATUS, up.  */
#define RKP_FW_STATUS_SIZE 12u
typedef struct {
    uint8_t state; /* enum fw_state */
    uint8_t error; /* enum fw_error */
    uint16_t reserved;
    uint32_t next_offset; /* byte, the host continues here after a break */
    uint32_t image_size; /* byte */
} rkp_fw_status_t;
static inline int rkp_fw_status_encode(const rkp_fw_status_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 12u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u8(p, m->state);
    p += 1;
    rkp_put_u8(p, m->error);
    p += 1;
    rkp_put_u16(p, m->reserved);
    p += 2;
    rkp_put_u32(p, m->next_offset);
    p += 4;
    rkp_put_u32(p, m->image_size);
    p += 4;
    (void)p;
    return (int)size;
}
static inline int rkp_fw_status_decode(rkp_fw_status_t *m, const uint8_t *buf, size_t len)
{
    if (len < 12u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->state = rkp_get_u8(p);
    p += 1;
    m->error = rkp_get_u8(p);
    p += 1;
    m->reserved = rkp_get_u16(p);
    p += 2;
    m->next_offset = rkp_get_u32(p);
    p += 4;
    m->image_size = rkp_get_u32(p);
    p += 4;
    (void)p;
    return RKP_OK;
}

/* 0x0f SERVICE, down. Service mode ends by itself. RK-PWR accepts it from the CAN bus only while the carrier is off and does not wait for its start. What the CAN bus has opened ends before the carrier gets power. While a service hold is on, RK-PWR also takes it with the carrier on. Every link has its own service mode: what the UART opens gives no right to the CAN bus, and the other way round */
#define RKP_SERVICE_SIZE 8u
typedef struct {
    uint8_t mode; /* 0 off, 1 on */
    uint8_t reserved;
    uint16_t timeout_s; /* s, 1 to 3600 */
    uint32_t key; /* 0x4B523153. Protects against accidents, not against people */
} rkp_service_t;
static inline int rkp_service_encode(const rkp_service_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 8u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u8(p, m->mode);
    p += 1;
    rkp_put_u8(p, m->reserved);
    p += 1;
    rkp_put_u16(p, m->timeout_s);
    p += 2;
    rkp_put_u32(p, m->key);
    p += 4;
    (void)p;
    return (int)size;
}
static inline int rkp_service_decode(rkp_service_t *m, const uint8_t *buf, size_t len)
{
    if (len < 8u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->mode = rkp_get_u8(p);
    p += 1;
    m->reserved = rkp_get_u8(p);
    p += 1;
    m->timeout_s = rkp_get_u16(p);
    p += 2;
    m->key = rkp_get_u32(p);
    p += 4;
    (void)p;
    return RKP_OK;
}

/* 0x10 IMU, up. The header time is the capture of the data ready edge. Axes of imu_link, x forward, y left, z up. At rest z reads about +9.81 */
#define RKP_IMU_SIZE 32u
typedef struct {
    float gyro[3]; /* rad/s */
    float accel[3]; /* m/s2 */
    int16_t temperature; /* 0.01 C, of the sensor */
    uint16_t status; /* bits imu_status */
    uint32_t sample; /* counts every data ready edge */
} rkp_imu_t;
static inline int rkp_imu_encode(const rkp_imu_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 32u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    for (size_t i = 0; i < 3; i++) {
        rkp_put_f32(p, m->gyro[i]);
        p += 4;
    }
    for (size_t i = 0; i < 3; i++) {
        rkp_put_f32(p, m->accel[i]);
        p += 4;
    }
    rkp_put_i16(p, m->temperature);
    p += 2;
    rkp_put_u16(p, m->status);
    p += 2;
    rkp_put_u32(p, m->sample);
    p += 4;
    (void)p;
    return (int)size;
}
static inline int rkp_imu_decode(rkp_imu_t *m, const uint8_t *buf, size_t len)
{
    if (len < 32u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    for (size_t i = 0; i < 3; i++) {
        m->gyro[i] = rkp_get_f32(p);
        p += 4;
    }
    for (size_t i = 0; i < 3; i++) {
        m->accel[i] = rkp_get_f32(p);
        p += 4;
    }
    m->temperature = rkp_get_i16(p);
    p += 2;
    m->status = rkp_get_u16(p);
    p += 2;
    m->sample = rkp_get_u32(p);
    p += 4;
    (void)p;
    return RKP_OK;
}

/* 0x11 GNSS_PVT, up. The header time is the time of the position */
#define RKP_GNSS_PVT_SIZE 88u
typedef struct {
    uint8_t fix; /* enum fix */
    uint8_t satellites;
    uint16_t flags; /* bits pvt_flags */
    double latitude; /* deg */
    double longitude; /* deg */
    int32_t height; /* mm, above the ellipsoid */
    float velocity[3]; /* m/s, east, north, up */
    float position_cov[6]; /* m2, ee, nn, uu, en, eu, nu */
    float velocity_cov[6]; /* m2/s2, same order */
    uint16_t correction_age; /* 0.01 s */
    uint16_t latency; /* ms, from the header time to sending */
} rkp_gnss_pvt_t;
static inline int rkp_gnss_pvt_encode(const rkp_gnss_pvt_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 88u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u8(p, m->fix);
    p += 1;
    rkp_put_u8(p, m->satellites);
    p += 1;
    rkp_put_u16(p, m->flags);
    p += 2;
    rkp_put_f64(p, m->latitude);
    p += 8;
    rkp_put_f64(p, m->longitude);
    p += 8;
    rkp_put_i32(p, m->height);
    p += 4;
    for (size_t i = 0; i < 3; i++) {
        rkp_put_f32(p, m->velocity[i]);
        p += 4;
    }
    for (size_t i = 0; i < 6; i++) {
        rkp_put_f32(p, m->position_cov[i]);
        p += 4;
    }
    for (size_t i = 0; i < 6; i++) {
        rkp_put_f32(p, m->velocity_cov[i]);
        p += 4;
    }
    rkp_put_u16(p, m->correction_age);
    p += 2;
    rkp_put_u16(p, m->latency);
    p += 2;
    (void)p;
    return (int)size;
}
static inline int rkp_gnss_pvt_decode(rkp_gnss_pvt_t *m, const uint8_t *buf, size_t len)
{
    if (len < 88u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->fix = rkp_get_u8(p);
    p += 1;
    m->satellites = rkp_get_u8(p);
    p += 1;
    m->flags = rkp_get_u16(p);
    p += 2;
    m->latitude = rkp_get_f64(p);
    p += 8;
    m->longitude = rkp_get_f64(p);
    p += 8;
    m->height = rkp_get_i32(p);
    p += 4;
    for (size_t i = 0; i < 3; i++) {
        m->velocity[i] = rkp_get_f32(p);
        p += 4;
    }
    for (size_t i = 0; i < 6; i++) {
        m->position_cov[i] = rkp_get_f32(p);
        p += 4;
    }
    for (size_t i = 0; i < 6; i++) {
        m->velocity_cov[i] = rkp_get_f32(p);
        p += 4;
    }
    m->correction_age = rkp_get_u16(p);
    p += 2;
    m->latency = rkp_get_u16(p);
    p += 2;
    (void)p;
    return RKP_OK;
}

/* 0x12 GNSS_HEADING, up.  */
#define RKP_GNSS_HEADING_SIZE 24u
typedef struct {
    uint8_t mode; /* enum heading_mode */
    uint8_t satellites;
    uint16_t flags; /* 0 */
    float heading; /* rad, clockwise from true north. ROS yaw is pi/2 minus this */
    float pitch; /* rad, nose up is positive. The antennas are in line with the vehicle, so there is no roll here */
    float heading_sd; /* rad, one sigma */
    float pitch_sd; /* rad, one sigma */
    float baseline; /* m, measured distance of the antennas, 0.236 m in the pod */
} rkp_gnss_heading_t;
static inline int rkp_gnss_heading_encode(const rkp_gnss_heading_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 24u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u8(p, m->mode);
    p += 1;
    rkp_put_u8(p, m->satellites);
    p += 1;
    rkp_put_u16(p, m->flags);
    p += 2;
    rkp_put_f32(p, m->heading);
    p += 4;
    rkp_put_f32(p, m->pitch);
    p += 4;
    rkp_put_f32(p, m->heading_sd);
    p += 4;
    rkp_put_f32(p, m->pitch_sd);
    p += 4;
    rkp_put_f32(p, m->baseline);
    p += 4;
    (void)p;
    return (int)size;
}
static inline int rkp_gnss_heading_decode(rkp_gnss_heading_t *m, const uint8_t *buf, size_t len)
{
    if (len < 24u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->mode = rkp_get_u8(p);
    p += 1;
    m->satellites = rkp_get_u8(p);
    p += 1;
    m->flags = rkp_get_u16(p);
    p += 2;
    m->heading = rkp_get_f32(p);
    p += 4;
    m->pitch = rkp_get_f32(p);
    p += 4;
    m->heading_sd = rkp_get_f32(p);
    p += 4;
    m->pitch_sd = rkp_get_f32(p);
    p += 4;
    m->baseline = rkp_get_f32(p);
    p += 4;
    (void)p;
    return RKP_OK;
}

/* 0x13 TIME_STATUS, up. The header time is the PPS edge */
#define RKP_TIME_STATUS_SIZE 24u
typedef struct {
    uint8_t state; /* enum time_state */
    uint8_t flags; /* bits time_flags */
    int8_t tai_minus_utc; /* s */
    int8_t leap_pending; /* s, +1 or -1 at the end of the UTC day */
    uint32_t pps_count;
    float pps_error; /* ns, last PPS against the filtered time base */
    float oscillator_offset; /* ppb */
    uint32_t holdover_s; /* s */
    int32_t phase_error; /* ns, EVENTB stamp of the receiver minus the plan */
} rkp_time_status_t;
static inline int rkp_time_status_encode(const rkp_time_status_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 24u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u8(p, m->state);
    p += 1;
    rkp_put_u8(p, m->flags);
    p += 1;
    rkp_put_i8(p, m->tai_minus_utc);
    p += 1;
    rkp_put_i8(p, m->leap_pending);
    p += 1;
    rkp_put_u32(p, m->pps_count);
    p += 4;
    rkp_put_f32(p, m->pps_error);
    p += 4;
    rkp_put_f32(p, m->oscillator_offset);
    p += 4;
    rkp_put_u32(p, m->holdover_s);
    p += 4;
    rkp_put_i32(p, m->phase_error);
    p += 4;
    (void)p;
    return (int)size;
}
static inline int rkp_time_status_decode(rkp_time_status_t *m, const uint8_t *buf, size_t len)
{
    if (len < 24u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->state = rkp_get_u8(p);
    p += 1;
    m->flags = rkp_get_u8(p);
    p += 1;
    m->tai_minus_utc = rkp_get_i8(p);
    p += 1;
    m->leap_pending = rkp_get_i8(p);
    p += 1;
    m->pps_count = rkp_get_u32(p);
    p += 4;
    m->pps_error = rkp_get_f32(p);
    p += 4;
    m->oscillator_offset = rkp_get_f32(p);
    p += 4;
    m->holdover_s = rkp_get_u32(p);
    p += 4;
    m->phase_error = rkp_get_i32(p);
    p += 4;
    (void)p;
    return RKP_OK;
}

/* 0x14 CAM_TRIG, up. The header time is the planned edge */
#define RKP_CAM_TRIG_SIZE 16u
typedef struct {
    uint32_t frame; /* counts every edge since the trigger was started */
    uint64_t event_time; /* ns, TAI, EVENTA stamp of the receiver, 0 if none */
    uint16_t width; /* us */
    uint16_t flags; /* bits trig_flags */
} rkp_cam_trig_t;
static inline int rkp_cam_trig_encode(const rkp_cam_trig_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 16u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u32(p, m->frame);
    p += 4;
    rkp_put_u64(p, m->event_time);
    p += 8;
    rkp_put_u16(p, m->width);
    p += 2;
    rkp_put_u16(p, m->flags);
    p += 2;
    (void)p;
    return (int)size;
}
static inline int rkp_cam_trig_decode(rkp_cam_trig_t *m, const uint8_t *buf, size_t len)
{
    if (len < 16u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->frame = rkp_get_u32(p);
    p += 4;
    m->event_time = rkp_get_u64(p);
    p += 8;
    m->width = rkp_get_u16(p);
    p += 2;
    m->flags = rkp_get_u16(p);
    p += 2;
    (void)p;
    return RKP_OK;
}

/* 0x15 NAV_HEALTH, up.  */
#define RKP_NAV_HEALTH_SIZE 26u
typedef struct {
    uint16_t input; /* mV, after fuse and diode */
    int16_t board_temperature; /* 0.01 C, TMP102 */
    int16_t imu_temperature; /* 0.01 C */
    int16_t chip_temperature; /* 0.01 C, microcontroller */
    uint8_t cn0_main; /* dBHz, mean */
    uint8_t cn0_heading; /* dBHz, mean */
    uint16_t rf_flags; /* bit 0 interference, bit 1 spoofing */
    uint16_t status; /* bits nav_status */
    uint32_t gnss_crc_errors; /* damaged blocks from the receiver */
    uint16_t pps_rejected;
    uint16_t gnss_resets;
    uint8_t receiver_cpu; /* % */
    uint8_t receiver_error;
    int16_t receiver_temperature; /* 0.01 C, 0x7fff if unknown */
} rkp_nav_health_t;
static inline int rkp_nav_health_encode(const rkp_nav_health_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 26u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u16(p, m->input);
    p += 2;
    rkp_put_i16(p, m->board_temperature);
    p += 2;
    rkp_put_i16(p, m->imu_temperature);
    p += 2;
    rkp_put_i16(p, m->chip_temperature);
    p += 2;
    rkp_put_u8(p, m->cn0_main);
    p += 1;
    rkp_put_u8(p, m->cn0_heading);
    p += 1;
    rkp_put_u16(p, m->rf_flags);
    p += 2;
    rkp_put_u16(p, m->status);
    p += 2;
    rkp_put_u32(p, m->gnss_crc_errors);
    p += 4;
    rkp_put_u16(p, m->pps_rejected);
    p += 2;
    rkp_put_u16(p, m->gnss_resets);
    p += 2;
    rkp_put_u8(p, m->receiver_cpu);
    p += 1;
    rkp_put_u8(p, m->receiver_error);
    p += 1;
    rkp_put_i16(p, m->receiver_temperature);
    p += 2;
    (void)p;
    return (int)size;
}
static inline int rkp_nav_health_decode(rkp_nav_health_t *m, const uint8_t *buf, size_t len)
{
    if (len < 26u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->input = rkp_get_u16(p);
    p += 2;
    m->board_temperature = rkp_get_i16(p);
    p += 2;
    m->imu_temperature = rkp_get_i16(p);
    p += 2;
    m->chip_temperature = rkp_get_i16(p);
    p += 2;
    m->cn0_main = rkp_get_u8(p);
    p += 1;
    m->cn0_heading = rkp_get_u8(p);
    p += 1;
    m->rf_flags = rkp_get_u16(p);
    p += 2;
    m->status = rkp_get_u16(p);
    p += 2;
    m->gnss_crc_errors = rkp_get_u32(p);
    p += 4;
    m->pps_rejected = rkp_get_u16(p);
    p += 2;
    m->gnss_resets = rkp_get_u16(p);
    p += 2;
    m->receiver_cpu = rkp_get_u8(p);
    p += 1;
    m->receiver_error = rkp_get_u8(p);
    p += 1;
    m->receiver_temperature = rkp_get_i16(p);
    p += 2;
    (void)p;
    return RKP_OK;
}

/* 0x16 GNSS_RAW, up. Unchanged receiver output in pieces */
#define RKP_GNSS_RAW_SIZE 0u /* without the tail */
typedef struct {
    uint16_t data_len;
    uint8_t data[240];
} rkp_gnss_raw_t;
static inline int rkp_gnss_raw_encode(const rkp_gnss_raw_t *m, uint8_t *buf, size_t cap)
{
    if (m->data_len > 240u)
        return RKP_ERR_LENGTH;
    const size_t size = 0u + (size_t)m->data_len;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    memcpy(p, m->data, m->data_len);
    return (int)size;
}
static inline int rkp_gnss_raw_decode(rkp_gnss_raw_t *m, const uint8_t *buf, size_t len)
{
    if (len > 240u)
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->data_len = (uint16_t)(len - 0u);
    memset(m->data, 0, sizeof m->data);
    if (m->data_len > 0u)
        memcpy(m->data, p, m->data_len);
    return RKP_OK;
}

/* 0x20 RTCM, down. Passed to the receiver */
#define RKP_RTCM_SIZE 0u /* without the tail */
typedef struct {
    uint16_t data_len;
    uint8_t data[240];
} rkp_rtcm_t;
static inline int rkp_rtcm_encode(const rkp_rtcm_t *m, uint8_t *buf, size_t cap)
{
    if (m->data_len > 240u)
        return RKP_ERR_LENGTH;
    const size_t size = 0u + (size_t)m->data_len;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    memcpy(p, m->data, m->data_len);
    return (int)size;
}
static inline int rkp_rtcm_decode(rkp_rtcm_t *m, const uint8_t *buf, size_t len)
{
    if (len > 240u)
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->data_len = (uint16_t)(len - 0u);
    memset(m->data, 0, sizeof m->data);
    if (m->data_len > 0u)
        memcpy(m->data, p, m->data_len);
    return RKP_OK;
}

/* 0x21 TRIG_SET, down.  */
#define RKP_TRIG_SET_SIZE 8u
typedef struct {
    uint8_t enable;
    uint8_t rate; /* Hz, 10, 15, 20 or 30 */
    uint16_t width; /* us, 100 to 5000 */
    int32_t phase; /* ns, after the PPS */
} rkp_trig_set_t;
static inline int rkp_trig_set_encode(const rkp_trig_set_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 8u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u8(p, m->enable);
    p += 1;
    rkp_put_u8(p, m->rate);
    p += 1;
    rkp_put_u16(p, m->width);
    p += 2;
    rkp_put_i32(p, m->phase);
    p += 4;
    (void)p;
    return (int)size;
}
static inline int rkp_trig_set_decode(rkp_trig_set_t *m, const uint8_t *buf, size_t len)
{
    if (len < 8u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->enable = rkp_get_u8(p);
    p += 1;
    m->rate = rkp_get_u8(p);
    p += 1;
    m->width = rkp_get_u16(p);
    p += 2;
    m->phase = rkp_get_i32(p);
    p += 4;
    (void)p;
    return RKP_OK;
}

/* 0x22 GNSS_TEXT, down. Command line for the receiver. Only in service mode */
#define RKP_GNSS_TEXT_SIZE 0u /* without the tail */
typedef struct {
    uint16_t text_len;
    uint8_t text[240];
} rkp_gnss_text_t;
static inline int rkp_gnss_text_encode(const rkp_gnss_text_t *m, uint8_t *buf, size_t cap)
{
    if (m->text_len > 240u)
        return RKP_ERR_LENGTH;
    const size_t size = 0u + (size_t)m->text_len;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    memcpy(p, m->text, m->text_len);
    return (int)size;
}
static inline int rkp_gnss_text_decode(rkp_gnss_text_t *m, const uint8_t *buf, size_t len)
{
    if (len > 240u)
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->text_len = (uint16_t)(len - 0u);
    memset(m->text, 0, sizeof m->text);
    if (m->text_len > 0u)
        memcpy(m->text, p, m->text_len);
    return RKP_OK;
}

/* 0x30 PWR_STATE, up. STOPPING with a running timer is the request to the module to shut down. SERVICE_HOLD: a service hold was asked for. With step 0 the kit is still off and the next start is a held one, with a higher step the bus is on and the carrier is held. The timer then runs to the end of the request or of the hold */
#define RKP_PWR_STATE_SIZE 16u
typedef struct {
    uint8_t state; /* enum power_state */
    uint8_t reason; /* enum power_reason */
    uint16_t inputs; /* bits power_inputs */
    uint32_t faults; /* bits power_faults, now */
    uint32_t faults_latched; /* since the start or the last FAULT_CLEAR */
    uint16_t timer; /* s, until the power goes off, 0xffff if no stop is planned. In SERVICE_HOLD until that ends */
    uint8_t step; /* step of the sequence, for service */
    uint8_t carrier_restarts; /* in a row */
} rkp_pwr_state_t;
static inline int rkp_pwr_state_encode(const rkp_pwr_state_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 16u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u8(p, m->state);
    p += 1;
    rkp_put_u8(p, m->reason);
    p += 1;
    rkp_put_u16(p, m->inputs);
    p += 2;
    rkp_put_u32(p, m->faults);
    p += 4;
    rkp_put_u32(p, m->faults_latched);
    p += 4;
    rkp_put_u16(p, m->timer);
    p += 2;
    rkp_put_u8(p, m->step);
    p += 1;
    rkp_put_u8(p, m->carrier_restarts);
    p += 1;
    (void)p;
    return (int)size;
}
static inline int rkp_pwr_state_decode(rkp_pwr_state_t *m, const uint8_t *buf, size_t len)
{
    if (len < 16u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->state = rkp_get_u8(p);
    p += 1;
    m->reason = rkp_get_u8(p);
    p += 1;
    m->inputs = rkp_get_u16(p);
    p += 2;
    m->faults = rkp_get_u32(p);
    p += 4;
    m->faults_latched = rkp_get_u32(p);
    p += 4;
    m->timer = rkp_get_u16(p);
    p += 2;
    m->step = rkp_get_u8(p);
    p += 1;
    m->carrier_restarts = rkp_get_u8(p);
    p += 1;
    (void)p;
    return RKP_OK;
}

/* 0x31 PWR_RAILS, up.  */
#define RKP_PWR_RAILS_SIZE 24u
typedef struct {
    uint16_t battery; /* 10 mV, J1 */
    uint16_t battery_current; /* mA, 65535 is 65.5 A or more */
    uint16_t input; /* 10 mV, after the surge stopper */
    uint16_t bus; /* mV, 23.5 V main bus */
    uint16_t phase_a; /* mA */
    uint16_t phase_b; /* mA */
    uint16_t camera_bus; /* mV, 12 V bus */
    uint16_t ignition; /* 10 mV, J11 pin 8 */
    uint16_t stop_loop; /* mV, J11 pin 6 */
    uint16_t vdda; /* mV, supply of the microcontroller */
    float energy; /* Wh, from the battery since the start */
} rkp_pwr_rails_t;
static inline int rkp_pwr_rails_encode(const rkp_pwr_rails_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 24u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u16(p, m->battery);
    p += 2;
    rkp_put_u16(p, m->battery_current);
    p += 2;
    rkp_put_u16(p, m->input);
    p += 2;
    rkp_put_u16(p, m->bus);
    p += 2;
    rkp_put_u16(p, m->phase_a);
    p += 2;
    rkp_put_u16(p, m->phase_b);
    p += 2;
    rkp_put_u16(p, m->camera_bus);
    p += 2;
    rkp_put_u16(p, m->ignition);
    p += 2;
    rkp_put_u16(p, m->stop_loop);
    p += 2;
    rkp_put_u16(p, m->vdda);
    p += 2;
    rkp_put_f32(p, m->energy);
    p += 4;
    (void)p;
    return (int)size;
}
static inline int rkp_pwr_rails_decode(rkp_pwr_rails_t *m, const uint8_t *buf, size_t len)
{
    if (len < 24u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->battery = rkp_get_u16(p);
    p += 2;
    m->battery_current = rkp_get_u16(p);
    p += 2;
    m->input = rkp_get_u16(p);
    p += 2;
    m->bus = rkp_get_u16(p);
    p += 2;
    m->phase_a = rkp_get_u16(p);
    p += 2;
    m->phase_b = rkp_get_u16(p);
    p += 2;
    m->camera_bus = rkp_get_u16(p);
    p += 2;
    m->ignition = rkp_get_u16(p);
    p += 2;
    m->stop_loop = rkp_get_u16(p);
    p += 2;
    m->vdda = rkp_get_u16(p);
    p += 2;
    m->energy = rkp_get_f32(p);
    p += 4;
    (void)p;
    return RKP_OK;
}

/* 0x32 PWR_CHANNELS, up.  */
#define RKP_PWR_CHANNELS_SIZE 40u
typedef struct {
    struct {
        uint16_t current; /* mA */
        uint8_t status; /* enum channel_status */
    } channel[13]; /* index is enum channel */
    uint8_t standby_5v; /* enum channel_status of the 5 V output on J11 */
} rkp_pwr_channels_t;
static inline int rkp_pwr_channels_encode(const rkp_pwr_channels_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 40u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    for (size_t i = 0; i < 13; i++) {
        rkp_put_u16(p, m->channel[i].current);
        p += 2;
        rkp_put_u8(p, m->channel[i].status);
        p += 1;
    }
    rkp_put_u8(p, m->standby_5v);
    p += 1;
    (void)p;
    return (int)size;
}
static inline int rkp_pwr_channels_decode(rkp_pwr_channels_t *m, const uint8_t *buf, size_t len)
{
    if (len < 40u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    for (size_t i = 0; i < 13; i++) {
        m->channel[i].current = rkp_get_u16(p);
        p += 2;
        m->channel[i].status = rkp_get_u8(p);
        p += 1;
    }
    m->standby_5v = rkp_get_u8(p);
    p += 1;
    (void)p;
    return RKP_OK;
}

/* 0x33 PWR_THERMAL, up.  */
#define RKP_PWR_THERMAL_SIZE 16u
typedef struct {
    int16_t phase_a; /* 0.01 C, 0x7fff if unknown, also below */
    int16_t phase_b; /* 0.01 C */
    int16_t front_end; /* 0.01 C */
    int16_t chip; /* 0.01 C, microcontroller */
    uint16_t fan_speed[2]; /* rpm */
    uint8_t fan_duty[2]; /* % */
    uint16_t flags; /* bits thermal_flags */
} rkp_pwr_thermal_t;
static inline int rkp_pwr_thermal_encode(const rkp_pwr_thermal_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 16u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_i16(p, m->phase_a);
    p += 2;
    rkp_put_i16(p, m->phase_b);
    p += 2;
    rkp_put_i16(p, m->front_end);
    p += 2;
    rkp_put_i16(p, m->chip);
    p += 2;
    for (size_t i = 0; i < 2; i++) {
        rkp_put_u16(p, m->fan_speed[i]);
        p += 2;
    }
    memcpy(p, m->fan_duty, 2);
    p += 2;
    rkp_put_u16(p, m->flags);
    p += 2;
    (void)p;
    return (int)size;
}
static inline int rkp_pwr_thermal_decode(rkp_pwr_thermal_t *m, const uint8_t *buf, size_t len)
{
    if (len < 16u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->phase_a = rkp_get_i16(p);
    p += 2;
    m->phase_b = rkp_get_i16(p);
    p += 2;
    m->front_end = rkp_get_i16(p);
    p += 2;
    m->chip = rkp_get_i16(p);
    p += 2;
    for (size_t i = 0; i < 2; i++) {
        m->fan_speed[i] = rkp_get_u16(p);
        p += 2;
    }
    memcpy(m->fan_duty, p, 2);
    p += 2;
    m->flags = rkp_get_u16(p);
    p += 2;
    (void)p;
    return RKP_OK;
}

/* 0x38 PWR_LIMIT, up. REDUCE comes when one fan stops or a converter is hot. SHUT_DOWN comes when both fans stop and the vehicle stands */
#define RKP_PWR_LIMIT_SIZE 4u
typedef struct {
    uint8_t request; /* enum limit_request */
    uint8_t reason; /* enum power_reason */
    uint16_t module_power; /* 0.1 W, 0xffff if there is no limit */
} rkp_pwr_limit_t;
static inline int rkp_pwr_limit_encode(const rkp_pwr_limit_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 4u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u8(p, m->request);
    p += 1;
    rkp_put_u8(p, m->reason);
    p += 1;
    rkp_put_u16(p, m->module_power);
    p += 2;
    (void)p;
    return (int)size;
}
static inline int rkp_pwr_limit_decode(rkp_pwr_limit_t *m, const uint8_t *buf, size_t len)
{
    if (len < 4u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->request = rkp_get_u8(p);
    p += 1;
    m->reason = rkp_get_u8(p);
    p += 1;
    m->module_power = rkp_get_u16(p);
    p += 2;
    (void)p;
    return RKP_OK;
}

/* 0x50 HOST_STATE, down. Heartbeat of the host, for both boards. RK-NAV uses only state and flags */
#define RKP_HOST_STATE_SIZE 12u
typedef struct {
    uint8_t state; /* enum host_state */
    uint8_t flags; /* bits host_flags */
    uint8_t module_type; /* enum module_type */
    uint8_t fan_request; /* %, 255 is automatic. The board can always go higher */
    int16_t module_temperature; /* 0.01 C, 0x7fff if unknown */
    uint16_t module_power; /* 0.1 W, 0xffff if unknown */
    uint16_t vehicle_speed; /* cm/s, 0xffff if unknown, then the board takes it as standing */
    uint16_t reserved;
} rkp_host_state_t;
static inline int rkp_host_state_encode(const rkp_host_state_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 12u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u8(p, m->state);
    p += 1;
    rkp_put_u8(p, m->flags);
    p += 1;
    rkp_put_u8(p, m->module_type);
    p += 1;
    rkp_put_u8(p, m->fan_request);
    p += 1;
    rkp_put_i16(p, m->module_temperature);
    p += 2;
    rkp_put_u16(p, m->module_power);
    p += 2;
    rkp_put_u16(p, m->vehicle_speed);
    p += 2;
    rkp_put_u16(p, m->reserved);
    p += 2;
    (void)p;
    return (int)size;
}
static inline int rkp_host_state_decode(rkp_host_state_t *m, const uint8_t *buf, size_t len)
{
    if (len < 12u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->state = rkp_get_u8(p);
    p += 1;
    m->flags = rkp_get_u8(p);
    p += 1;
    m->module_type = rkp_get_u8(p);
    p += 1;
    m->fan_request = rkp_get_u8(p);
    p += 1;
    m->module_temperature = rkp_get_i16(p);
    p += 2;
    m->module_power = rkp_get_u16(p);
    p += 2;
    m->vehicle_speed = rkp_get_u16(p);
    p += 2;
    m->reserved = rkp_get_u16(p);
    p += 2;
    (void)p;
    return RKP_OK;
}

/* 0x51 CHANNEL_SET, down. The host cannot switch the carrier and the fans */
#define RKP_CHANNEL_SET_SIZE 2u
typedef struct {
    uint8_t channel; /* enum channel, 0 to 9 */
    uint8_t action; /* enum channel_action */
} rkp_channel_set_t;
static inline int rkp_channel_set_encode(const rkp_channel_set_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 2u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u8(p, m->channel);
    p += 1;
    rkp_put_u8(p, m->action);
    p += 1;
    (void)p;
    return (int)size;
}
static inline int rkp_channel_set_decode(rkp_channel_set_t *m, const uint8_t *buf, size_t len)
{
    if (len < 2u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->channel = rkp_get_u8(p);
    p += 1;
    m->action = rkp_get_u8(p);
    p += 1;
    (void)p;
    return RKP_OK;
}

/* 0x52 SHUTDOWN, down. The host sends it when it stops, also as the answer to STOPPING. Sending it again does not move the end without limit: outputs go off at the latest 300 s after the first one, or SHUTDOWN_TIMEOUT after STOPPING if the board has asked */
#define RKP_SHUTDOWN_SIZE 4u
typedef struct {
    uint8_t action; /* enum shutdown_action */
    uint8_t reserved;
    uint16_t timeout; /* s, longest wait for the end of the operating system, 5 to 300 */
} rkp_shutdown_t;
static inline int rkp_shutdown_encode(const rkp_shutdown_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 4u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u8(p, m->action);
    p += 1;
    rkp_put_u8(p, m->reserved);
    p += 1;
    rkp_put_u16(p, m->timeout);
    p += 2;
    (void)p;
    return (int)size;
}
static inline int rkp_shutdown_decode(rkp_shutdown_t *m, const uint8_t *buf, size_t len)
{
    if (len < 4u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->action = rkp_get_u8(p);
    p += 1;
    m->reserved = rkp_get_u8(p);
    p += 1;
    m->timeout = rkp_get_u16(p);
    p += 2;
    (void)p;
    return RKP_OK;
}

/* 0x54 FAULT_CLEAR, down. Clears latched faults and lets the carrier restart again. A fault that is still there comes back */
#define RKP_FAULT_CLEAR_SIZE 4u
typedef struct {
    uint32_t mask; /* bits power_faults */
} rkp_fault_clear_t;
static inline int rkp_fault_clear_encode(const rkp_fault_clear_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 4u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u32(p, m->mask);
    p += 4;
    (void)p;
    return (int)size;
}
static inline int rkp_fault_clear_decode(rkp_fault_clear_t *m, const uint8_t *buf, size_t len)
{
    if (len < 4u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->mask = rkp_get_u32(p);
    p += 4;
    (void)p;
    return RKP_OK;
}

/* 0x55 SERVICE_HOLD, down. Keeps the carrier on without a running host, to flash the module in the pod. Motion stays forbidden and the sensors stay off. START needs service mode on the same link (else NOT_ALLOWED) and the kit off, or a console on J12 in the place of a module that has not spoken since its start (else NOT_NOW). It ends with END, with SERVICE_HOLD_LIMIT, with every stop and with the loss of the supply. See rk-pwr/README.md */
#define RKP_SERVICE_HOLD_SIZE 4u
typedef struct {
    uint8_t action; /* enum hold_action */
    uint8_t reserved[3];
} rkp_service_hold_t;
static inline int rkp_service_hold_encode(const rkp_service_hold_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 4u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u8(p, m->action);
    p += 1;
    memcpy(p, m->reserved, 3);
    p += 3;
    (void)p;
    return (int)size;
}
static inline int rkp_service_hold_decode(rkp_service_hold_t *m, const uint8_t *buf, size_t len)
{
    if (len < 4u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->action = rkp_get_u8(p);
    p += 1;
    memcpy(m->reserved, p, 3);
    p += 3;
    (void)p;
    return RKP_OK;
}

/* 0x70 EVENT, up. The header time is the time of the event, also in a replay */
#define RKP_EVENT_SIZE 20u
typedef struct {
    uint32_t index; /* counts all events of the board, survives a restart */
    uint16_t start; /* number of the start of the board */
    uint16_t code; /* enum event */
    uint8_t source; /* channel or fan, 255 if none. SERVICE_MODE: the link, 1 UART, 2 CAN */
    uint8_t severity; /* enum level */
    uint8_t flags; /* bits event_flags */
    uint8_t reserved;
    int32_t value; /* depends on the code */
    uint32_t uptime_ms; /* ms, of that start */
} rkp_event_t;
static inline int rkp_event_encode(const rkp_event_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 20u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u32(p, m->index);
    p += 4;
    rkp_put_u16(p, m->start);
    p += 2;
    rkp_put_u16(p, m->code);
    p += 2;
    rkp_put_u8(p, m->source);
    p += 1;
    rkp_put_u8(p, m->severity);
    p += 1;
    rkp_put_u8(p, m->flags);
    p += 1;
    rkp_put_u8(p, m->reserved);
    p += 1;
    rkp_put_i32(p, m->value);
    p += 4;
    rkp_put_u32(p, m->uptime_ms);
    p += 4;
    (void)p;
    return (int)size;
}
static inline int rkp_event_decode(rkp_event_t *m, const uint8_t *buf, size_t len)
{
    if (len < 20u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->index = rkp_get_u32(p);
    p += 4;
    m->start = rkp_get_u16(p);
    p += 2;
    m->code = rkp_get_u16(p);
    p += 2;
    m->source = rkp_get_u8(p);
    p += 1;
    m->severity = rkp_get_u8(p);
    p += 1;
    m->flags = rkp_get_u8(p);
    p += 1;
    m->reserved = rkp_get_u8(p);
    p += 1;
    m->value = rkp_get_i32(p);
    p += 4;
    m->uptime_ms = rkp_get_u32(p);
    p += 4;
    (void)p;
    return RKP_OK;
}

/* 0x71 EVENT_LOG_REQ, down. Clearing needs the UART or service mode. Entries come as EVENT with REPLAY set, at most 50 per second */
#define RKP_EVENT_LOG_REQ_SIZE 8u
typedef struct {
    uint32_t first; /* index to start with */
    uint16_t count; /* 0 is all */
    uint8_t action; /* enum log_action */
    uint8_t reserved;
} rkp_event_log_req_t;
static inline int rkp_event_log_req_encode(const rkp_event_log_req_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 8u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u32(p, m->first);
    p += 4;
    rkp_put_u16(p, m->count);
    p += 2;
    rkp_put_u8(p, m->action);
    p += 1;
    rkp_put_u8(p, m->reserved);
    p += 1;
    (void)p;
    return (int)size;
}
static inline int rkp_event_log_req_decode(rkp_event_log_req_t *m, const uint8_t *buf, size_t len)
{
    if (len < 8u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->first = rkp_get_u32(p);
    p += 4;
    m->count = rkp_get_u16(p);
    p += 2;
    m->action = rkp_get_u8(p);
    p += 1;
    m->reserved = rkp_get_u8(p);
    p += 1;
    (void)p;
    return RKP_OK;
}

/* 0x72 EVENT_LOG_INFO, up.  */
#define RKP_EVENT_LOG_INFO_SIZE 12u
typedef struct {
    uint32_t oldest; /* first index still stored */
    uint32_t next; /* index of the next event */
    uint16_t starts; /* number of starts of the board */
    uint16_t capacity;
} rkp_event_log_info_t;
static inline int rkp_event_log_info_encode(const rkp_event_log_info_t *m, uint8_t *buf, size_t cap)
{
    const size_t size = 12u;
    if (cap < size)
        return RKP_ERR_SPACE;
    uint8_t *p = buf;
    rkp_put_u32(p, m->oldest);
    p += 4;
    rkp_put_u32(p, m->next);
    p += 4;
    rkp_put_u16(p, m->starts);
    p += 2;
    rkp_put_u16(p, m->capacity);
    p += 2;
    (void)p;
    return (int)size;
}
static inline int rkp_event_log_info_decode(rkp_event_log_info_t *m, const uint8_t *buf, size_t len)
{
    if (len < 12u) /* extra bytes at the end come from a newer sender and are ignored */
        return RKP_ERR_LENGTH;
    const uint8_t *p = buf;
    m->oldest = rkp_get_u32(p);
    p += 4;
    m->next = rkp_get_u32(p);
    p += 4;
    m->starts = rkp_get_u16(p);
    p += 2;
    m->capacity = rkp_get_u16(p);
    p += 2;
    (void)p;
    return RKP_OK;
}

/* What a receiver must know about a message. can: 0 never from the CAN bus, 1 only in service mode, 2 always. */
typedef struct {
    uint8_t id;
    bool up, down, ack;
    uint8_t can;
    uint8_t boards; /* bit n: board number n */
    uint8_t min_size, max_size;
} rkp_msg_info_t;

static inline bool rkp_msg_info(uint8_t id, rkp_msg_info_t *out)
{
    switch (id) {
    case RKP_ID_INFO:
        *out = (rkp_msg_info_t){1, true, false, false, 0, 6, 32, 32};
        return true;
    case RKP_ID_ACK:
        *out = (rkp_msg_info_t){2, true, true, false, 0, 6, 4, 4};
        return true;
    case RKP_ID_LOG:
        *out = (rkp_msg_info_t){3, true, false, false, 0, 6, 1, 240};
        return true;
    case RKP_ID_TIME_REQ:
        *out = (rkp_msg_info_t){4, false, true, false, 2, 6, 8, 8};
        return true;
    case RKP_ID_TIME_RESP:
        *out = (rkp_msg_info_t){5, true, false, false, 0, 6, 24, 24};
        return true;
    case RKP_ID_GET:
        *out = (rkp_msg_info_t){6, false, true, false, 2, 6, 4, 4};
        return true;
    case RKP_ID_PARAM_SET:
        *out = (rkp_msg_info_t){7, false, true, true, 1, 6, 8, 8};
        return true;
    case RKP_ID_PARAM_VALUE:
        *out = (rkp_msg_info_t){8, true, false, false, 0, 6, 8, 8};
        return true;
    case RKP_ID_FW_BEGIN:
        *out = (rkp_msg_info_t){9, false, true, true, 0, 6, 104, 104};
        return true;
    case RKP_ID_FW_DATA:
        *out = (rkp_msg_info_t){10, false, true, true, 0, 6, 4, 236};
        return true;
    case RKP_ID_FW_END:
        *out = (rkp_msg_info_t){11, false, true, true, 0, 6, 1, 1};
        return true;
    case RKP_ID_RESET:
        *out = (rkp_msg_info_t){12, false, true, true, 1, 6, 1, 1};
        return true;
    case RKP_ID_HEARTBEAT:
        *out = (rkp_msg_info_t){13, true, false, false, 0, 6, 28, 28};
        return true;
    case RKP_ID_FW_STATUS:
        *out = (rkp_msg_info_t){14, true, false, false, 0, 6, 12, 12};
        return true;
    case RKP_ID_SERVICE:
        *out = (rkp_msg_info_t){15, false, true, true, 2, 6, 8, 8};
        return true;
    case RKP_ID_IMU:
        *out = (rkp_msg_info_t){16, true, false, false, 0, 2, 32, 32};
        return true;
    case RKP_ID_GNSS_PVT:
        *out = (rkp_msg_info_t){17, true, false, false, 0, 2, 88, 88};
        return true;
    case RKP_ID_GNSS_HEADING:
        *out = (rkp_msg_info_t){18, true, false, false, 0, 2, 24, 24};
        return true;
    case RKP_ID_TIME_STATUS:
        *out = (rkp_msg_info_t){19, true, false, false, 0, 2, 24, 24};
        return true;
    case RKP_ID_CAM_TRIG:
        *out = (rkp_msg_info_t){20, true, false, false, 0, 2, 16, 16};
        return true;
    case RKP_ID_NAV_HEALTH:
        *out = (rkp_msg_info_t){21, true, false, false, 0, 2, 26, 26};
        return true;
    case RKP_ID_GNSS_RAW:
        *out = (rkp_msg_info_t){22, true, false, false, 0, 2, 0, 240};
        return true;
    case RKP_ID_RTCM:
        *out = (rkp_msg_info_t){32, false, true, false, 0, 2, 0, 240};
        return true;
    case RKP_ID_TRIG_SET:
        *out = (rkp_msg_info_t){33, false, true, true, 0, 2, 8, 8};
        return true;
    case RKP_ID_GNSS_TEXT:
        *out = (rkp_msg_info_t){34, false, true, true, 0, 2, 0, 240};
        return true;
    case RKP_ID_PWR_STATE:
        *out = (rkp_msg_info_t){48, true, false, false, 0, 4, 16, 16};
        return true;
    case RKP_ID_PWR_RAILS:
        *out = (rkp_msg_info_t){49, true, false, false, 0, 4, 24, 24};
        return true;
    case RKP_ID_PWR_CHANNELS:
        *out = (rkp_msg_info_t){50, true, false, false, 0, 4, 40, 40};
        return true;
    case RKP_ID_PWR_THERMAL:
        *out = (rkp_msg_info_t){51, true, false, false, 0, 4, 16, 16};
        return true;
    case RKP_ID_PWR_LIMIT:
        *out = (rkp_msg_info_t){56, true, false, false, 0, 4, 4, 4};
        return true;
    case RKP_ID_HOST_STATE:
        *out = (rkp_msg_info_t){80, false, true, false, 0, 6, 12, 12};
        return true;
    case RKP_ID_CHANNEL_SET:
        *out = (rkp_msg_info_t){81, false, true, true, 1, 4, 2, 2};
        return true;
    case RKP_ID_SHUTDOWN:
        *out = (rkp_msg_info_t){82, false, true, true, 1, 4, 4, 4};
        return true;
    case RKP_ID_FAULT_CLEAR:
        *out = (rkp_msg_info_t){84, false, true, true, 1, 4, 4, 4};
        return true;
    case RKP_ID_SERVICE_HOLD:
        *out = (rkp_msg_info_t){85, false, true, true, 1, 4, 4, 4};
        return true;
    case RKP_ID_EVENT:
        *out = (rkp_msg_info_t){112, true, false, false, 0, 6, 20, 20};
        return true;
    case RKP_ID_EVENT_LOG_REQ:
        *out = (rkp_msg_info_t){113, false, true, true, 2, 6, 8, 8};
        return true;
    case RKP_ID_EVENT_LOG_INFO:
        *out = (rkp_msg_info_t){114, true, false, false, 0, 6, 12, 12};
        return true;
    default:
        return false;
    }
}

/* Parameters: X(name, id, value type, default, smallest, largest), the last three as the 4 raw bytes in a u32 */
#define RKP_NAV_PARAM_TABLE(X) \
    X(IMU_RATE, 0x0001, RKP_VALUE_TYPE_U32, 0x000000c8u, 0x00000032u, 0x000000c8u) \
    X(PPS_DELAY, 0x0002, RKP_VALUE_TYPE_I32, 0x00000000u, 0xfffe7960u, 0x000186a0u) \
    X(RAW_OUTPUT, 0x0003, RKP_VALUE_TYPE_U32, 0x00000000u, 0x00000000u, 0x00000001u) \
    X(TRIGGER_RATE, 0x0004, RKP_VALUE_TYPE_U32, 0x0000001eu, 0x00000000u, 0x0000001eu) \
    X(TRIGGER_WIDTH, 0x0005, RKP_VALUE_TYPE_U32, 0x000003e8u, 0x00000064u, 0x00001388u) \
    X(TRIGGER_PHASE, 0x0006, RKP_VALUE_TYPE_I32, 0x00000000u, 0x00000000u, 0x05f5e100u) \
    X(HOLDOVER_LIMIT, 0x0007, RKP_VALUE_TYPE_U32, 0x0000009bu, 0x00000001u, 0x00000e10u) \
    X(GYRO_BIAS_X, 0x0010, RKP_VALUE_TYPE_F32, 0x00000000u, 0xbe4ccccdu, 0x3e4ccccdu) \
    X(GYRO_BIAS_Y, 0x0011, RKP_VALUE_TYPE_F32, 0x00000000u, 0xbe4ccccdu, 0x3e4ccccdu) \
    X(GYRO_BIAS_Z, 0x0012, RKP_VALUE_TYPE_F32, 0x00000000u, 0xbe4ccccdu, 0x3e4ccccdu) \
    X(ACCEL_BIAS_X, 0x0013, RKP_VALUE_TYPE_F32, 0x00000000u, 0xc0000000u, 0x40000000u) \
    X(ACCEL_BIAS_Y, 0x0014, RKP_VALUE_TYPE_F32, 0x00000000u, 0xc0000000u, 0x40000000u) \
    X(ACCEL_BIAS_Z, 0x0015, RKP_VALUE_TYPE_F32, 0x00000000u, 0xc0000000u, 0x40000000u)
#define RKP_NAV_PARAM_COUNT 13u
#define RKP_PWR_PARAM_TABLE(X) \
    X(IGNITION_OFF_DELAY, 0x0101, RKP_VALUE_TYPE_U32, 0x0000003cu, 0x00000000u, 0x00000e10u) \
    X(BATTERY_STOP, 0x0102, RKP_VALUE_TYPE_U32, 0x00002cecu, 0x00002328u, 0x00003a98u) \
    X(CHANNELS_AT_START, 0x0103, RKP_VALUE_TYPE_U32, 0x000007f9u, 0x00000000u, 0x000007ffu) \
    X(BATTERY_STOP_DELAY, 0x0104, RKP_VALUE_TYPE_U32, 0x0000003cu, 0x00000001u, 0x00000258u) \
    X(BATTERY_START, 0x0105, RKP_VALUE_TYPE_U32, 0x00003200u, 0x00002328u, 0x00003a98u) \
    X(IGNITION_THRESHOLD, 0x0106, RKP_VALUE_TYPE_U32, 0x00001f40u, 0x00000bb8u, 0x00003a98u) \
    X(HOST_TIMEOUT, 0x0107, RKP_VALUE_TYPE_U32, 0x0000000au, 0x00000003u, 0x0000003cu) \
    X(HOST_START_LIMIT, 0x0108, RKP_VALUE_TYPE_U32, 0x000000b4u, 0x0000001eu, 0x00000384u) \
    X(HOST_RESTARTS, 0x0109, RKP_VALUE_TYPE_U32, 0x00000003u, 0x00000000u, 0x0000000au) \
    X(SHUTDOWN_TIMEOUT, 0x010a, RKP_VALUE_TYPE_U32, 0x0000003cu, 0x00000005u, 0x0000012cu) \
    X(CARRIER_CURRENT_LIMIT, 0x010b, RKP_VALUE_TYPE_U32, 0x000030d4u, 0x000003e8u, 0x00004e20u) \
    X(TEMPERATURE_REDUCE, 0x010c, RKP_VALUE_TYPE_I32, 0x0000251cu, 0x00001388u, 0x00002af8u) \
    X(TEMPERATURE_OFF, 0x010d, RKP_VALUE_TYPE_I32, 0x00002af8u, 0x00001770u, 0x00002ee0u) \
    X(LIMIT_T4000, 0x010e, RKP_VALUE_TYPE_U32, 0x0000035cu, 0x00000064u, 0x000007d0u) \
    X(LIMIT_T5000, 0x010f, RKP_VALUE_TYPE_U32, 0x000003e8u, 0x00000064u, 0x000007d0u) \
    X(STOP_LOOP_THRESHOLD, 0x0110, RKP_VALUE_TYPE_U32, 0x000005dcu, 0x000001f4u, 0x00000fa0u) \
    X(SERVICE_HOLD_LIMIT, 0x0111, RKP_VALUE_TYPE_U32, 0x00001c20u, 0x0000003cu, 0x00003840u) \
    X(GAIN_LIDAR_A, 0x0120, RKP_VALUE_TYPE_F32, 0x3f800000u, 0x3f4ccccdu, 0x3fa00000u) \
    X(GAIN_LIDAR_B, 0x0121, RKP_VALUE_TYPE_F32, 0x3f800000u, 0x3f4ccccdu, 0x3fa00000u) \
    X(GAIN_LIDAR_C, 0x0122, RKP_VALUE_TYPE_F32, 0x3f800000u, 0x3f4ccccdu, 0x3fa00000u) \
    X(GAIN_RADAR_0, 0x0123, RKP_VALUE_TYPE_F32, 0x3f800000u, 0x3f4ccccdu, 0x3fa00000u) \
    X(GAIN_RADAR_1, 0x0124, RKP_VALUE_TYPE_F32, 0x3f800000u, 0x3f4ccccdu, 0x3fa00000u) \
    X(GAIN_RADAR_2, 0x0125, RKP_VALUE_TYPE_F32, 0x3f800000u, 0x3f4ccccdu, 0x3fa00000u) \
    X(GAIN_RADAR_3, 0x0126, RKP_VALUE_TYPE_F32, 0x3f800000u, 0x3f4ccccdu, 0x3fa00000u) \
    X(GAIN_RADAR_4, 0x0127, RKP_VALUE_TYPE_F32, 0x3f800000u, 0x3f4ccccdu, 0x3fa00000u) \
    X(GAIN_CAMERA_A, 0x0128, RKP_VALUE_TYPE_F32, 0x3f800000u, 0x3f4ccccdu, 0x3fa00000u) \
    X(GAIN_CAMERA_B, 0x0129, RKP_VALUE_TYPE_F32, 0x3f800000u, 0x3f4ccccdu, 0x3fa00000u) \
    X(GAIN_CARRIER, 0x012a, RKP_VALUE_TYPE_F32, 0x3f800000u, 0x3f4ccccdu, 0x3fa00000u) \
    X(GAIN_FAN_0, 0x012b, RKP_VALUE_TYPE_F32, 0x3f800000u, 0x3f4ccccdu, 0x3fa00000u) \
    X(GAIN_FAN_1, 0x012c, RKP_VALUE_TYPE_F32, 0x3f800000u, 0x3f4ccccdu, 0x3fa00000u) \
    X(GAIN_PHASE_A, 0x012d, RKP_VALUE_TYPE_F32, 0x3f800000u, 0x3f4ccccdu, 0x3fa00000u) \
    X(GAIN_PHASE_B, 0x012e, RKP_VALUE_TYPE_F32, 0x3f800000u, 0x3f4ccccdu, 0x3fa00000u) \
    X(GAIN_BATTERY, 0x012f, RKP_VALUE_TYPE_F32, 0x3f800000u, 0x3f4ccccdu, 0x3fa00000u)
#define RKP_PWR_PARAM_COUNT 33u
enum {
    RKP_PARAM_IMU_RATE = 0x0001,
    RKP_PARAM_PPS_DELAY = 0x0002,
    RKP_PARAM_RAW_OUTPUT = 0x0003,
    RKP_PARAM_TRIGGER_RATE = 0x0004,
    RKP_PARAM_TRIGGER_WIDTH = 0x0005,
    RKP_PARAM_TRIGGER_PHASE = 0x0006,
    RKP_PARAM_HOLDOVER_LIMIT = 0x0007,
    RKP_PARAM_GYRO_BIAS_X = 0x0010,
    RKP_PARAM_GYRO_BIAS_Y = 0x0011,
    RKP_PARAM_GYRO_BIAS_Z = 0x0012,
    RKP_PARAM_ACCEL_BIAS_X = 0x0013,
    RKP_PARAM_ACCEL_BIAS_Y = 0x0014,
    RKP_PARAM_ACCEL_BIAS_Z = 0x0015,
    RKP_PARAM_IGNITION_OFF_DELAY = 0x0101,
    RKP_PARAM_BATTERY_STOP = 0x0102,
    RKP_PARAM_CHANNELS_AT_START = 0x0103,
    RKP_PARAM_BATTERY_STOP_DELAY = 0x0104,
    RKP_PARAM_BATTERY_START = 0x0105,
    RKP_PARAM_IGNITION_THRESHOLD = 0x0106,
    RKP_PARAM_HOST_TIMEOUT = 0x0107,
    RKP_PARAM_HOST_START_LIMIT = 0x0108,
    RKP_PARAM_HOST_RESTARTS = 0x0109,
    RKP_PARAM_SHUTDOWN_TIMEOUT = 0x010a,
    RKP_PARAM_CARRIER_CURRENT_LIMIT = 0x010b,
    RKP_PARAM_TEMPERATURE_REDUCE = 0x010c,
    RKP_PARAM_TEMPERATURE_OFF = 0x010d,
    RKP_PARAM_LIMIT_T4000 = 0x010e,
    RKP_PARAM_LIMIT_T5000 = 0x010f,
    RKP_PARAM_STOP_LOOP_THRESHOLD = 0x0110,
    RKP_PARAM_SERVICE_HOLD_LIMIT = 0x0111,
    RKP_PARAM_GAIN_LIDAR_A = 0x0120,
    RKP_PARAM_GAIN_LIDAR_B = 0x0121,
    RKP_PARAM_GAIN_LIDAR_C = 0x0122,
    RKP_PARAM_GAIN_RADAR_0 = 0x0123,
    RKP_PARAM_GAIN_RADAR_1 = 0x0124,
    RKP_PARAM_GAIN_RADAR_2 = 0x0125,
    RKP_PARAM_GAIN_RADAR_3 = 0x0126,
    RKP_PARAM_GAIN_RADAR_4 = 0x0127,
    RKP_PARAM_GAIN_CAMERA_A = 0x0128,
    RKP_PARAM_GAIN_CAMERA_B = 0x0129,
    RKP_PARAM_GAIN_CARRIER = 0x012a,
    RKP_PARAM_GAIN_FAN_0 = 0x012b,
    RKP_PARAM_GAIN_FAN_1 = 0x012c,
    RKP_PARAM_GAIN_PHASE_A = 0x012d,
    RKP_PARAM_GAIN_PHASE_B = 0x012e,
    RKP_PARAM_GAIN_BATTERY = 0x012f,
};

#ifdef __cplusplus
}
#endif
#endif /* RK_PROTO_H */

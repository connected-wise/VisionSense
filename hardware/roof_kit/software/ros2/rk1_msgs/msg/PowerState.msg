# SPDX-License-Identifier: Apache-2.0
# State of the power board RK-PWR. 2 Hz and at every change.
uint8 OFF=0
uint8 STANDBY=1
uint8 STARTING=2
uint8 RUNNING=3
uint8 STOPPING=4
uint8 FAULT=5
uint8 SERVICE_HOLD=6     # the module is flashed. Nothing moves, seconds_to_off counts to the end of the hold

uint16 INPUT_PWR_EN=1
uint16 INPUT_IGNITION=2
uint16 INPUT_LOOP_CLOSED=4
uint16 INPUT_MOTION_PERMITTED=8
uint16 INPUT_CABIN_UNIT=16
uint16 INPUT_HOST_ALIVE=32
uint16 INPUT_LOOP_SEEN=64   # 0: the stop loop was never closed since the battery was connected

std_msgs/Header header
uint8 state
string state_name
uint8 reason            # power_reason of the protocol
string reason_name
uint16 inputs           # bits INPUT_x, all bits in the protocol
uint32 faults           # fault bits now, names in FaultStatus
uint32 faults_latched   # since the start of the board or the last clear
float32 seconds_to_off  # NaN if no stop is planned
uint8 step              # step of the sequence, for service
uint8 carrier_restarts  # in a row

# SPDX-License-Identifier: Apache-2.0
# Temperatures and fans of the kit. 1 Hz. NaN is unknown.
uint16 SENSOR_A_BAD=1
uint16 SENSOR_B_BAD=2
uint16 SENSOR_FRONT_END_BAD=4
uint16 FAN_0_STOPPED=8
uint16 FAN_1_STOPPED=16
uint16 FANS_FULL=32
uint16 HOST_TEMPERATURE_USED=64

std_msgs/Header header
float32 phase_a       # degC
float32 phase_b       # degC
float32 front_end     # degC
float32 board         # degC, microcontroller of RK-PWR
float32 module        # degC, what this node sends to RK-PWR
float32[2] fan_speed  # rpm
float32[2] fan_duty   # 0 to 1
uint16 flags

# SPDX-License-Identifier: Apache-2.0
# Health of RK-NAV and the GNSS receiver. 1 Hz. NaN is unknown.
std_msgs/Header header
float32 input_voltage         # V
float32 board_temperature     # degC
float32 imu_temperature       # degC
float32 chip_temperature      # degC
float32 receiver_temperature  # degC
float32 cn0_main              # dBHz
float32 cn0_heading           # dBHz
bool interference
bool spoofing
bool gnss_configured
bool imu_running
bool trigger_on
bool corrections_flowing
uint32 gnss_crc_errors
uint32 pps_rejected
uint32 gnss_resets
uint8 receiver_cpu            # %
uint8 receiver_error

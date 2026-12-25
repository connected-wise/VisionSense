# SPDX-License-Identifier: Apache-2.0
# What RK-PWR asks of the module.
uint8 NORMAL=0
uint8 REDUCE=1
uint8 SHUT_DOWN=2

std_msgs/Header header
uint8 request
uint8 reason
string reason_name
float32 module_power   # W the module may use, NaN if there is no limit

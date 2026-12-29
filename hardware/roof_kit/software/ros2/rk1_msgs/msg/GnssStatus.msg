# SPDX-License-Identifier: Apache-2.0
# What sensor_msgs/NavSatFix cannot say about the position. 20 Hz.
uint8 NO_FIX=0
uint8 FIX_2D=1
uint8 SINGLE=2
uint8 DGNSS=3
uint8 SBAS=4
uint8 RTK_FLOAT=5
uint8 RTK_FIXED=6
uint8 NO_HEADING=0
uint8 HEADING_FLOAT=1
uint8 HEADING_FIXED=2

std_msgs/Header header
uint8 fix
uint8 satellites
bool corrections_used
float32 correction_age      # s, NaN without corrections
float32 latency             # s, from the time of the position to sending by the board
uint8 heading_mode
uint8 heading_satellites
float32 heading             # rad, clockwise from true north, NaN if unknown
float32 heading_error       # rad, one sigma
float32 pitch               # rad, nose up is positive
float32 baseline            # m, distance of the antennas as measured

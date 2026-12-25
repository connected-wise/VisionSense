# SPDX-License-Identifier: Apache-2.0
# State of the time base of RK-NAV. 1 Hz. The header stamp is the second of the last PPS edge.
uint8 FREE_RUN=0
uint8 ACQUIRING=1
uint8 LOCKED=2
uint8 HOLDOVER=3

std_msgs/Header header
uint8 state
string state_name
bool utc_valid             # the time of RK-NAV is UTC now
bool stamps_are_gnss       # false: the host clock is not on GNSS time, and the stamps of RK-NAV follow the host clock
bool leap_known            # false: the leap second offset below is the parameter of the node
int16 tai_minus_utc        # s
int8 leap_pending          # s at the end of the UTC day
uint32 pps_count
float32 pps_error          # s, last PPS against the filtered time base
float32 oscillator_offset  # ppb
float32 holdover           # s without PPS
float32 trigger_error      # s, camera trigger seen by the receiver minus the plan, NaN if unknown
float64 host_offset        # s, host clock minus UTC of RK-NAV, NaN if unknown
float32 host_offset_error  # s, half of the round trip on the serial line

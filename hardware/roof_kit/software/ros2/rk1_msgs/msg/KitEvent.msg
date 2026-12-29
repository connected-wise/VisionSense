# SPDX-License-Identifier: Apache-2.0
# One entry of the event log of a board.
std_msgs/Header header
string board
uint32 index        # counts all events of the board
uint16 start        # number of the start of the board
uint16 code
string name
int16 source        # output or fan, -1 if none
uint8 severity      # 0 debug, 1 info, 2 warning, 3 error, 4 fatal
int32 value
bool replay         # true: from the stored log, not new
bool stamp_known    # false: stamp is the arrival, the event is from an earlier start
float64 uptime      # s of that start

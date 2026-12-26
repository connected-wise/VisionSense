# SPDX-License-Identifier: Apache-2.0
# State of the recorder. 1 Hz and at every change.
std_msgs/Header header
bool active
string profile
string path
uint64 bytes
float32 duration        # s
float32 disk_free       # share of the disk, 0 to 1
string message

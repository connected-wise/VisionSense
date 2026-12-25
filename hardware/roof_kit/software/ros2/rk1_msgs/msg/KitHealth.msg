# SPDX-License-Identifier: Apache-2.0
# Summary of the whole kit. 1 Hz.
uint8 OK=0
uint8 WARN=1
uint8 ERROR=2

std_msgs/Header header
uint8 level
string[] messages       # what is wrong, worst first
TopicHealth[] topics

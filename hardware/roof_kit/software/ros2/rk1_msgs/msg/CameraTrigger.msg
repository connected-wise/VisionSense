# SPDX-License-Identifier: Apache-2.0
# One edge of the common camera trigger. The header stamp is the edge.
uint8 TIME_GNSS=0          # the stamp is the GNSS time of the edge
uint8 TIME_HOST=1          # the edge in the time of the host clock, because that one is not on GNSS time
uint8 TIME_ARRIVAL=2       # only the arrival of the message. Not good enough to find the image of the edge

std_msgs/Header header
uint8 time_base
uint32 frame          # counts every edge since the trigger was started
bool measured         # true: the stamp comes from the event input of the receiver. false: planned time
bool late
bool holdover
bool edge_skipped     # an edge is missing before this one
float32 width         # s

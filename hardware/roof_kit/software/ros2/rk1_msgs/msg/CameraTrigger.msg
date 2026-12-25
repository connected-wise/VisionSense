# SPDX-License-Identifier: Apache-2.0
# One edge of the common camera trigger. The header stamp is the edge.
std_msgs/Header header
uint32 frame          # counts every edge since the trigger was started
bool measured         # true: the stamp comes from the event input of the receiver. false: planned time
bool late
bool holdover
bool edge_skipped     # an edge is missing before this one
float32 width         # s

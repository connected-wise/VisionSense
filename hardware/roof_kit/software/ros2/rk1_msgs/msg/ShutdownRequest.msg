# SPDX-License-Identifier: Apache-2.0
# The kit is going to switch off. Programs that write to the disk close their files. Kept for late subscribers.
std_msgs/Header header
bool active          # false: no stop is planned, or it was cancelled
string reason
float32 seconds      # time until the operating system goes down

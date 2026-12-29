# SPDX-License-Identifier: Apache-2.0
# One output of RK-PWR.
uint8 OFF=0
uint8 ON=1
uint8 TRIPPED=2
uint8 RETRY=3
uint8 LOCKED_OFF=4
uint8 NOT_FITTED=5

string name
float32 current      # A, NaN if unknown
uint8 status
string status_name

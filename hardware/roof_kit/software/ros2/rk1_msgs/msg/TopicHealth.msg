# SPDX-License-Identifier: Apache-2.0
# One watched topic.
uint8 OK=0
uint8 WARN=1
uint8 ERROR=2

string name
uint8 level
string message
float32 rate            # Hz
float32 expected_rate   # Hz
float32 age             # s, arrival minus header stamp of the last message, NaN without a header
float32 silence         # s since the last message, NaN if none ever came
uint64 count

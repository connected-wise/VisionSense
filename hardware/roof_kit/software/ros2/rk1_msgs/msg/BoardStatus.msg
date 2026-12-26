# SPDX-License-Identifier: Apache-2.0
# One microcontroller board and the serial link to it. 1 Hz, and once when the link breaks.
std_msgs/Header header
string board             # RK-PWR or RK-NAV
bool connected           # frames arrive. If not, all values below but the counters of the host are empty
bool schema_matches      # both sides use the same protocol.yaml
string firmware
string hardware_revision
string unique_id
string reset_cause
float32 uptime           # s
uint8 cpu_load           # %
uint32 faults
string[] fault_names
uint64 rx_frames         # host side of the link
uint64 rx_damaged
uint64 rx_lost           # gaps in the sequence number
uint64 rx_other_version
uint64 tx_frames
uint64 tx_dropped
uint32 board_rx_damaged  # board side of the link
uint32 board_rx_lost
uint32 board_tx_dropped
uint32 reconnects        # times the device was opened again
uint32 board_restarts

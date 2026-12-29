# SPDX-License-Identifier: Apache-2.0
# Voltages and currents of RK-PWR. 5 Hz. NaN is unknown.
std_msgs/Header header
float32 battery_voltage       # V, at the plug of the kit
float32 battery_current       # A
float32 input_voltage         # V, after the surge stopper
float32 bus_voltage           # V, 23.5 V main bus
float32 phase_a_current       # A
float32 phase_b_current       # A
float32 camera_bus_voltage    # V, 12 V bus
float32 ignition_voltage      # V
float32 stop_loop_voltage     # V
float32 supply_voltage        # V, of the microcontroller
float32 energy                # Wh from the battery since the start

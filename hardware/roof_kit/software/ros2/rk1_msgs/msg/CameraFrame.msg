# SPDX-License-Identifier: Apache-2.0
# Data of one published camera frame and the counters of the camera. Same header stamp as the image.
uint8 STAMP_TRIGGER_MEASURED=0
uint8 STAMP_TRIGGER_PLANNED=1
uint8 STAMP_CAPTURE_CLOCK=2

std_msgs/Header header
uint8 stamp_source
uint8 time_base             # as in CameraTrigger: TIME_GNSS or TIME_HOST
uint32 trigger_frame        # number of the trigger edge, 0 with STAMP_CAPTURE_CLOCK
uint32 sequence             # number of the capture driver
float32 capture_offset      # s, start of frame at the module minus the header stamp, after the sensor delay was taken off
float32 exposure            # s, NaN if the driver does not tell
float32 gain                # NaN if the driver does not tell
float32 latency             # s, from the header stamp to publishing
uint64 frames_published
uint64 frames_lost_capture  # gaps in the sequence of the capture driver
uint64 frames_lost_trigger  # trigger edges without a frame
uint64 frames_damaged       # marked bad by the capture driver
uint64 frames_unmatched     # no trigger edge within the window, not published
uint64 order_errors         # trigger count and capture sequence disagree

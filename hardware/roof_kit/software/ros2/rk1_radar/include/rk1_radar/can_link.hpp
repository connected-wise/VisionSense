// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>
#include <string>

struct can_frame;

namespace rk1_radar
{

// State of one CAN interface as the kernel shows it in /sys/class/net.
struct CanInterface
{
  bool exists = false, up = false;
  bool fd = false;              // the interface accepts CAN FD frames (MTU 72 instead of 16)
  uint64_t rx_packets = 0, tx_packets = 0, rx_errors = 0, rx_dropped = 0;
};
CanInterface read_can_interface(const std::string & name, const std::string & root = "/sys/class/net");

// What the error frames of the CAN driver have told since the last reset.
struct CanErrors
{
  uint64_t bus_off = 0, error_passive = 0, overflow = 0, protocol = 0, no_ack = 0, restarts = 0;
  bool off_now = false;
  uint64_t total() const {return bus_off + error_passive + overflow + protocol + no_ack;}
};
// linux/can/error.h gives the meaning of the bits.
void count_error_frame(const can_frame & frame, CanErrors & errors);

// Socket that receives only error frames. The radar frames go to the driver of the maker alone.
class CanErrorSocket
{
public:
  CanErrorSocket() = default;
  ~CanErrorSocket() {close();}
  CanErrorSocket(const CanErrorSocket &) = delete;
  CanErrorSocket & operator=(const CanErrorSocket &) = delete;
  std::string open(const std::string & name);   // error text, empty if it worked
  void close();
  bool is_open() const {return fd_ >= 0;}
  void read(CanErrors & errors);                // does not wait

private:
  int fd_ = -1;
};

}  // namespace rk1_radar

// SPDX-License-Identifier: Apache-2.0
#include "rk1_radar/can_link.hpp"

#include <errno.h>
#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include <fstream>

namespace rk1_radar
{

static uint64_t number(const std::string & path)
{
  std::string text;
  if (!(std::ifstream(path) >> text)) {
    return 0;
  }
  return std::stoull(text, nullptr, 0);   // flags are in hex
}

CanInterface read_can_interface(const std::string & name, const std::string & root)
{
  CanInterface c;
  const std::string dir = root + "/" + name;
  c.exists = static_cast<bool>(std::ifstream(dir + "/flags"));
  if (!c.exists) {
    return c;
  }
  try {
    c.up = (number(dir + "/flags") & IFF_UP) != 0;
    c.fd = number(dir + "/mtu") >= CANFD_MTU;
    c.rx_packets = number(dir + "/statistics/rx_packets");
    c.tx_packets = number(dir + "/statistics/tx_packets");
    c.rx_errors = number(dir + "/statistics/rx_errors");
    c.rx_dropped = number(dir + "/statistics/rx_dropped");
  } catch (const std::exception &) {
    c.exists = false;   // the interface went away while it was read
  }
  return c;
}

void count_error_frame(const can_frame & f, CanErrors & e)
{
  if (!(f.can_id & CAN_ERR_FLAG)) {
    return;
  }
  if (f.can_id & CAN_ERR_BUSOFF) {
    e.bus_off++;
    e.off_now = true;
  }
  if (f.can_id & CAN_ERR_CRTL) {
    e.overflow += (f.data[1] & (CAN_ERR_CRTL_RX_OVERFLOW | CAN_ERR_CRTL_TX_OVERFLOW)) != 0;
    e.error_passive += (f.data[1] & (CAN_ERR_CRTL_RX_PASSIVE | CAN_ERR_CRTL_TX_PASSIVE)) != 0;
  }
  e.protocol += (f.can_id & (CAN_ERR_PROT | CAN_ERR_BUSERROR)) != 0;
  e.no_ack += (f.can_id & CAN_ERR_ACK) != 0;
  if (f.can_id & CAN_ERR_RESTARTED) {
    e.restarts++;
    e.off_now = false;
  }
}

std::string CanErrorSocket::open(const std::string & name)
{
  close();
  const auto fail = [this](const std::string & call) {
      const std::string text = call + ": " + strerror(errno);
      close();
      return text;
    };
  fd_ = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
  if (fd_ < 0) {
    return fail("CAN socket");
  }
  const can_err_mask_t mask = CAN_ERR_BUSOFF | CAN_ERR_CRTL | CAN_ERR_PROT | CAN_ERR_ACK | CAN_ERR_BUSERROR | CAN_ERR_RESTARTED;
  if (setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, nullptr, 0) != 0 ||
    setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &mask, sizeof mask) != 0)
  {
    return fail("CAN filter");
  }
  sockaddr_can a{};
  a.can_family = AF_CAN;
  a.can_ifindex = static_cast<int>(if_nametoindex(name.c_str()));
  if (a.can_ifindex == 0 || ::bind(fd_, reinterpret_cast<sockaddr *>(&a), sizeof a) != 0) {
    return fail(name);
  }
  return "";
}

void CanErrorSocket::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
  }
  fd_ = -1;
}

void CanErrorSocket::read(CanErrors & errors)
{
  can_frame f;
  while (fd_ >= 0) {
    const ssize_t n = ::read(fd_, &f, sizeof f);
    if (n == static_cast<ssize_t>(sizeof f)) {
      count_error_frame(f, errors);
    } else {
      if (n < 0 && errno != EAGAIN && errno != EINTR && errno != ENETDOWN) {
        close();
      }
      return;
    }
  }
}

}  // namespace rk1_radar

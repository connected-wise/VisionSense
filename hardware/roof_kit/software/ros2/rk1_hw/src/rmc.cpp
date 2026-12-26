// SPDX-License-Identifier: Apache-2.0
#include "rk1_hw/rmc.hpp"

#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include <cmath>

namespace rk1_hw
{

static std::string angle(double deg, int width, char plus, char minus)
{
  const double a = std::fabs(deg);
  // Rounded to 1e-5 minutes first, so that 59.999999 minutes do not become 60.
  const auto units = static_cast<long long>(std::llround(a * 60.0 * 1e5));
  char buf[40];
  snprintf(buf, sizeof buf, "%0*lld%02lld.%05lld,%c", width, units / 6000000, units % 6000000 / 100000, units % 100000,
    deg < 0 ? minus : plus);
  return buf;
}

static std::string sentence(const std::string & body)
{
  unsigned sum = 0;
  for (const char c : body) {
    sum ^= static_cast<unsigned char>(c);
  }
  char tail[8];
  snprintf(tail, sizeof tail, "*%02X\r\n", sum & 0xffu);
  return "$" + body + tail;
}

std::string leap_sentence(int tai_minus_utc, bool known, int pending, bool holdover)
{
  return sentence(
    "PRK1T," + std::to_string(tai_minus_utc) + (known ? ",A," : ",V,") + std::to_string(pending) + (holdover ? ",H" : ",A"));
}

std::string rmc_sentence(const RmcData & d)
{
  const time_t s = static_cast<time_t>(d.utc_ns / 1000000000);
  const int cs = static_cast<int>(d.utc_ns % 1000000000 / 10000000);
  tm t{};
  gmtime_r(&s, &t);
  char head[64], tail[64];
  snprintf(head, sizeof head, "GNRMC,%02d%02d%02d.%02d,%c,", t.tm_hour, t.tm_min, t.tm_sec, cs, d.valid ? 'A' : 'V');
  std::string body = head;
  if (d.has_position) {
    body += angle(d.latitude, 2, 'N', 'S') + "," + angle(d.longitude, 3, 'E', 'W') + ",";
    double course = std::fmod(d.course * 180.0 / M_PI, 360.0);
    course += course < 0 ? 360.0 : 0.0;
    snprintf(tail, sizeof tail, "%.2f,%.2f,", d.speed * 3600.0 / 1852.0, course);
    body += tail;
  } else {
    body += ",,,,,,";
  }
  snprintf(tail, sizeof tail, "%02d%02d%02d,,,%c", t.tm_mday, t.tm_mon + 1, t.tm_year % 100, d.valid ? 'A' : 'N');
  body += tail;
  return sentence(body);
}

LineServer::~LineServer()
{
  for (const int c : clients_) {
    ::close(c);
  }
  if (fd_ >= 0) {
    ::close(fd_);
  }
}

std::string LineServer::open(const std::string & address, uint16_t port)
{
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  if (inet_pton(AF_INET, address.c_str(), &a.sin_addr) != 1) {
    return "bad address " + address;
  }
  fd_ = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  const int one = 1;
  if (fd_ < 0 || setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one) != 0 ||
    ::bind(fd_, reinterpret_cast<sockaddr *>(&a), sizeof a) != 0 || ::listen(fd_, 4) != 0)
  {
    const std::string why = strerror(errno);
    if (fd_ >= 0) {
      ::close(fd_);
    }
    fd_ = -1;
    return why;
  }
  socklen_t n = sizeof a;
  getsockname(fd_, reinterpret_cast<sockaddr *>(&a), &n);
  port_ = ntohs(a.sin_port);
  return "";
}

void LineServer::send(const std::string & line)
{
  if (fd_ < 0) {
    return;
  }
  for (int c; (c = ::accept4(fd_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC)) >= 0; ) {
    const int one = 1;
    setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
    clients_.push_back(c);
  }
  std::vector<int> alive;
  for (const int c : clients_) {
    // A client that does not read must not get half a line, so it is dropped.
    if (::send(c, line.data(), line.size(), MSG_DONTWAIT | MSG_NOSIGNAL) == static_cast<ssize_t>(line.size())) {
      alive.push_back(c);
    } else {
      ::close(c);
    }
  }
  clients_.swap(alive);
}

}  // namespace rk1_hw

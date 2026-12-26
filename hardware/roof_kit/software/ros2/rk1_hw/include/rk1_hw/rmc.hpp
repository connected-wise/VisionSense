// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace rk1_hw
{

struct RmcData
{
  int64_t utc_ns;           // the second of the PPS edge
  bool valid;
  bool has_position = false;
  double latitude = 0.0, longitude = 0.0;   // deg
  double speed = 0.0, course = 0.0;         // m/s, rad clockwise from north
};
// One NMEA RMC sentence with checksum and line end. ts2phc takes the number of the second from it and the edge from the PPS.
std::string rmc_sentence(const RmcData & d);

// $PRK1T,<TAI minus UTC>,<A known, V assumed>,<leap second at the next change: 1, 0 or -1>,<A locked, H holdover>*<checksum>
// A sentence of the kit. The clock service of software/linux takes the leap second offset from it when its own list is too old.
std::string leap_sentence(int tai_minus_utc, bool known, int pending, bool holdover);

// Sends lines to every client of a TCP port. No thread: new clients are taken when a line goes out.
class LineServer
{
public:
  LineServer() = default;
  ~LineServer();
  LineServer(const LineServer &) = delete;
  LineServer & operator=(const LineServer &) = delete;
  // Port 0 takes a free one. Returns the error text, empty if it worked.
  std::string open(const std::string & address, uint16_t port);
  uint16_t port() const {return port_;}
  size_t clients() const {return clients_.size();}
  void send(const std::string & line);

private:
  int fd_ = -1;
  uint16_t port_ = 0;
  std::vector<int> clients_;
};

}  // namespace rk1_hw

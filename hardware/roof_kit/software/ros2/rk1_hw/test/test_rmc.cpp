// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cmath>

#include "rk1_hw/rmc.hpp"

using rk1_hw::LineServer;
using rk1_hw::RmcData;

static std::vector<std::string> fields(const std::string & s)
{
  std::vector<std::string> out{""};
  for (const char c : s.substr(0, s.find('*'))) {
    if (c == ',') {
      out.emplace_back();
    } else {
      out.back() += c;
    }
  }
  return out;
}

static void check_sum(const std::string & s)
{
  unsigned x = 0;
  const size_t star = s.find('*');
  for (size_t i = 1; i < star; i++) {
    x ^= static_cast<unsigned char>(s[i]);
  }
  EXPECT_EQ(std::stoul(s.substr(star + 1, 2), nullptr, 16), x);
  EXPECT_EQ(s.substr(s.size() - 2), "\r\n");
}

TEST(Rmc, TimeAndDate)
{
  RmcData d{};
  d.utc_ns = 1798185600 * int64_t{1000000000};   // 2026-12-25 08:00:00
  d.valid = true;
  const auto s = rk1_hw::rmc_sentence(d);
  check_sum(s);
  const auto f = fields(s);
  ASSERT_EQ(f.size(), 13u);
  EXPECT_EQ(f[0], "$GNRMC");
  EXPECT_EQ(f[1], "080000.00");
  EXPECT_EQ(f[2], "A");
  EXPECT_EQ(f[9], "251226");
}

TEST(Rmc, Position)
{
  RmcData d{};
  d.utc_ns = 1798185600 * int64_t{1000000000};
  d.has_position = true;
  d.latitude = -48.5;
  d.longitude = 7.99999999;
  d.speed = 10.0;
  d.course = -M_PI / 2;
  const auto s = rk1_hw::rmc_sentence(d);
  check_sum(s);
  const auto f = fields(s);
  EXPECT_EQ(f[2], "V");
  EXPECT_EQ(f[3], "4830.00000");
  EXPECT_EQ(f[4], "S");
  EXPECT_EQ(f[5], "00800.00000");
  EXPECT_EQ(f[6], "E");
  EXPECT_EQ(f[7], "19.44");
  EXPECT_EQ(f[8], "270.00");
}

TEST(Rmc, LeapSentence)
{
  const auto s = rk1_hw::leap_sentence(37, true, 0, false);
  check_sum(s);
  EXPECT_EQ(fields(s), (std::vector<std::string>{"$PRK1T", "37", "A", "0", "A"}));
  EXPECT_EQ(fields(rk1_hw::leap_sentence(37, false, -1, true)), (std::vector<std::string>{"$PRK1T", "37", "V", "-1", "H"}));
}

static int client(uint16_t port)
{
  const int c = socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  EXPECT_EQ(connect(c, reinterpret_cast<sockaddr *>(&a), sizeof a), 0);
  return c;
}

TEST(LineServer, SeveralClientsAndOneThatLeaves)
{
  LineServer s;
  ASSERT_EQ(s.open("127.0.0.1", 0), "");
  const int a = client(s.port()), b = client(s.port());
  s.send("one\r\n");
  char buf[16];
  EXPECT_EQ(recv(a, buf, sizeof buf, 0), 5);
  EXPECT_EQ(recv(b, buf, sizeof buf, 0), 5);
  EXPECT_EQ(s.clients(), 2u);
  close(a);
  s.send("two\r\n");   // the first line to a closed socket may still be taken by the kernel
  usleep(20000);
  s.send("three\r\n");
  EXPECT_EQ(s.clients(), 1u);
  EXPECT_EQ(recv(b, buf, 5, MSG_WAITALL), 5);
  EXPECT_EQ(std::string(buf, 5), "two\r\n");
  close(b);
  LineServer second;
  EXPECT_NE(second.open("127.0.0.1", s.port()), "");
}

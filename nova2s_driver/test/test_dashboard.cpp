#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <algorithm>
#include <future>
#include <stdexcept>
#include <string>
#include <thread>

#include "nova2s_driver/dashboard.hpp"
#include "nova2s_driver/dashboard_link.hpp"

using namespace nova2s_driver;

TEST(Reply, ReadsTheVendorsExamples)
{
  std::string why;
  auto r = parse_reply("0,{1},MovL(pose={-500,100,200,150,0,90});", &why);
  ASSERT_TRUE(r) << why;
  EXPECT_EQ(r->values, std::vector<std::string>{"1"});

  r = parse_reply("-10000,{},Mov(-500,100,200,150,0,90);", &why);
  ASSERT_TRUE(r) << why;
  EXPECT_EQ(r->error_id, -10000);
  EXPECT_TRUE(r->values.empty());

  r = parse_reply("0,{5},RobotMode();", &why);
  ASSERT_TRUE(r) << why;
  EXPECT_EQ(r->values, std::vector<std::string>{"5"});
  EXPECT_TRUE(answers(*r, "RobotMode()"));
}

TEST(Reply, RefusesSomethingAfterTheEcho)
{
  std::string why;
  EXPECT_FALSE(parse_reply("0,{},Stop()garbage;", &why));
  EXPECT_FALSE(parse_reply("Connection refused, IP:Port has been occupied", &why));
  EXPECT_FALSE(parse_reply("x,{},Stop();", &why));
}

TEST(Reply, MatchesTheEchoNumericallyAndByName)
{
  const std::string sent =
    servoj_command({1.0, -2.5, 3.0, 0.0, 90.0, -0.0001}, 0.04, 50.0, 500.0);
  EXPECT_EQ(
    sent,
    "ServoJ(1.0000,-2.5000,3.0000,0.0000,90.0000,-0.0001,t=0.040,aheadtime=50.0,gain=500.0)");
  std::string why;
  auto r = parse_reply(
    "0,{7},ServoJ(1,-2.5,3,0,90,-0.0001,t=0.04,aheadtime=50,gain=500);", &why);
  ASSERT_TRUE(r) << why;
  EXPECT_TRUE(answers(*r, sent));
  EXPECT_EQ(queue_id_of(*r), 7u);

  auto other = parse_reply(
    "0,{7},ServoJ(1,-2.5,3,0,90.5,-0.0001,t=0.04,aheadtime=50,gain=500);", &why);
  ASSERT_TRUE(other);
  EXPECT_FALSE(answers(*other, sent));
  auto renamed = parse_reply(
    "0,{7},ServoJ(1,-2.5,3,0,90,-0.0001,t=0.04,gain=50,aheadtime=500);", &why);
  ASSERT_TRUE(renamed);
  EXPECT_FALSE(answers(*renamed, sent));
  auto stop = parse_reply("0,{},Stop();", &why);
  ASSERT_TRUE(stop);
  EXPECT_FALSE(answers(*stop, sent));
}

TEST(Reply, NumbersTooLargeAreUnreadableNotAnException)
{
  std::string why;
  EXPECT_FALSE(parse_reply("99999999999999999999,{},Stop();", &why));
  auto r = parse_reply("0,{99999999999999999999999},ServoJ(1,2,3,4,5,6);", &why);
  ASSERT_TRUE(r) << why;
  EXPECT_FALSE(queue_id_of(*r));
  r = parse_reply("0,{-3},ServoJ(1,2,3,4,5,6);", &why);
  ASSERT_TRUE(r) << why;
  EXPECT_FALSE(queue_id_of(*r));
}

TEST(Reply, ExplainsTheTwoSentencesItKnows)
{
  EXPECT_NE(
    explain_refusal("Connection refused, IP:Port has been occupied\t").find("ONE client"),
    std::string::npos);
  EXPECT_NE(explain_refusal("Control Mode Is Not Tcp").find("request_control"), std::string::npos);
  EXPECT_NE(explain_refusal("occupied, maybe").find("no reading"), std::string::npos);
  EXPECT_NE(explain_error_id(-10000).find("V4.5.0"), std::string::npos);
}

TEST(Numbers, AreReadWithoutTheLocale)
{
  EXPECT_EQ(parse_number("1.5"), 1.5);
  EXPECT_EQ(parse_number("-0.25"), -0.25);
  EXPECT_FALSE(parse_number("1,5"));
  EXPECT_FALSE(parse_number("nan"));
  EXPECT_FALSE(parse_number(""));
}

namespace
{
std::optional<std::vector<std::int32_t>> ids_in(const std::string & raw, std::size_t max = 32)
{
  std::string why;
  auto r = parse_reply(raw, &why);
  if (!r) {return std::nullopt;}
  return parse_error_ids(*r, max);
}
}  // namespace

TEST(ErrorIds, ReadsEveryIdFlatInTheRepliesOrder)
{
  // The controller's list first, then each servo's; duplicates kept.
  auto ids = ids_in("0,{[[22,7],[],[-3],[],[],[],[22]]},GetErrorID();");
  ASSERT_TRUE(ids);
  EXPECT_EQ(*ids, (std::vector<std::int32_t>{22, 7, -3, 22}));
  // As V4's document writes it, with spaces.
  ids = ids_in("0,{[[22, 7], [], [], [], [], [], [1]]},GetErrorID();");
  ASSERT_TRUE(ids);
  EXPECT_EQ(*ids, (std::vector<std::int32_t>{22, 7, 1}));
}

TEST(ErrorIds, NoAlarmIsAnEmptyListNotNothing)
{
  auto ids = ids_in("0,{[[],[],[],[],[],[],[]]},GetErrorID();");
  ASSERT_TRUE(ids);
  EXPECT_TRUE(ids->empty());
}

TEST(ErrorIds, AnythingElseIsNotRead)
{
  for (const char * raw : {
      "0,{},GetErrorID();",                           // nothing
      "0,{[22],[1]},GetErrorID();",                   // no outer list
      "0,{[[22],[1]},GetErrorID();",                  // unclosed
      "0,{[[22],[1]]]},GetErrorID();",                // closed twice
      "0,{[[[22]]]},GetErrorID();",                   // one level too deep
      "0,{[[22,]]},GetErrorID();",                    // an empty id
      "0,{[[2-2]]},GetErrorID();",                    // not a number
      "0,{[[22.5]]},GetErrorID();",                   // not an integer
      "0,{[[0x16]]},GetErrorID();",                   // not decimal
      "0,{[[22]] [[1]]},GetErrorID();",               // something after it
      "0,{[]},GetErrorID();",                         // no source at all
      "0,{[[2147483648]]},GetErrorID();",             // beyond int32
    })
  {
    EXPECT_FALSE(ids_in(raw)) << raw;
  }
  EXPECT_TRUE(ids_in("0,{[[-2147483648,2147483647]]},GetErrorID();"));
}

TEST(ErrorIds, OnlySpacesAreAllowedBetweenTheNumbersAsTheyCame)
{
  // Checked on the text as it came, not as split at the commas and trimmed (Codex, on #8,
  // round 3).
  EXPECT_FALSE(ids_in("0,{[[22,\t7]]},GetErrorID();"));
  EXPECT_FALSE(ids_in("0,{[[22,\r7]]},GetErrorID();"));
  EXPECT_FALSE(ids_in("0,{[[22],\n[7]]},GetErrorID();"));
  EXPECT_TRUE(ids_in("0,{[[22, 7], [1]]},GetErrorID();"));
}

TEST(ErrorIds, MoreThanTheMostIsNotKnownNeverCutShort)
{
  std::string list;
  for (int i = 0; i < 33; ++i) {list += (i ? "," : "") + std::to_string(i);}
  EXPECT_FALSE(ids_in("0,{[[" + list + "],[],[],[],[],[],[]]},GetErrorID();"));
  // 32 split across the controller and a servo is still 32.
  std::string a, b;
  for (int i = 0; i < 16; ++i) {
    a += (i ? "," : "") + std::to_string(i);
    b += (i ? "," : "") + std::to_string(i + 100);
  }
  auto ids = ids_in("0,{[[" + a + "],[" + b + "],[],[],[],[],[]]},GetErrorID();");
  ASSERT_TRUE(ids);
  EXPECT_EQ(ids->size(), 32u);
  EXPECT_FALSE(ids_in("0,{[[" + a + "],[" + b + ",1],[],[],[],[],[]]},GetErrorID();"));
}

namespace
{
// A command port that takes one sentence, never answers it, and then, once told, sends
// without end and never a ';'.
struct JunkServer
{
  JunkServer()
  {
    listen_fd = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = 0;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (::bind(listen_fd, reinterpret_cast<sockaddr *>(&a), sizeof(a)) != 0 ||
      ::listen(listen_fd, 1) != 0)
    {
      throw std::runtime_error("cannot listen");
    }
    socklen_t length = sizeof(a);
    ::getsockname(listen_fd, reinterpret_cast<sockaddr *>(&a), &length);
    port = ntohs(a.sin_port);
    thread = std::thread([this] {
        int c = ::accept4(listen_fd, nullptr, nullptr, SOCK_CLOEXEC);
        if (c < 0) {return;}  // end() shut the listening socket
        client_fd = c;
        char sentence[64];
        (void)::recv(c, sentence, sizeof(sentence), 0);
        while (!go && on) {std::this_thread::sleep_for(std::chrono::milliseconds(1));}
        const std::string junk(65536, 'x');
        while (on) {
          auto n = ::send(c, junk.data(), junk.size(), MSG_NOSIGNAL | MSG_DONTWAIT);
          if (n > 0) {sent_bytes += static_cast<std::size_t>(n);}
        }
        ::close(c);
      });
  }
  // The client's side is closed first (the caller's), so a blocked send ends.
  // A blocked accept() or recv() ends too: both sockets are shut first.
  void end()
  {
    // Shut before `on` is cleared: the thread closes its socket only after that.
    ::shutdown(listen_fd, SHUT_RDWR);
    const int c = client_fd.load();
    if (c >= 0) {::shutdown(c, SHUT_RDWR);}
    on = false;
    if (thread.joinable()) {thread.join();}
    ::close(listen_fd);
  }
  // Waits, at most `within`, until this many bytes are sent.
  bool sent_at_least(std::size_t bytes, std::chrono::milliseconds within) const
  {
    const auto until = std::chrono::steady_clock::now() + within;
    while (sent_bytes < bytes) {
      if (std::chrono::steady_clock::now() >= until) {return false;}
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return true;
  }
  ~JunkServer() {if (thread.joinable()) {end();}}

  int listen_fd = -1;
  std::uint16_t port = 0;
  std::atomic<bool> on{true};
  std::atomic<bool> go{false};
  std::atomic<int> client_fd{-1};
  std::atomic<std::size_t> sent_bytes{0};
  std::thread thread;
};
}  // namespace

TEST(DashboardLink, SkippingLateRepliesIsBoundedAgainstAControllerThatKeepsSending)
{
  // A reply never comes; the other end sends without end instead (Codex, on #8). Skipping must
  // take no more than its bounds and leave the link out of step.
  using namespace std::chrono_literals;
  JunkServer server;
  DashboardLink link;
  std::string why;
  ASSERT_TRUE(link.connect("127.0.0.1", server.port, 1000, &why)) << why;
  EXPECT_EQ(link.call("DI(1)", 20).outcome, DashboardLink::Outcome::kTimedOut);
  ASSERT_TRUE(link.poisoned());
  server.go = true;
  ASSERT_TRUE(server.sent_at_least(16 * DashboardLink::kSkipLateRepliesBytes, 5s));
  auto skipping = std::async(std::launch::async, [&link] {return link.skip_late_replies();});
  const bool let_go = skipping.wait_for(30ms) == std::future_status::ready;
  server.on = false;
  const std::size_t taken = skipping.get();
  const bool still_poisoned = link.poisoned();
  link.close();
  server.end();
  EXPECT_TRUE(let_go);
  EXPECT_LE(taken, DashboardLink::kSkipLateRepliesBytes);
  EXPECT_GT(taken, 0u);
  EXPECT_TRUE(still_poisoned);
}

TEST(DashboardLink, WhatPilesUpAcrossSkipsIsBoundedAndLeavesTheLinkOutOfStep)
{
  // Skipped again and again (each read at rest asks), the unread bytes must not pile up
  // without end (Codex, on #8, round 2).
  using namespace std::chrono_literals;
  JunkServer server;
  DashboardLink link;
  std::string why;
  ASSERT_TRUE(link.connect("127.0.0.1", server.port, 1000, &why)) << why;
  EXPECT_EQ(link.call("DI(1)", 20).outcome, DashboardLink::Outcome::kTimedOut);
  server.go = true;
  ASSERT_TRUE(server.sent_at_least(64 * DashboardLink::kSkipLateRepliesBytes, 5s));
  std::size_t most = 0;
  for (int i = 0; i < 40; ++i) {
    link.skip_late_replies();
    most = std::max(most, link.buffered_bytes());
  }
  const bool still_poisoned = link.poisoned();
  // Even with nothing unanswered left to wait for, only Stop() goes out on it.
  const auto refused = link.call("DI(1)", 20);
  link.close();
  server.end();
  EXPECT_LE(most, DashboardLink::kMaxBufferedBytes);
  EXPECT_TRUE(still_poisoned);
  EXPECT_EQ(refused.outcome, DashboardLink::Outcome::kNotConnected);
}

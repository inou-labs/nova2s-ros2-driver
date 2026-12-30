// The arm's own threads at real-time priority, and at ordinary priority where that is refused.
// Whether a machine allows it is its rtprio limit; the test of a refusal takes the limit away.
#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <dirent.h>
#include <sched.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "description.hpp"
#include "fake_nova2s.hpp"
#include "nova2s_driver/nova2s_system.hpp"
#include "nova2s_driver/realtime.hpp"

using namespace nova2s_driver;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using namespace std::chrono_literals;

namespace
{
// The priorities of this process's SCHED_FIFO threads, in ascending order.
std::vector<int> realtime_priorities()
{
  std::vector<int> out;
  DIR * tasks = opendir("/proc/self/task");
  if (!tasks) {return out;}
  while (const dirent * entry = readdir(tasks)) {
    const int tid = std::atoi(entry->d_name);
    if (tid <= 0 || (sched_getscheduler(tid) & ~SCHED_RESET_ON_FORK) != SCHED_FIFO) {continue;}
    sched_param param{};
    if (sched_getparam(tid, &param) == 0) {out.push_back(param.sched_priority);}
  }
  closedir(tasks);
  std::sort(out.begin(), out.end());
  return out;
}

bool allowed_here()
{
  int error = 0;
  std::thread([&] {error = make_this_thread_realtime(kFeedbackThreadPriority);}).join();
  EXPECT_TRUE(error == 0 || error == EPERM) << std::strerror(error);  // only a refusal is a skip
  return error == 0;
}

class RealtimeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    ASSERT_EQ(getrlimit(RLIMIT_RTPRIO, &limit_), 0);
    ASSERT_EQ(
      hw.on_init(description(commanding_params(fake.dashboard_port(), fake.feedback_port()))),
      CallbackReturn::SUCCESS);
    commands = hw.export_command_interfaces();
  }
  void TearDown() override {setrlimit(RLIMIT_RTPRIO, &limit_);}

  void no_realtime()
  {
    rlimit none = limit_;
    none.rlim_cur = 0;
    ASSERT_EQ(setrlimit(RLIMIT_RTPRIO, &none), 0);
  }

  // The controller manager's loop at 125 Hz, joint1 ramping at 10 deg/s.
  void follows_a_ramp()
  {
    rclcpp::Time time(0, 0, RCL_STEADY_TIME);
    rclcpp::Duration period(0, 8000000);
    auto next = std::chrono::steady_clock::now();
    for (int i = 0; i < 50; ++i) {
      ASSERT_EQ(hw.read(time, period), return_type::OK) << hw.fault();
      commands[0].set_value(0.08 * i * 3.14159265358979323846 / 180.0);
      ASSERT_EQ(hw.write(time, period), return_type::OK) << hw.fault();
      next += 8ms;
      std::this_thread::sleep_until(next);
    }
    EXPECT_GE(fake.count("ServoJ"), 4u);
  }

  FakeNova2s fake;
  Nova2sSystem hw;
  std::vector<hardware_interface::CommandInterface> commands;
  rclcpp_lifecycle::State state;
  rlimit limit_{};
};
}  // namespace

TEST(Realtime, StaysBelowTheControlLoopAndTheInterruptThreads)
{
  EXPECT_LT(kServoThreadPriority, kFeedbackThreadPriority);
  EXPECT_LT(kFeedbackThreadPriority, 50);
}

TEST_F(RealtimeTest, OnlyTheReaderAndTheServoThreadAreRealtimeAndOnlyWhileTheyRun)
{
  if (!allowed_here()) {GTEST_SKIP() << "real-time priority is not allowed here";}
  ASSERT_EQ(hw.on_configure(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(realtime_priorities(), std::vector<int>{kFeedbackThreadPriority});
  ASSERT_EQ(hw.on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(
    realtime_priorities(), (std::vector<int>{kServoThreadPriority, kFeedbackThreadPriority}));
  follows_a_ramp();
  EXPECT_EQ(hw.on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(fake.count("Stop"), 1u);
  EXPECT_EQ(realtime_priorities(), std::vector<int>{kFeedbackThreadPriority});
  EXPECT_EQ(hw.on_cleanup(state), CallbackReturn::SUCCESS);
  EXPECT_TRUE(realtime_priorities().empty());
}

TEST_F(RealtimeTest, RefusedTheArmWorksAtOrdinaryPriority)
{
  no_realtime();
  if (allowed_here()) {GTEST_SKIP() << "allowed whatever the limit is (CAP_SYS_NICE)";}
  ASSERT_EQ(hw.on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_TRUE(realtime_priorities().empty());
  follows_a_ramp();
  EXPECT_EQ(hw.on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(fake.count("Stop"), 1u);
}

TEST_F(RealtimeTest, AReaderNotAskedForItStaysOrdinary)
{
  FeedbackReader reader;
  std::string why;
  ASSERT_TRUE(reader.start("127.0.0.1", fake.feedback_port(), 1000, &why)) << why;
  EXPECT_EQ(reader.realtime_error(), 0);
  EXPECT_TRUE(realtime_priorities().empty());
}

TEST(Realtime, TheHolderOfTheLockIsRaisedToWhoeverWaitsForIt)
{
  InheritingMutex mutex;
  if (!allowed_here()) {GTEST_SKIP() << "real-time priority is not allowed here";}
  std::atomic<bool> held{false};
  std::atomic<bool> done{false};
  std::atomic<int> holder{0};
  std::thread low([&] {
      make_this_thread_realtime(kServoThreadPriority);
      holder = static_cast<int>(::gettid());
      std::lock_guard<InheritingMutex> lock(mutex);
      held = true;
      while (!done) {std::this_thread::sleep_for(1ms);}
    });
  while (!held) {std::this_thread::sleep_for(1ms);}
  std::thread high([&] {
      make_this_thread_realtime(49);
      std::lock_guard<InheritingMutex> lock(mutex);
    });
  std::this_thread::sleep_for(50ms);
  // The 18th field of stat is the priority in effect: -1 - rt_priority.
  std::ifstream stat("/proc/self/task/" + std::to_string(holder.load()) + "/stat");
  std::string line;
  std::getline(stat, line);
  std::istringstream rest(line.substr(line.rfind(')') + 2));
  std::string field;
  for (int i = 3; i <= 18; ++i) {rest >> field;}
  done = true;
  low.join();
  high.join();
  EXPECT_EQ(field, "-50");
}

TEST(Realtime, AFloodOnTheFeedbackPortDoesNotKeepTheReaderRunning)
{
  // A peer that sends without end. The reader must rest, say nothing of it as the present, and stop.
  const int server = ::socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  ASSERT_EQ(::bind(server, reinterpret_cast<sockaddr *>(&address), sizeof(address)), 0);
  ASSERT_EQ(::listen(server, 1), 0);
  socklen_t size = sizeof(address);
  ::getsockname(server, reinterpret_cast<sockaddr *>(&address), &size);
  std::atomic<bool> on{true};
  std::thread flood([&] {
      const int peer = ::accept(server, nullptr, nullptr);
      const std::vector<char> bytes(1 << 20, 0);
      while (on) {::send(peer, bytes.data(), bytes.size(), MSG_NOSIGNAL | MSG_DONTWAIT);}
      ::close(peer);
    });
  FeedbackReader reader;
  std::string why;
  ASSERT_TRUE(reader.start("127.0.0.1", ntohs(address.sin_port), 1000, &why)) << why;
  auto voluntary = [] {
      // Sleeps of every thread but this and the flood's: the reader's rests.
      std::uint64_t most = 0;
      DIR * tasks = opendir("/proc/self/task");
      while (const dirent * entry = readdir(tasks)) {
        const int tid = std::atoi(entry->d_name);
        if (tid <= 0 || tid == static_cast<int>(::gettid())) {continue;}
        std::ifstream status("/proc/self/task/" + std::string(entry->d_name) + "/status");
        std::string line;
        while (std::getline(status, line)) {
          if (line.rfind("voluntary_ctxt_switches:", 0) == 0) {
            most = std::max<std::uint64_t>(most, std::stoull(line.substr(24)));
          }
        }
      }
      closedir(tasks);
      return most;
    };
  const auto before = voluntary();
  std::this_thread::sleep_for(500ms);
  EXPECT_GE(voluntary() - before, 40u);  // about one in 5 ms
  EXPECT_FALSE(reader.latest());
  const auto began = std::chrono::steady_clock::now();
  reader.stop();
  EXPECT_LT(std::chrono::steady_clock::now() - began, 200ms);
  on = false;
  flood.join();
  ::close(server);
}

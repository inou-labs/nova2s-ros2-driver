// The record of how long 30004 was silent, against the fake controller only.
#include <fcntl.h>
#include <gtest/gtest.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "fake_nova2s.hpp"
#include "nova2s_driver/feedback_reader.hpp"
#include "nova2s_driver/gap_reporter.hpp"

using namespace nova2s_driver;
using namespace std::chrono_literals;

namespace
{
class Lines
{
public:
  GapReporter::Say say()
  {
    return [this](const std::string & line) {
             std::lock_guard<std::mutex> lock(mutex_);
             lines_.push_back(line);
           };
  }
  std::vector<std::string> all() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return lines_;
  }

private:
  mutable std::mutex mutex_;
  std::vector<std::string> lines_;
};

bool within(std::chrono::milliseconds limit, const std::function<bool()> & seen)
{
  const auto deadline = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < deadline) {
    if (seen()) {return true;}
    std::this_thread::sleep_for(2ms);
  }
  return seen();
}
}  // namespace

TEST(FeedbackGap, ASilenceThatEndsIsSaidWithItsLength)
{
  FakeNova2s fake;
  Lines lines;
  FeedbackReader reader;
  std::string why;
  ASSERT_TRUE(reader.start("127.0.0.1", fake.feedback_port(), 300, &why, 50, lines.say())) << why;
  ASSERT_TRUE(within(500ms, [&] {return reader.packets() > 5;}));
  fake.knobs.feedback_paused = true;
  std::this_thread::sleep_for(20ms);
  const auto packets = reader.packets();
  std::this_thread::sleep_for(180ms);
  ASSERT_EQ(reader.packets(), packets);
  // Not said while it lasts: its length is not known yet.
  for (const auto & l : lines.all()) {
    double ms = 0.0;
    ASSERT_EQ(std::sscanf(l.c_str(), "30004 was silent for %lf", &ms), 1) << l;
    EXPECT_LT(ms, 150.0) << l;
  }
  fake.knobs.feedback_paused = false;
  double longest = 0.0;
  double late = -1.0;
  EXPECT_TRUE(within(3s, [&] {
      for (const auto & l : lines.all()) {
        double ms = 0.0;
        double by = 0.0;
        if (std::sscanf(
            l.c_str(), "30004 was silent for %lf ms (the reading thread was away for at least %lf",
            &ms, &by) == 2 && ms > longest)
        {
          longest = ms;
          late = by;
        }
      }
      return longest >= 190.0;
    }));
  EXPECT_LT(longest, 600.0);
  // The thread was looking all along: the silence is not this machine's.
  EXPECT_GE(late, 0.0);
  EXPECT_LT(late, longest / 2);
}

TEST(FeedbackGap, ASilenceThatNeverEndsIsSaidWhenTheConnectionIsClosed)
{
  FakeNova2s fake;
  Lines lines;
  FeedbackReader reader;
  std::string why;
  ASSERT_TRUE(reader.start("127.0.0.1", fake.feedback_port(), 300, &why, 50, lines.say())) << why;
  ASSERT_TRUE(within(500ms, [&] {return reader.packets() > 5;}));
  fake.knobs.feedback_paused = true;
  std::this_thread::sleep_for(150ms);
  reader.stop();
  const auto said = lines.all();
  ASSERT_FALSE(said.empty());
  EXPECT_NE(said.back().find("had been silent for"), std::string::npos) << said.back();
}

TEST(FeedbackGap, ALogThatBlocksDoesNotHoldUpTheReading)
{
  FakeNova2s fake;
  std::atomic<bool> writing{false};
  std::atomic<bool> release{false};
  FeedbackReader reader;
  // Released on a failed ASSERT too, before the reader's end waits for the write.
  struct Release
  {
    std::atomic<bool> & flag;
    ~Release() {flag = true;}
  } release_at_the_end{release};
  std::string why;
  ASSERT_TRUE(
    reader.start(
      "127.0.0.1", fake.feedback_port(), 300, &why, 50, [&](const std::string &) {
        writing = true;
        while (!release) {std::this_thread::sleep_for(1ms);}
      })) << why;
  ASSERT_TRUE(within(500ms, [&] {return reader.packets() > 5;}));
  fake.knobs.feedback_paused = true;
  std::this_thread::sleep_for(100ms);
  fake.knobs.feedback_paused = false;
  EXPECT_TRUE(within(1s, [&] {return writing.load();}));
  const auto before = reader.packets();
  EXPECT_TRUE(within(1s, [&] {return reader.packets() > before + 20;}));
}

TEST(FeedbackGap, GapsCloseTogetherAreSaidAsOneLine)
{
  Lines lines;
  GapReporter gaps;
  gaps.start(lines.say(), 10s);
  gaps.add(FeedbackGap{40.0, 1.0, 1.0, true});
  ASSERT_TRUE(within(1s, [&] {return lines.all().size() == 1;}));
  gaps.add(FeedbackGap{35.0, 0.0, 1.0, true});
  gaps.add(FeedbackGap{90.0, 60.0, 11.0, true});
  while (!gaps.try_add(FeedbackGap{31.0, 0.0, 1.0, true}, 2)) {}
  gaps.stop();  // what is left is said before the thread ends, without the 10 s
  const auto said = lines.all();
  ASSERT_EQ(said.size(), 2u);
  EXPECT_EQ(
    said[0], "30004 was silent for 40 ms (the reading thread was away for at least 1 ms of it; "
    "1.0 packets came at once after it)");
  EXPECT_NE(said[1].find("silent for 90 ms"), std::string::npos) << said[1];
  EXPECT_NE(said[1].find("away for at least 60 ms of it; 11.0 packets"), std::string::npos) << said[1];
  EXPECT_NE(said[1].find("the longest of 4 silences"), std::string::npos) << said[1];
}

TEST(FeedbackGap, TheSilenceAtTheCloseIsSaidBesideALongerOneBefore)
{
  Lines lines;
  GapReporter gaps;
  gaps.start(lines.say(), 10s);
  gaps.add(FeedbackGap{40.0, 0.0, 1.0, true});
  ASSERT_TRUE(within(1s, [&] {return lines.all().size() == 1;}));
  gaps.add(FeedbackGap{200.0, 0.0, 1.0, true});
  gaps.add(FeedbackGap{80.0, 0.0, 0.0, false});
  gaps.stop();
  const auto said = lines.all();
  ASSERT_EQ(said.size(), 3u);
  EXPECT_NE(said[1].find("silent for 200 ms"), std::string::npos) << said[1];
  EXPECT_NE(said[2].find("had been silent for 80 ms"), std::string::npos) << said[2];
}

TEST(FeedbackGap, AFullPipeDropsTheLineInsteadOfHoldingTheThread)
{
  int fds[2];
  ASSERT_EQ(::pipe(fds), 0);
  EXPECT_TRUE(write_line_within(fds[1], "a line\n", 50));
  char read_back[16] = {};
  EXPECT_EQ(::read(fds[0], read_back, sizeof(read_back)), 7);
  EXPECT_STREQ(read_back, "a line\n");
  ASSERT_EQ(::fcntl(fds[1], F_SETFL, O_NONBLOCK), 0);
  while (::write(fds[1], "x", 1) == 1) {}
  ASSERT_EQ(::fcntl(fds[1], F_SETFL, 0), 0);  // blocking, as stderr is
  const auto began = std::chrono::steady_clock::now();
  EXPECT_FALSE(write_line_within(fds[1], "a line\n", 50));
  EXPECT_LT(std::chrono::steady_clock::now() - began, 1s);
  // The pipe itself is as it was: its other writers still block.
  EXPECT_EQ(::fcntl(fds[1], F_GETFL) & O_NONBLOCK, 0);
  // The reader gone: dropped, and the process lives.
  ::close(fds[0]);
  EXPECT_FALSE(write_line_within(fds[1], "a line\n", 50));
  ::close(fds[1]);
}

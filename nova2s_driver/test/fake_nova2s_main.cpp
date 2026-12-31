// The fake controller on its own, for bringing the whole ROS side up without an arm. TEST ONLY.
//   fake_nova2s_server [dashboard_port] [feedback_port]   (defaults 29999 30004, on 127.0.0.1)
// SIGUSR1 raises an alarm, as at the pendant; GetErrorID() then answers with the text between
// the braces in NOVA2S_FAKE_ERROR_ID_REPLY if it is set (e.g. "[[22,7],[],[22],[],[],[],[]]").
// A ClearError() clears it. SIGUSR2 makes the tool unreadable: Tool[0] is sent as NaN from then on.
// SIGHUP presses the drag button on the arm: into drag, and joint 1 is then moved 3 degrees by
// hand; again, out of drag.
#include <csignal>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <thread>

#include "fake_nova2s.hpp"

namespace
{
volatile std::sig_atomic_t quit = 0;
volatile std::sig_atomic_t alarm_asked = 0;
volatile std::sig_atomic_t tool_garble_asked = 0;
volatile std::sig_atomic_t drag_button_asked = 0;
void on_signal(int) {quit = 1;}
void on_alarm_signal(int) {alarm_asked = 1;}
void on_tool_signal(int) {tool_garble_asked = 1;}
void on_drag_signal(int) {drag_button_asked = 1;}
}

int main(int argc, char ** argv)
{
  const auto dashboard = static_cast<std::uint16_t>(argc > 1 ? std::atoi(argv[1]) : 29999);
  const auto feedback = static_cast<std::uint16_t>(argc > 2 ? std::atoi(argv[2]) : 30004);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  std::signal(SIGUSR1, on_alarm_signal);
  std::signal(SIGUSR2, on_tool_signal);
  std::signal(SIGHUP, on_drag_signal);
  nova2s_driver::FakeNova2s fake(dashboard, feedback);
  std::printf(
    "FAKE Nova 2s (not a robot) on 127.0.0.1: commands %u, feedback %u\n",
    fake.dashboard_port(), fake.feedback_port());
  std::fflush(stdout);
  std::size_t seen = 0;
  while (!quit) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    if (alarm_asked) {
      alarm_asked = 0;
      if (const char * reply = std::getenv("NOVA2S_FAKE_ERROR_ID_REPLY")) {
        fake.set_error_id_reply(reply);
      }
      fake.raise_alarm();
      std::printf("fake: alarm raised\n");
    }
    if (drag_button_asked) {
      drag_button_asked = 0;
      const bool begin = fake.robot_mode() != 6;
      fake.set_dragging(begin);
      if (begin) {
        auto q = fake.q_deg();
        q[0] += 3.0;
        fake.move_by_itself(q, 0.5);
      }
      std::printf("fake: drag button, %s\n", begin ? "into drag" : "out of drag");
    }
    if (tool_garble_asked) {
      tool_garble_asked = 0;
      nova2s_driver::FakeNova2s::Tool tool;
      tool.position_mm[0] = std::nan("");
      fake.set_tool(tool);
      std::printf("fake: tool unreadable (Tool[0] NaN)\n");
    }
    auto sentences = fake.sentences();
    for (; seen < sentences.size(); ++seen) {
      if (sentences[seen].rfind("ServoJ(", 0) != 0) {
        std::printf("fake got: %s\n", sentences[seen].c_str());
      }
    }
    std::fflush(stdout);
  }
  std::printf("fake: %zu ServoJ in all\n", fake.count("ServoJ"));
  return 0;
}

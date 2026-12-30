// Real-time priority for the arm's own threads (2026-12-30): the one that sends ServoJ and the
// one that reads 30004. At ordinary priority they queue for a CPU behind whatever else this
// machine runs (cameras, a page), though the controller manager's loop does not.
#ifndef NOVA2S_DRIVER__REALTIME_HPP_
#define NOVA2S_DRIVER__REALTIME_HPP_

namespace nova2s_driver
{

// SCHED_FIFO. Below 50, which the controller manager's loop and the kernel's interrupt threads
// (the network's too, on a PREEMPT_RT kernel) have: neither may wait for these. The reader
// above the sender: a ServoJ is judged from the newest packet.
constexpr int kFeedbackThreadPriority = 46;
constexpr int kServoThreadPriority = 45;

// Puts the calling thread at SCHED_FIFO `priority`. 0, or the errno it was refused with (EPERM:
// no rtprio limit nor CAP_SYS_NICE), the thread then left as it was. A thread or process it
// starts is of ordinary priority.
int make_this_thread_realtime(int priority);

}  // namespace nova2s_driver

#endif  // NOVA2S_DRIVER__REALTIME_HPP_

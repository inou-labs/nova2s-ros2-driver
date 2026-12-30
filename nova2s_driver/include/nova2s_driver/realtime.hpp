// Real-time priority for the arm's own threads (2026-12-30): the one that sends ServoJ and the
// one that reads 30004. At ordinary priority they queue for a CPU behind whatever else this
// machine runs (cameras, a page), though the controller manager's loop does not.
#ifndef NOVA2S_DRIVER__REALTIME_HPP_
#define NOVA2S_DRIVER__REALTIME_HPP_

#include <pthread.h>

namespace nova2s_driver
{

// SCHED_FIFO. Below 50, which the controller manager's loop and the kernel's interrupt threads
// (the network's too, on a PREEMPT_RT kernel) have: neither may wait for these. The sender
// above the reader: bytes that never stop coming must not keep a ServoJ or a Stop() from going out
// (Codex review, 2026-12-30). It runs briefly, once a servo period.
constexpr int kServoThreadPriority = 46;
constexpr int kFeedbackThreadPriority = 45;

// Puts the calling thread at SCHED_FIFO `priority`. 0, or the errno it was refused with (EPERM:
// no rtprio limit nor CAP_SYS_NICE), the thread then left as it was. A thread or process it
// starts is of ordinary priority.
int make_this_thread_realtime(int priority);

// A std::mutex whose holder runs at the priority of whoever waits for it. For what the controller
// manager's loop takes too: with a std::mutex, a holder pushed aside by a thread between the two
// would keep the loop waiting for that thread as well (Codex review, 2026-12-30).
class InheritingMutex
{
public:
  InheritingMutex();
  ~InheritingMutex() {pthread_mutex_destroy(&mutex_);}
  InheritingMutex(const InheritingMutex &) = delete;
  InheritingMutex & operator=(const InheritingMutex &) = delete;
  void lock();
  bool try_lock() {return pthread_mutex_trylock(&mutex_) == 0;}
  void unlock() {pthread_mutex_unlock(&mutex_);}
  pthread_mutex_t * native_handle() {return &mutex_;}

private:
  pthread_mutex_t mutex_;
};

}  // namespace nova2s_driver

#endif  // NOVA2S_DRIVER__REALTIME_HPP_

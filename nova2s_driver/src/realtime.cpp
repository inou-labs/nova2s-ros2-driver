#include "nova2s_driver/realtime.hpp"

#include <pthread.h>
#include <sched.h>

namespace nova2s_driver
{

int make_this_thread_realtime(int priority)
{
  sched_param param{};
  param.sched_priority = priority;
  return pthread_setschedparam(pthread_self(), SCHED_FIFO | SCHED_RESET_ON_FORK, &param);
}

}  // namespace nova2s_driver

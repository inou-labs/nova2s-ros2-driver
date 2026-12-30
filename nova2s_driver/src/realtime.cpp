#include "nova2s_driver/realtime.hpp"

#include <pthread.h>
#include <sched.h>

#include <system_error>

namespace nova2s_driver
{

int make_this_thread_realtime(int priority)
{
  sched_param param{};
  param.sched_priority = priority;
  return pthread_setschedparam(pthread_self(), SCHED_FIFO | SCHED_RESET_ON_FORK, &param);
}

InheritingMutex::InheritingMutex()
{
  pthread_mutexattr_t attributes;
  int error = pthread_mutexattr_init(&attributes);
  if (error == 0) {
    error = pthread_mutexattr_setprotocol(&attributes, PTHREAD_PRIO_INHERIT);
    if (error == 0) {error = pthread_mutex_init(&mutex_, &attributes);}
    pthread_mutexattr_destroy(&attributes);
  }
  if (error != 0) {throw std::system_error(error, std::generic_category(), "InheritingMutex");}
}

void InheritingMutex::lock()
{
  const int error = pthread_mutex_lock(&mutex_);
  if (error != 0) {throw std::system_error(error, std::generic_category(), "InheritingMutex");}
}

}  // namespace nova2s_driver

#include "nova2s_driver/arm_fault.hpp"

#include <map>
#include <mutex>
#include <string>
#include <utility>

namespace nova2s_driver
{

std::shared_ptr<ArmFaultRecord> arm_fault_for(const std::string & host, std::uint16_t port)
{
  static std::mutex registry_mutex;
  static std::map<std::pair<std::string, std::uint16_t>, std::shared_ptr<ArmFaultRecord>> registry;
  std::lock_guard<std::mutex> lock(registry_mutex);
  auto & slot = registry[{host, port}];
  if (!slot) {slot = std::make_shared<ArmFaultRecord>();}
  return slot;
}

}  // namespace nova2s_driver

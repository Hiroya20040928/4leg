#pragma once

#ifndef HARDWARE_ENABLE
#define HARDWARE_ENABLE 0
#endif

namespace a1_lateral_recovery {

inline void assertHardwareDisabledByDefault() {
  static_assert(HARDWARE_ENABLE == 0, "Hardware transmission is disabled in this repository state.");
}

}  // namespace a1_lateral_recovery


/**
 * Author:    Andrea Casalino
 * Created:   16.02.2021
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#include <MT-RRT/SpinLock.h>

namespace mt_rrt {
void Spinlock::lock() noexcept {
  // Spin until test_and_set returns false (meaning we acquired the lock)
  while (flag_.test_and_set(std::memory_order_acquire)) {
// Optional: CPU hint to reduce power consumption and pipeline contention
#if defined(__x86_64__) || defined(_M_X64)
    __builtin_ia32_pause();
#elif defined(__aarch64__)
    asm volatile("yield" ::: "memory");
#endif
  }
}
} // namespace mt_rrt

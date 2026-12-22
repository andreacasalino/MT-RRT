/**
 * Author:    Andrea Casalino
 * Created:   16.02.2021
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <atomic>
#include <mutex>

namespace mt_rrt {
class Spinlock {
public:
  void lock() noexcept;

  bool try_lock() noexcept {
    return !flag_.test_and_set(std::memory_order_acquire);
  }

  void unlock() noexcept { flag_.clear(std::memory_order_release); }

private:
  // Default-initialized to clear (false) since C++20;
  // use ATOMIC_FLAG_INIT in C++11/14/17
  std::atomic_flag flag_ = ATOMIC_FLAG_INIT;
};
} // namespace mt_rrt

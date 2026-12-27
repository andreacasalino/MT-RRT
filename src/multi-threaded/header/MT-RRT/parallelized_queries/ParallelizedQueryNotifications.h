/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Threads.h>

#include <atomic>
#include <thread>
#include <vector>

namespace mt_rrt::parallelized_queries {
class ParallelizedQueryNotifications {
public:
  ParallelizedQueryNotifications(Threads threads);

  ~ParallelizedQueryNotifications() { delete[] main_signals_; }

  ParallelizedQueryNotifications(const ParallelizedQueryNotifications &) =
      delete;
  ParallelizedQueryNotifications &
  operator=(const ParallelizedQueryNotifications &) = delete;
  ParallelizedQueryNotifications(ParallelizedQueryNotifications &&) = delete;
  ParallelizedQueryNotifications &
  operator=(ParallelizedQueryNotifications &&) = delete;

  struct ScopedActivation {
    // notify workers new queries are ready to be processed
    ScopedActivation(ParallelizedQueryNotifications &src, std::uint16_t signal);

    // wait for all workers to have completed
    ~ScopedActivation();

  private:
    ParallelizedQueryNotifications &src_;
  };
  ScopedActivation activate(std::uint16_t signal) noexcept {
    return {*this, signal};
  }

  template <typename Work>
  std::jthread spawnWorker(std::size_t thread_id, Work &&work) {
    return std::jthread{[thread_id = thread_id, w = std::forward<Work>(work),
                         this](std::stop_token token) {
      while (!token.stop_requested()) {
        auto &slot = main_signals_[thread_id - 1];
        auto val = slot.load(std::memory_order_acquire);
        if (0 < val) {
          slot.store(0, std::memory_order_acquire);
          w(val);
          incrementCount_();
        }
      }
    }};
  }

  const Threads participants;

private:
  std::atomic<std::uint16_t> *main_signals_;

  void incrementCount_() noexcept {
    done_counters_.fetch_add(1, std::memory_order_release);
  }

  // Why not std::barrier ? Simply cause the arrive and wait is not
  // implemented as a busy wait!
  std::atomic<std::size_t> done_counters_{0};
};
} // namespace mt_rrt::parallelized_queries

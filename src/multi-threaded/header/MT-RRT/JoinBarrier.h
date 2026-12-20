/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Threads.h>

#include <atomic>

namespace mt_rrt {
// Why not std::barrier ? Simply cause the arrive and wait is not implemented as
// a busy wait!
class JoinBarrier {
public:
  JoinBarrier(Threads participants);

  void arriveAndWait() noexcept;

  void arrive() noexcept {
    generations_.fetch_add(1, std::memory_order_seq_cst);
  }

  std::size_t size() const noexcept { return participants_; }

private:
  std::size_t participants_;
  std::atomic<std::size_t> generations_{0};
};
} // namespace mt_rrt

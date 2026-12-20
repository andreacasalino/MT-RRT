/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#include <MT-RRT/ParallelizedQueryNotifications.h>

namespace mt_rrt::parallelized_queries {
ParallelizedQueryNotifications::ParallelizedQueryNotifications(Threads threads)
    : participants{threads} {
  main_signals_.resize(participants.get() - 1, false);
}

ParallelizedQueryNotifications::ScopedActivation::ScopedActivation(
    ParallelizedQueryNotifications &src, std::uint16_t signal)
    : src_{src} {
  for (auto &flag : src_.main_signals_) {
    flag.store(signal, std::memory_order_acquire);
  }
}

ParallelizedQueryNotifications::ScopedActivation::~ScopedActivation() {
  src_.incrementCount_();
  while (src_.done_counters_.load(std::memory_order_seq_cst) %
             src_.participants.get() !=
         0) {
  }
}
} // namespace mt_rrt::parallelized_queries

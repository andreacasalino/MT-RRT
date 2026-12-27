/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#include <MT-RRT/parallelized_queries/ParallelizedQueryNotifications.h>

#include <span>

namespace mt_rrt::parallelized_queries {
ParallelizedQueryNotifications::ParallelizedQueryNotifications(Threads threads)
    : participants{threads} {
  main_signals_ = new std::atomic<std::uint16_t>[participants.get() - 1];
  for (std::size_t t = 1; t < threads.get(); ++t) {
    main_signals_[t - 1] = 0;
  }
}

ParallelizedQueryNotifications::ScopedActivation::ScopedActivation(
    ParallelizedQueryNotifications &src, std::uint16_t signal)
    : src_{src} {
  std::size_t len = src_.participants.get();
  len -= 1;
  std::span<std::atomic<std::uint16_t>> signals{src_.main_signals_, len};
  for (auto &flag : signals) {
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

/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Limited.h>
#include <MT-RRT/Problem.h>
#include <MT-RRT/Threads.h>

#include <optional>
#include <thread>
#include <vector>

namespace mt_rrt {
template <IsProblem P> class MultiThreadedPlanner {
public:
  /**
   * @brief number of threads assumed to be the maximum possible ones allowed by
   * the hosting machine
   */
  MultiThreadedPlanner(P problem)
      : MultiThreadedPlanner{std::move(problem), max_threads_available()} {}

  MultiThreadedPlanner(P problem, Threads threads) : threads_{threads} {
    auto &front = slots_.emplace_back();
    front->problem = std::move(problem);
  }

  void setThreads(const Threads &threads_to_use) {
    threads_.set(threads_to_use);
  }

  auto getThreads() const { return threads_; };

protected:
  template <typename Pred> void spawnWorkers(Pred work) {
    std::vector<std::jthread> extra_workers;
    for (std::uint16_t t = 1; t < threads_.get(); ++t) {
      extra_workers.emplace_back(
          [&](std::stop_token token) { work(t, token, getSlot(t)); });
    }
    std::stop_token fake;
    work(0, fake, getSlot(0));
  }

  P &getSlot(std::size_t index) {
    while (slots_.size() <= index) {
      slots_.emplace_back().problem = ;
    }
    if (!res.has_value()) {
      auto &slot = slots_[index]->problem.emplace();
      slot.connector = slots_.begin()->connector->copy();
      slot.sampler = slots_.begin()->sampler->copy();
      slot.gamma = slots_.begin()->gamma;
    }
    return slots_[index]->problem;
  }

private:
  Threads threads_;

  struct alignas(CACHE_LINE_SIZE) ProblemSlot {
    std::optional<P> problem;
  };
  std::vector<ProblemSlot> slots_;
};
} // namespace mt_rrt

/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/MultiThreadedPlanner.h>
#include <MT-RRT/TreeBase.h>
#include <MT-RRT/Utils.h>

#include <atomic>
#include <memory>
#include <optional>
#include <stop_token>
#include <thread>

namespace mt_rrt {
namespace detail {
template <typename P>
void parallel_job(P pred, TreeBaseIterator it, std::size_t th_id,
                  std::size_t group_size) {
  std::size_t index{0};
  for_each_nodes(std::move(it), [&](const Node *next) {
    if (index % group_size == th_id) {
      pred(next);
    }
    index += 1;
  });
}

template <Connector C>
void parallel_nearest_neighbour(NearestNeighbour &result, TreeBaseIterator it,
                                std::size_t th_id, std::size_t group_size,
                                C &connector) {
  parallel_job([&](const Node *node) { result.update(node, connector); },
               std::move(it), th_id, group_size);
}

template <Connector C>
void parallel_near_set(NearSetHandler &result, TreeBaseIterator it,
                       std::size_t th_id, std::size_t group_size,
                       C &connector) {
  parallel_job([&](const Node *node) { result.tryAdd(node, connector); },
               std::move(it), th_id, group_size);
}
} // namespace detail

template <Connector C> class QueryWorkers {
public:
  QueryWorkers(std::vector<C *> &connectors,
               std::vector<std::vector<NearSetElement>> &buffers);

  template <typename... Qs> std::jthread spawnWorkers() {
    for (std::size_t w = 0; w < connectors_.size(); ++w) {
      workers_.emplace_back([w = w](std::stop_token token) {
        while (!token.stop_requested()) {
          (this->template try_process<Q>(w + 1), ...);
        }
      });
    }
  }

  template <typename Q> void push(Q q, TreeBaseIterator it);

  template <typename Q, typename A>
  void waitAndAggregate(Q &main_result, A aggregator);

  std::size_t poolSize() const { return workers_.size(); }

private:
  template <typename Q> struct alignas(CACHE_LINE_SIZE) Slot {
    Q *try_pop() { return ptr.exchange(nullptr, std::memory_order_acquire); }

    TreeBaseIterator iter;
    std::optional<Q> slot;
    std::atomic<Q *> ptr{nullptr};
  };

  template <typename Q> void try_process(std::size_t th_id) {
    if constexpr (std::is_same_v<Q, NearestNeighbour>) {
      auto *ptr = nn_[th_id - 1].try_pop();
      if (ptr) {
        detail::parallel_nearest_neighbour(*ptr, nn_[th_id - 1].iter, th_id,
                                           workers_.size() + 1);
        done_.fetch_add(1, std::memory_order_release);
      }
    } else {
      auto *ptr = ns_[th_id - 1].try_pop();
      if (ptr) {
        detail::parallel_near_set(*ptr, ns_[th_id - 1].iter, th_id,
                                  workers_.size() + 1);
        done_.fetch_add(1, std::memory_order_release);
      }
    }
  }

  std::atomic<std::uint16_t> done_{0};

  std::vector<std::unique_ptr<C>>
      &connectors_; // align connector slot as cache line ?

  std::size_t workers_index_{0};
  std::vector<std::jthread> workers_;

  std::vector<Slot<NearestNeighbour>> nn_;

  std::vector<std::vector<NearSetElement>> &ns_buffers_;
  std::vector<Slot<NearSetHandler>> ns_;
};

template <Connector C> class ParallelizedQueriesTree : public TreeBase {
public:
  ParallelizedQueriesTree(std::span<const float> root,
                          QueryWorkers<C> &workers);

  NearestNeighbour nearestNeighbour(std::span<const float> state,
                                    C &main_connector) {
    workers_.push(NearestNeighbour{state});
    NearestNeighbour res{state};
    detail::parallel_nearest_neighbour(res, iter(), 0, workers_.poolSize());
    workers_.waitAndAggregate(res, ...);
    return res;
  }

  void nearSet(NearSetHandler &recipient, C &main_connector) {
    workers_.push(recipient);
    detail::parallel_near_set(recipient, iter(), 0, workers_.poolSize());
    workers_.waitAndAggregate(recipient, ...);
  }

private:
  QueryWorkers<C> &workers_;
};

/**
 * @brief Approach described at Section "Parallelization of the query
 * activities" of the documentation
 */
template <Connector C, Sampler S>
class ParallelizedQueriesPlanner : public MultiThreadedPlanner<C, S> {
public:
  using MultiThreadedPlanner<C, S>::MultiThreadedPlanner;

  template <bool Diagnostics>
  void solve(PlannerSolution<Diagnostics> &recipient,
             ProblemParameters parameters, std::span<const float> start,
             std::span<const float> end) {

    // TODO code cloned from standard planner
    auto solve_ = [&](auto extender) {
      recipient.iterations = extend_many(extender);
      recipient.solution = extender.materializeBestSolution();
      if constexpr (Diagnostics) {
        extender.dumpDiagnostics(recipient.diagnostics);
      }
    };

    switch (parameters.strategy) {
    case ExpansionStrategy::Single:
    case ExpansionStrategy::Star:
      ParallelizedQueriesTree t{start, getThreads()};
      solve_(ExtenderSingle{problem_, parameters, end, t});
      break;
    case ExpansionStrategy::Bidir:
      solve_(ExtenderBidirectional{problem_, parameters, TreeBase{start},
                                   TreeBase{end}});
      break;
    }
  }

private:
  template <typename... Qs>
  void spawnWorker(std::stop_token token, C &connector, Qs &...queries) {
    while (!token.stop_requested()) {
      (queries.update(connector), ...);
    }
  }

  std::vector<std::vector<NearSetElement>> ns_buffers_;
};
} // namespace mt_rrt

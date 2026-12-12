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
  parallel_job(
      [&](const Node *node) {
        result.tryAdd(const_cast<Node *>(node), connector);
      },
      std::move(it), th_id, group_size);
}
} // namespace detail

template <Connector C> class QueryWorkers {
public:
  QueryWorkers(std::vector<C *> &connectors,
               std::vector<std::vector<NearSetElement>> &buffers)
      : connectors_{connectors}, ns_buffers_{buffers} {}

  template <typename... Qs> void spawnWorkers() {
    for (std::size_t w = 0; w < connectors_.size(); ++w) {
      workers_.emplace_back([w = w](std::stop_token token) {
        while (!token.stop_requested()) {
          (this->template try_process<Q>(w + 1), ...);
        }
      });
    }
  }

  template <typename Q> void push(Q q, TreeBaseIterator it) {
    done_.store(0, std::memory_order_acquire);
    Slots<Q> &s = std::get<Slots<Q>>(slots_);
    if constexpr (std::is_same_v<Q, NearestNeighbour>) {
      for (auto &el : s) {
        el.push(q, it);
      }
    } else if constexpr (std::is_same_v<Q, NearSetHandler>) {
      ns_buffers_.clear();
      for (auto &el : s) {
        auto &buffer = ns_buffers_.emplace_back();
        el.push(NearSetHandler{q.ray, q.pivot, buffer}, it);
      }
    }
  }

  template <typename Q, typename A> void waitAndAggregate(A aggregator) {
    while (done_.load(std::memory_order_acquire) < workers_.size()) {
    }
    Slots<Q> &s = std::get<Slots<Q>>(slots_);
    for (const auto &el : s) {
      aggregator(*el.slot);
    }
  }

  std::size_t poolSize() const { return workers_.size() + 1; }

private:
  template <typename Q> struct alignas(CACHE_LINE_SIZE) Slot {
    void push(Q val, TreeBaseIterator iter) {
      iter = iter;
      slot.emplace(val);
      ptr.exchange(&(*slot), std::memory_order_acquire);
    }

    TreeBaseIterator iter;
    std::optional<Q> slot;
    std::atomic<Q *> ptr{nullptr};
  };

  template <typename Q> void try_process(std::size_t th_id) {
    Slots<Q> &s = std::get<Slots<Q>>(slots_);
    auto &slot = s[th_id];
    Q *ptr = slot.ptr.exchange(nullptr, std::memory_order_acquire);
    if (ptr) {
      C &conn = *connectors_[th_id - 1];
      if constexpr (std::is_same_v<Q, NearestNeighbour>) {
        detail::parallel_nearest_neighbour(*ptr, slot.iter, th_id, poolSize(),
                                           conn);
      } else if constexpr (std::is_same_v<Q, NearSetHandler>) {
        detail::parallel_near_set(*ptr, slot.iter, th_id, poolSize(), conn);
      }
      done_.fetch_add(1, std::memory_order_release);
    }
  }

  std::atomic<std::uint16_t> done_{0};

  std::vector<C *> &connectors_;
  std::vector<std::vector<NearSetElement>> &ns_buffers_;

  std::size_t workers_index_{0};
  std::vector<std::jthread> workers_;

  template <typename Q> using Slots = std::vector<Slot<NearestNeighbour>>;
  std::tuple<Slots<NearestNeighbour>, Slots<NearSetHandler>> slots_;
};

template <Connector C> class ParallelizedQueriesTree : public TreeBase {
public:
  ParallelizedQueriesTree(std::span<const float> root, QueryWorkers<C> &workers)
      : TreeBase{root}, workers_{workers} {}

  NearestNeighbour nearestNeighbour(std::span<const float> state,
                                    C &main_connector) {
    workers_.push(NearestNeighbour{state});
    NearestNeighbour res{state};
    detail::parallel_nearest_neighbour(res, iter(), 0, workers_.poolSize(),
                                       main_connector);
    workers_.template waitAndAggregate<NearestNeighbour>(
        [&](const NearestNeighbour &n) {
          if (res.closestCost < n.closestCost) {
            res.closestCost = n.closestCost;
            res.closest = n.closest;
          }
        });
    return res;
  }

  void nearSet(NearSetHandler &recipient, C &main_connector) {
    workers_.push(recipient);
    detail::parallel_near_set(recipient, iter(), 0, workers_.poolSize(),
                              main_connector);
    workers_.template waitAndAggregate<NearSetHandler>(
        [&](const NearSetHandler &n) {
          recipient.near_set.insert(recipient.near_set.end(),
                                    n.near_set.begin(), n.near_set.end());
        });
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
  using ExtenderSingle = ExtenderSingle<C, S, ParallelizedQueriesTree<C>>;
  using ExtenderBidirectional =
      ExtenderBidirectional<C, S, ParallelizedQueriesTree<C>>;

  using MultiThreadedPlanner<C, S>::MultiThreadedPlanner;

  template <bool Diagnostics>
  void solve(PlannerSolution<Diagnostics> &recipient,
             ProblemParameters parameters, std::span<const float> start,
             std::span<const float> end) {
    if (connectors_.empty()) {
      for (std::size_t th_id = 1; th_id < getThreads().get(); ++th_id) {
        connectors_.push_back(getSlot(th_id).connector.get());
      }
    }
    QueryWorkers workers{connectors_, ns_buffers_};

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
      workers.spawnWorkers<NearestNeighbour>();
      solve_(ExtenderSingle{getSlot(0), parameters, end,
                            ParallelizedQueriesTree<C>{start, workers}});
      break;
    case ExpansionStrategy::Star:
      workers.spawnWorkers<NearestNeighbour, NearSetHandler>();
      solve_(ExtenderSingle{getSlot(0), parameters, end,
                            ParallelizedQueriesTree<C>{start, workers}});
      break;
    case ExpansionStrategy::Bidir:
      workers.spawnWorkers<NearestNeighbour>();
      solve_(ExtenderBidirectional{getSlot(0), parameters,
                                   ParallelizedQueriesTree<C>{start, workers},
                                   ParallelizedQueriesTree<C>{end, workers}});
      break;
    }
  }

private:
  std::vector<C *> connectors_;
  std::vector<std::vector<NearSetElement>> ns_buffers_;
};
} // namespace mt_rrt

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
template <Connector C> class QueryWorkers {
public:
  QueryWorkers(std::vector<C *> &connectors,
               std::vector<std::vector<NearSetElement>> &buffers)
      : connectors_{connectors}, ns_buffers_{buffers} {}

  template <typename... Qs> void spawnWorkers();

  template <typename Q> void push(Q q, TreeBaseIterator it);

  template <typename Q, typename A> void waitAndAggregate(A aggregator);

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

  template <typename Q> void try_process(std::size_t th_id);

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
                                    C &main_connector);

  void nearSet(NearSetHandler &recipient, C &main_connector);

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

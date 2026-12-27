/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/MultiThreadedPlanner.h>
#include <MT-RRT/parallelized_queries/ParallelizedQueryNotifications.h>
#include <MT-RRT/TreeBase.h>

#include <atomic>
#include <memory>
#include <optional>
#include <stop_token>
#include <thread>

namespace mt_rrt::parallelized_queries {
class ParallelizedQueries {
public:
  template <typename ConnectorGet>
  ParallelizedQueries(Threads threads, ConnectorGet get_c);

  template <Connector C>
  NearestNeighbour process(C &main_connector, NearestNeighbour q,
                           typename TreeBase::Iterator it);

  template <Connector C>
  NearSetHandler process(C &main_connector, NearSetHandler q,
                         typename TreeBase::Iterator it);

private:
  ParallelizedQueryNotifications notif_;

  template <typename T> struct alignas(CACHE_LINE_SIZE) Slot {
    Slot(T &&v) : value{std::forward<T>(v)} {};

    T value;
  };

  template <typename Q>
  using QuerySlot = Slot<std::pair<Q, typename TreeBase::Iterator>>;

  std::vector<QuerySlot<NearestNeighbour>> nn_;

  std::vector<QuerySlot<NearSetHandler>> ns_;
  std::vector<Slot<std::vector<NearSetElement>>> ns_buffers_;

  std::vector<std::jthread> workers_;
};

class Tree : public TreeBase {
public:
  Tree(std::span<const float> root, ParallelizedQueries &workers)
      : TreeBase{root}, workers_{workers} {}

  template <Connector C>
  NearestNeighbour nearestNeighbour(std::span<const float> state,
                                    C &main_connector) {
    return workers_.process(main_connector, NearestNeighbour{state}, iter());
  }

  template <Connector C>
  void nearSet(NearSetHandler &recipient, C &main_connector) {
    recipient = workers_.process(main_connector, recipient, iter());
  }

private:
  ParallelizedQueries &workers_;
};

/**
 * @brief Approach described at Section "Parallelization of the query
 * activities" of the documentation
 */
template <IsProblem P> class Planner : public MultiThreadedPlanner<P> {
public:
  using MultiThreadedPlanner<P>::MultiThreadedPlanner;

  template <bool Diagnostics>
  void solve(PlannerSolution<Diagnostics> &recipient,
             ProblemParameters parameters, std::span<const float> start,
             std::span<const float> end) {
    ParallelizedQueries workers{this->getThreads(), [this](std::size_t th_id) {
                                  return this->getSlot(th_id);
                                }};

    // TODO code cloned from standard planner
    auto solve_ = [&](auto extender) {
      recipient.iterations = extend_many(extender);
      dump(recipient, extender);
    };

    switch (parameters.strategy) {
    case ExpansionStrategy::Single:
    case ExpansionStrategy::Star:
      solve_(ExtenderSingle<P, Tree>{this->getSlot(0), parameters, end,
                                     Tree{start, workers}});
      break;

    case ExpansionStrategy::Bidir:
      solve_(ExtenderBidirectional<P, Tree>{this->getSlot(0), parameters,
                                            Tree{start, workers},
                                            Tree{end, workers}});
      break;
    }
  }
};
} // namespace mt_rrt::parallelized_queries

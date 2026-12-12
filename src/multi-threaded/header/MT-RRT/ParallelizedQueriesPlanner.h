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
#include <stop_token>

namespace mt_rrt {
template <typename Q> class ParallelizedQueryHandler {
public:
  ParallelizedQueryHandler(std::atomic<std::size_t> &work_done_accumulator);

  void push(Q *query);

  template <Connector C> void update(C &connector);

private:
  std::atomic<std::size_t> &work_done_accumulator_;
  std::atomic<Q *> query_;
};

class ParallelizedQueriesTree : public TreeBase {
public:
  ParallelizedQueriesTree(std::span<const float> root, Threads threads);

  template <Connector C>
  NearestNeighbour nearestNeighbour(std::span<const float> state, C &conn);

  template <Connector C> void nearSet(NearSetHandler &recipient, C &conn);

  template <typename Q> auto &getHandlers() {
    return std::get<Q>(buffers_).handlers;
  }

private:
  template <typename Q> void performQuery();

  std::atomic<std::size_t> results_ready_{0};

  template <typename Q> struct QueryBuffers {
    std::vector<NearestNeighbour> results;
    std::vector<ParallelizedQueryHandler<NearestNeighbour>> handlers;
  };

  template <typename... Qs>
  using AllQueryBuffers = std::tuple<QueryBuffers<Qs>...>;

  std::vector<std::vector<NearSetElement>> ns_buffers_;
  AllQueryBuffers<NearestNeighbour, NearSetHandler> buffers_;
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
             std::span<const float> end);

private:
  template <typename... Qs>
  void spawnWorker(std::stop_token token, C &connector, Qs &...queries) {
    while (!token.stop_requested()) {
      (queries.update(connector), ...);
    }
  }
};
} // namespace mt_rrt

/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/ParallelizedQueriesPlanner.h>

namespace mt_rrt {
namespace detail {
template <typename Q>
void run_parallel_query(std::atomic<std::size_t> &work_done_accumulator,
                        std::vector<Q> &queries,
                        std::vector<ParallelizedQueryHandler<Q>> &handlers) {
  work_done_accumulator.store(0, std::memory_order_acquire);

  for (std::size_t idx = 1; idx < queries.size(); ++idx) {
    handlers[idx - 1].push(queries[idx]);
  }

  // TODO main query

  std::size_t w = handlers.size();
  while (work_done_accumulator.load(std::memory_order_acquire) < w) {
  }
}
} // namespace detail

template <Connector C>
NearestNeighbour
ParallelizedQueriesTree::nearestNeighbour(std::span<const float> state,
                                          C &conn) {
  nn_.clear();
  nn_.resize(NearestNeighbour{state}, nn_hndlr_.size());
  detail::run_parallel_query(results_ready_, nn_, nn_hndlr_);

  // TODO aggregate

  return nn_.front();
}

template <Connector C>
void ParallelizedQueriesTree::nearSet(NearSetHandler &recipient, C &conn) {
  ns_.clear();

  ns_.push_back(recipient);

  ns_buffers_.clear();
  for (std::size_t i = 0; i < ns_hndlr_.size() : ++i) {
    auto &ns_buffer = ns_buffers_.emplace_back();
    ns_.emplace_back(recipient).near_set = ns_buffer;
  }
  detail::run_parallel_query(results_ready_, ns_, ns_hndlr_);

  // TODO aggregate
}
} // namespace mt_rrt

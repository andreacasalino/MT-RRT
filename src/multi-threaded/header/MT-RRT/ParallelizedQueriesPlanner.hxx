/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/ParallelizedQueriesPlanner.h>

namespace mt_rrt {
template <Connector C>
NearestNeighbour
ParallelizedQueriesTree::nearestNeighbour(std::span<const float> state,
                                          C &conn) {
  {
    WorkersCompletionBarrier<NearestNeighbour> barrier;
    nn_.main_result.emplace(state);
    for (auto &nn : nn_.workers) {
      nn.push(NearestNeighbour{state}, this->iter());
    }

    // TODO main result
  }

  // TODO aggregate

  return *nn_.main_result;
}

template <Connector C>
void ParallelizedQueriesTree::nearSet(NearSetHandler &recipient, C &conn) {
  {
    WorkersCompletionBarrier<NearSetHandler> barrier;
    ns_.main_result.emplace(recipient);
    ns_buffers_.clear();
    for (auto &ns : ns_.workers) {
      NearSetHandler hndlr{recipient};
      hndlr.near_set =
          ns_buffers_.emplace_back(); // TODO avoid false sharing !!
      ns.push(hndlr, this->iter());
    }

    // TODO main result
  }

  // TODO aggregate
}
} // namespace mt_rrt

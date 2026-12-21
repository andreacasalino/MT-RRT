/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Connector.h>
#include <MT-RRT/Node.h>
#include <MT-RRT/Types.h>

namespace mt_rrt {
struct NearestNeighbour {
  std::span<const float> state_to_reach;
  const Node *closest = nullptr;
  float closestCost = COST_MAX;

  template <Connector C> void update(const Node *candidate, C &connector) {
    auto cost2Go =
        connector.minCost2Go(candidate->data().state, state_to_reach).get();
    if (cost2Go < closestCost) {
      closest = candidate;
      closestCost = cost2Go;
    }
  }
};
} // namespace mt_rrt

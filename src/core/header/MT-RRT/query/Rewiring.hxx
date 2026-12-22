/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Tree.h>
#include <MT-RRT/query/Rewiring.h>

#include <algorithm>

namespace mt_rrt {
template <Connector C, typename T>
void Rewiring::update(Steered pivot, const T &tree, C &connector) {
  near_set_.clear();
  NearSetHandler handler{nearSetRay(tree.size()), pivot, near_set_};

  if constexpr (tree::HasCustomNearSet<T, C>) {
    tree.nearSet(handler, connector);
  } else {
    for_each_nodes(tree.iter(), [&](const Node *next) {
      handler.tryAdd(const_cast<Node *>(next), connector);
    });
  }

  computeRewires(handler, connector);
}

template <Connector C>
void Rewiring::computeRewires(NearSetHandler &handler, C &connector) {
  auto it_best = std::min_element(
      handler.near_set->begin(), handler.near_set->end(),
      [](const auto &a, const auto &b) { return a.costTot() < b.costTot(); });
  if (it_best == handler.near_set->end()) {
    return;
  }

  // rewire just_steered to the best father
  handler.pivot.parent = it_best->element;
  handler.pivot.cost2Parent = it_best->cost2go;
  float cost2RootPivot = it_best->costTot();
  // remove current parent from rewire candidates
  handler.near_set->erase(it_best);

  // check for rewires
  rewires_.clear();
  for (const auto &el : *handler.near_set) {
    if (el.element->data().parent == nullptr) {
      // root can't be rewired
      continue;
    }
    float cost2RootRewired = cost2RootPivot + el.cost2go.get();
    if (cost2RootRewired < el.cost2Root.get()) {
      rewires_.emplace_back(
          Rewire{const_cast<Node *>(el.element), el.cost2go.get()});
    }
  }
}
} // namespace mt_rrt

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

struct NearSetElement {
  const Node *element;
  Positive cost2Root;
  Positive cost2go;

  float costTot() const { return cost2Root.get() + cost2go.get(); }
};

struct NearSetHandler {
  NearSetHandler(Positive r, Node &pvt, std::vector<NearSetElement> &set);

  template <Connector C> void tryAdd(Node *node, C &connector) {
    if (pivot.data().parent == node) [[unlikely]] {
      near_set.emplace_back(
          NearSetElement{node, node->cost2Root(), pivot.data().cost2Go.get()});
      return;
    }

    auto cost2Go = connector.minCost2Go(node->data().state, pivot.data().state);
    if (ray.get() < cost2Go.get()) {
      return;
    }

    static thread_local std::vector<float>
        buffer; // TODO this is unsafe as per the swap done inside steer
    buffer.clear();
    auto res = connector.steer(node->data().state, pivot.data().state, buffer);
    if (res.has_value() && res->target_was_reached) {
      near_set.emplace_back(
          NearSetElement{node, node->cost2Root(), cost2Go.get()});
    }
  }

  Positive ray;
  Node &pivot;
  std::vector<NearSetElement> &near_set;
};

struct Rewire {
  Node *involved_node;
  Positive updatedCost2Go;
};

struct Rewiring {
  Rewiring(Positive gamma, std::size_t state_space_size);

  template <Connector C, typename T>
  void update(Node &pivot, const T &tree, C &connector);

  const auto &getRewires() const { return rewires_; }

private:
  Positive nearSetRay(std::size_t tree_size) {
    const float tree_size_float = static_cast<float>(tree_size);
    return gamma_.get() * powf(logf(tree_size_float) / tree_size_float,
                               1.f / static_cast<float>(state_space_size_));
  }

  template <Connector C>
  void computeRewires(NearSetHandler &handler, C &connector);

  Positive gamma_;
  std::size_t state_space_size_;

  // scratch buffers
  std::vector<NearSetElement> near_set_;
  std::vector<Rewire> rewires_;
};
} // namespace mt_rrt

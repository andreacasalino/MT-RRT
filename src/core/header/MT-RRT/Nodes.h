/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/MemoryArena.h>
#include <MT-RRT/Node.h>

#include <deque>

namespace mt_rrt {
class Nodes {
public:
  Nodes();

  Node *make(std::span<const float> state) {
    auto state_in_arena = arena_->push(state);
    return &nodes_.emplace_back(state_in_arena);
  }

  const auto &getNodes() const { return nodes_; }

private:
  std::unique_ptr<MemoryArena<float>> arena_;
  std::deque<Node> nodes_;
};
} // namespace mt_rrt

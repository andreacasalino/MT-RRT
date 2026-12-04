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
#include <memory>

namespace mt_rrt {
class Nodes {
public:
  Nodes();

  Node &push(std::span<const float> to_add) {
    auto copied_view = arena_->push(to_add);
    return nodes_.emplace_back(copied_view);
  }

  const auto &getNodes() const { return nodes_; }

private:
  std::unique_ptr<MemoryArena<float>> arena_;
  std::deque<Node> nodes_;
};
} // namespace mt_rrt

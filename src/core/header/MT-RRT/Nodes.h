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
#include <optional>

namespace mt_rrt {
class Nodes {
public:
  Nodes();

  Node &make(std::span<const float> state) {
    auto state_internalized = arena_->push(state);
    return last_created_.emplace(state_internalized);
  }

  void internalizeLast() {
    nodes_.emplace_back(*last_created_);
    last_created_.reset();
  }

  const auto &getNodes() const { return nodes_; }

private:
  std::unique_ptr<MemoryArena<float>> arena_;
  std::deque<Node> nodes_;
  std::optional<Node> last_created_;
};
} // namespace mt_rrt

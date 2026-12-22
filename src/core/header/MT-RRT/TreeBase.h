/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Nodes.h>
#include <MT-RRT/Tree.h>

#include <deque>
#include <span>

namespace mt_rrt {
class TreeBase {
public:
  TreeBase(std::span<const float> root);

  struct Iterator {
    using Iter = std::deque<Node>::const_iterator;

    Iterator(Iter begin, Iter end) : current_{begin}, end_{end} {}

    const Node *next() {
      if (current_ == end_) {
        return nullptr;
      } else {
        auto res = &(*current_);
        ++current_;
        return res;
      }
    }

  private:
    Iter current_;
    Iter end_;
  };
  Iterator iter() const {
    const auto &nodes = nodes_.getNodes();
    return {nodes.begin(), nodes.end()};
  }

  const auto &getNodes() const { return nodes_; }

  Nodes extractNodes() { return std::move(nodes_); }

  std::size_t size() const noexcept { return nodes_.getNodes().size(); }

  const Node *root() const { return &nodes_.getNodes().front(); }

  Node &emplace(std::span<const float> state, const Node *parent,
                Positive cost2Parent) {
    auto *res = nodes_.make(state);
    res->setParent(parent, cost2Parent);
    return *res;
  }

private:
  Nodes nodes_;
};
} // namespace mt_rrt

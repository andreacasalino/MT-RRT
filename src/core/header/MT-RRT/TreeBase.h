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
struct TreeBaseIterator {
  using Iter = std::deque<Node>::const_iterator;

  TreeBaseIterator(Iter begin, Iter end) : current_{begin}, end_{end} {}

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

class TreeBase {
public:
  TreeBase(std::span<const float> root);

  using iter_type = TreeBaseIterator;
  TreeBaseIterator iter() const {
    auto it_end = nodes_.getNodes().end();
    if (lastIsStaged_) {
      --it_end;
    }
    return iter_type{nodes_.getNodes().begin(), it_end};
  }

  const auto &getNodes() const { return nodes_; }

  Nodes extractNodes() { return std::move(nodes_); }

  std::size_t size() const noexcept {
    return lastIsStaged_ ? nodes_.getNodes().size() - 1
                         : nodes_.getNodes().size();
  }

  const Node *root() const { return &nodes_.getNodes().front(); }

  struct Inserter {
    Inserter(TreeBase &tree, std::span<const float> state) : tree_{tree} {
      staged = tree_.nodes_.make(state);
      tree_.lastIsStaged_ = true;
    }

    ~Inserter() { tree_.lastIsStaged_ = false; }

    Node *staged;

  private:
    TreeBase &tree_;
  };

private:
  bool lastIsStaged_{false};
  Nodes nodes_;
};
} // namespace mt_rrt

/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Connector.h>
#include <MT-RRT/Nodes.h>
#include <MT-RRT/NodesIteratorFromContainer.h>
#include <MT-RRT/Sampler.h>
#include <MT-RRT/Solution.h>
#include <MT-RRT/Tree.h>

#include <deque>
#include <span>

namespace mt_rrt {
class TreeBase {
public:
  TreeBase(std::span<const float> root);

  using iter_type = NodesIteratorFromContainer<std::deque<Node>>;
  iter_type iter() const { return iter_type{nodes_.getNodes()}; }

  const auto &getNodes() const { return nodes_; }

  Nodes extractNodes() { return std::move(nodes_); }

  std::size_t size() const noexcept { return nodes_.getNodes().size(); }

  const Node *root() const { return &nodes_.getNodes().front(); }

  Node &make(std::span<const float> state) { return nodes_.make(state); }

  void internalizeLast() { nodes_.internalizeLast(); }

private:
  Nodes nodes_;
};
} // namespace mt_rrt

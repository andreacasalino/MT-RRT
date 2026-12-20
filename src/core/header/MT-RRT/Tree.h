/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Connector.h>
#include <MT-RRT/Node.h>
#include <MT-RRT/Nodes.h>
#include <MT-RRT/NodesIterator.h>
#include <MT-RRT/Solution.h>
#include <MT-RRT/Types.h>

namespace mt_rrt {
struct NearestNeighbour;
struct NearSetHandler;
struct Rewire;

namespace tree {
template <typename T>
concept HasIter = requires(const T obj_const) {
  typename T::iter_type;

  requires NodesIterator<typename T::iter_type>;

  { obj_const.iter() } -> std::same_as<typename T::iter_type>;
};

// TODO add HasInserter

template <typename T, typename C>
concept HasCustomNearestNeighbour = requires(const T obj_const,
                                             std::span<const float> state,
                                             const C &conn) {
  requires Connector<C>;

  { obj_const.nearestNeighbour(state, conn) } -> std::same_as<NearestNeighbour>;
};

template <typename T, typename C>
concept HasCustomNearSet = requires(const T obj_const, const C &conn,
                                    NearSetHandler &recipient) {
  requires Connector<C>;

  { obj_const.nearSet(recipient, conn) } -> std::same_as<void>;
};

template <typename T, typename C>
concept HasCustomRewiring = requires(T obj, const C &conn, const Node &pivot,
                                     const std::vector<Rewire> &rew) {
  requires Connector<C>;

  { obj.applyRewiring(pivot, rew, conn) } -> std::same_as<void>;
};

template <typename T>
concept HasBasicMethods = requires(const T obj_const, T obj,
                                   std::span<const float> state) {
  { obj_const.size() } -> std::same_as<std::size_t>;

  { obj_const.root() } -> std::same_as<const Node *>;

  // A node created whose address will be valid from now on,
  // but yet added to the nodes that are iterated from the iterator
  // returned by this->iter()
  { obj.makeSteered(state) } -> std::same_as<Node *>;

  { obj.addSteered() } -> std::same_as<void>;

  { obj.extractNodes() } -> std::same_as<Nodes>;
};
} // namespace tree
} // namespace mt_rrt

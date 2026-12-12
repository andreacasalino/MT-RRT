/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/ParallelizedQueriesPlanner.h>

namespace mt_rrt {
namespace detail {
template <typename P>
void parallel_job(P pred, TreeBaseIterator it, std::size_t th_id,
                  std::size_t group_size) {
  std::size_t index{0};
  for_each_nodes(std::move(it), [&](const Node *next) {
    if (index % group_size == th_id) {
      pred(next);
    }
    index += 1;
  });
}

template <Connector C>
void parallel_nearest_neighbour(NearestNeighbour &result, TreeBaseIterator it,
                                std::size_t th_id, std::size_t group_size,
                                C &connector) {
  parallel_job([&](const Node *node) { result.update(node, connector); },
               std::move(it), th_id, group_size);
}

template <Connector C>
void parallel_near_set(NearSetHandler &result, TreeBaseIterator it,
                       std::size_t th_id, std::size_t group_size,
                       C &connector) {
  parallel_job(
      [&](const Node *node) {
        result.tryAdd(const_cast<Node *>(node), connector);
      },
      std::move(it), th_id, group_size);
}
} // namespace detail

template <Connector C>
template <typename... Qs>
void QueryWorkers<C>::spawnWorkers() {
  for (std::size_t w = 0; w < connectors_.size(); ++w) {
    workers_.emplace_back([w = w](std::stop_token token) {
      while (!token.stop_requested()) {
        (this->template try_process<Q>(w + 1), ...);
      }
    });
  }
}

template <Connector C>
template <typename Q>
void QueryWorkers<C>::try_process(std::size_t th_id) {
  Slots<Q> &s = std::get<Slots<Q>>(slots_);
  auto &slot = s[th_id];
  Q *ptr = slot.ptr.exchange(nullptr, std::memory_order_acquire);
  if (ptr) {
    C &conn = *connectors_[th_id - 1];
    if constexpr (std::is_same_v<Q, NearestNeighbour>) {
      detail::parallel_nearest_neighbour(*ptr, slot.iter, th_id, poolSize(),
                                         conn);
    } else if constexpr (std::is_same_v<Q, NearSetHandler>) {
      detail::parallel_near_set(*ptr, slot.iter, th_id, poolSize(), conn);
    }
    done_.fetch_add(1, std::memory_order_release);
  }
}

template <Connector C>
template <typename Q>
void QueryWorkers<C>::push(Q q, TreeBaseIterator it) {
  done_.store(0, std::memory_order_acquire);
  Slots<Q> &s = std::get<Slots<Q>>(slots_);
  if constexpr (std::is_same_v<Q, NearestNeighbour>) {
    for (auto &el : s) {
      el.push(q, it);
    }
  } else if constexpr (std::is_same_v<Q, NearSetHandler>) {
    ns_buffers_.clear();
    for (auto &el : s) {
      auto &buffer = ns_buffers_.emplace_back();
      el.push(NearSetHandler{q.ray, q.pivot, buffer}, it);
    }
  }
}

template <Connector C>
template <typename Q, typename A>
void QueryWorkers<C>::waitAndAggregate(A aggregator) {
  while (done_.load(std::memory_order_release) < workers_.size()) {
  }
  Slots<Q> &s = std::get<Slots<Q>>(slots_);
  for (const auto &el : s) {
    aggregator(*el.slot);
  }
}

template <Connector C>
NearestNeighbour
ParallelizedQueriesTree<C>::nearestNeighbour(std::span<const float> state,
                                             C &main_connector) {
  workers_.push(NearestNeighbour{state});
  NearestNeighbour res{state};
  detail::parallel_nearest_neighbour(res, iter(), 0, workers_.poolSize(),
                                     main_connector);
  workers_.template waitAndAggregate<NearestNeighbour>(
      [&](const NearestNeighbour &n) {
        if (n.closestCost < res.closestCost) {
          res.closestCost = n.closestCost;
          res.closest = n.closest;
        }
      });
  return res;
}

template <Connector C>
void ParallelizedQueriesTree<C>::nearSet(NearSetHandler &recipient,
                                         C &main_connector) {
  workers_.push(recipient);
  detail::parallel_near_set(recipient, iter(), 0, workers_.poolSize(),
                            main_connector);
  workers_.template waitAndAggregate<NearSetHandler>(
      [&](const NearSetHandler &n) {
        recipient.near_set.insert(recipient.near_set.end(), n.near_set.begin(),
                                  n.near_set.end());
      });
}

} // namespace mt_rrt

// /**
//  * Author:    Andrea Casalino
//  * Created:   16.05.2019
//  *
//  * report any bug to andrecasa91@gmail.com.
//  **/

// #pragma once

// #include <MT-RRT/ParallelizedQueriesPlanner.h>

// namespace mt_rrt::parallelized_queries {
// namespace detail {
// template <typename P>
// void parallel_job(P pred, TreeBaseIterator it, std::size_t th_id,
//                   std::size_t group_size) {
//   std::size_t index{0};
//   for_each_nodes(std::move(it), [&](const Node *next) {
//     if (index % group_size == th_id) {
//       pred(next);
//     }
//     index += 1;
//   });
// }

// template <typename Q, Connector C>
// void parallel_query(Q &result, TreeBaseIterator it, std::size_t th_id,
//                     std::size_t group_size, C &connector) {
//   if constexpr (std::is_same_v<Q, NearestNeighbour>) {
//     parallel_job([&](const Node *node) { result.update(node, connector); },
//                  std::move(it), th_id, group_size);
//   } else if constexpr (std::is_same_v<Q, NearSetHandler>) {
//     parallel_job(
//         [&](const Node *node) {
//           result.tryAdd(const_cast<Node *>(node), connector);
//         },
//         std::move(it), th_id, group_size);
//   }
// }
// } // namespace detail

// template <typename Q>
// QueryPool<Q>::QueryPool(std::shared_ptr<JoinBarrier> barrier)
//     : barrier_{barrier} {
//   slots_.resize(barrier_->size() - 1);
// }

// template <typename Q>
// template <Connector C>
// Q QueryPool<Q>::mainProcess(C &connector, Q query, TreeBaseIterator it) {
//   {
//     if constexpr (std::is_same_v<Q, NearSetHandler>) {
//       buffers_.value.clear();
//       buffers_.value.resize(barrier_->size() - 1);
//     }
//     std::size_t w{0};
//     for (auto &slot : slots_) {
//       Q query_clone = query;
//       if constexpr (std::is_same_v<Q, NearSetHandler>) {
//         query_clone.near_set = buffers_.value[w];
//       }
//       slot.query.emplace(std::make_pair(query, it));
//       slot.flag.store(true, std::memory_order_acquire);
//       ++w;
//     }
//   }

//   parallel_query(query, it, 0, barrier_->size(), connector);
//   barrier_->arriveAndWait();

//   for (auto &slot : slots_) {
//     if constexpr (std::is_same_v<Q, NearestNeighbour>) {
//       if (slot.query->first.closestCost < query.closestCost) {
//         query = slot.query->first;
//       }
//     } else if constexpr (std::is_same_v<Q, NearSetHandler>) {
//       query.near_set.insert(query.near_set.end(),
//                             slot.query->first.near_set.begin(),
//                             slot.query->first.near_set.end());
//     }
//     slot.query.reset();
//   }

//   return query;
// }

// template <typename Q>
// template <Connector C>
// void QueryPool<Q>::tryWorkerProcess(C &connector, std::size_t th_id) {
//   auto &slot = slots_[th_id - 1];
//   if (slot.flag.load(std::memory_order_acquire)) {
//     slot.flag.store(false, std::memory_order_acquire);
//     parallel_query(slot.query->first, slot.query->second, th_id,
//                    barrier_->size(), connector);
//     barrier_->arrive();
//   }
// }

// template <Connector C>
// NearestNeighbour Tree::nearestNeighbour(std::span<const float> state,
//                                         C &main_connector) {
//   return pool_.nn.mainProcess(main_connector, NearSetHandler{state}, iter());
// }

// template <Connector C>
// void Tree::nearSet(NearSetHandler &recipient, C &main_connector) {
//   recipient = pool_.nn.mainProcess(main_connector, recipient, iter());
// }
// } // namespace mt_rrt::parallelized_queries

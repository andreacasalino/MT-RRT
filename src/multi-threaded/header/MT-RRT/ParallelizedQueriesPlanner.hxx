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

// template <typename ConnectorGet>
// ParallelizedQueries::ParallelizedQueries(Threads threads, ConnectorGet get_c)
//     : notif_{threads} {
//   for (std::size_t t = 1; t < threads.get(); ++t) {
//     C &connector = get_c(t);
//     workers_.emplace_back(
//         notif_.spawnWorker([t = t, c = connector](std::uint16_t sig) {
//           if (sig == 1) {
//             parallel_query(nn_[t - 1], it, t, notif_.participants.get(), c);
//           } else {
//             parallel_query(ns_[t - 1], it, t, notif_.participants.get(), c);
//           }
//         }));
//   }
// }

// template <Connector C>
// NearestNeighbour ParallelizedQueries::process(C &main_connector,
//                                               NearestNeighbour q,
//                                               TreeBaseIterator it) {
//   nn_.clear();
//   nn_.resize(q, workers_.size() - 1);
//   {
//     auto guard = notif_.activate(1);
//     parallel_query(q, it, 0, notif_.participants.get(), main_connector);
//   }

//   // reduction
//   for (auto &slot : nn_) {
//     const auto &nn = slot.value.first;
//     if (nn.closestCost < q.closestCost) {
//       q = nn;
//     }
//   }

//   return q;
// }

// template <Connector C>
// NearSetHandler ParallelizedQueries::process(C &main_connector, NearSetHandler
// q,
//                                             TreeBaseIterator it) {
//   ns_.clear();
//   ns_buffers_.clear();
//   for (std::size_t w = 0; w < workers_.size(); ++w) {
//     auto &buffer = ns_buffers_.emplace_back().value;
//     ns_.emplace_back(q).value.first.near_set = buffer;
//   }
//   {
//     auto guard = notif_.activate(2);
//     parallel_query(q, it, 0, notif_.participants.get(), main_connector);
//   }

//   // reduction
//   for (auto &slot : ns_) {
//     const auto &ns = slot.value.first;
//     q.near_set.insert(q.near_set.end(), slot.value.first.near_set.begin(),
//                       slot.value.first.near_set.end());
//   }

//   return q;
// }
// } // namespace mt_rrt::parallelized_queries

// /**
//  * Author:    Andrea Casalino
//  * Created:   16.05.2019
//  *
//  * report any bug to andrecasa91@gmail.com.
//  **/

// #pragma once

// #include <MT-RRT/Conditional.h>
// #include <MT-RRT/JoinBarrier.h>
// #include <MT-RRT/MultiThreadedPlanner.h>
// #include <MT-RRT/TreeBase.h>
// #include <MT-RRT/Utils.h>

// #include <atomic>
// #include <memory>
// #include <optional>
// #include <stop_token>
// #include <thread>

// namespace mt_rrt::parallelized_queries {
// template <typename Q> class QueryPool {
// public:
//   QueryPool(std::shared_ptr<JoinBarrier> barrier);

//   template <Connector C>
//   Q mainProcess(C &connector, Q query, TreeBaseIterator it);

//   template <Connector C> void tryWorkerProcess(C &connector, std::size_t
//   th_id);

// private:
//   struct alignas(CACHE_LINE_SIZE) Slot {
//     std::atomic_bool flag{false};
//     std::optional<std::pair<Q, TreeBaseIterator>> query;
//   };

//   std::shared_ptr<JoinBarrier> barrier_;
//   std::vector<Slot> slots_;

//   Conditional<std::is_same_v<Q, NearSetHandler>,
//               std::vector<std::vector<NearSetElement>>>
//       buffers_;
// };

// struct QueriesPool {
//   QueriesPool(std::shared_ptr<JoinBarrier> barrier);

//   QueryPool<NearestNeighbour> nn;
//   QueryPool<NearSetHandler> ns;
// };

// template <Connector C, typename... Qs>
// std::jthread spawn_worker(C &connector, std::size_t th_id,
//                           QueryPool<Qs> &...pools) {
//   return std::jthread{
//       [th_id = th_id, &connector, &pools](std::stop_token token) {
//         while (!token.stop_requested()) {
//           (pools.tryWorkerProcess(connector, th_id), ...);
//         }
//       }};
// }

// class Tree : public TreeBase {
// public:
//   Tree(std::span<const float> root, QueriesPool &pool)
//       : TreeBase{root}, pool_{pool} {}

//   template <Connector C>
//   NearestNeighbour nearestNeighbour(std::span<const float> state,
//                                     C &main_connector);

//   template <Connector C>
//   void nearSet(NearSetHandler &recipient, C &main_connector);

// private:
//   QueriesPool &pool_;
// };

// /**
//  * @brief Approach described at Section "Parallelization of the query
//  * activities" of the documentation
//  */
// template <Connector C, Sampler S>
// class Planner : public MultiThreadedPlanner<C, S> {
// public:
//   using ExtenderSingle = ExtenderSingle<C, S, Tree<C>>;
//   using ExtenderBidirectional = ExtenderBidirectional<C, S, Tree<C>>;

//   using MultiThreadedPlanner<C, S>::MultiThreadedPlanner;

//   template <bool Diagnostics>
//   void solve(PlannerSolution<Diagnostics> &recipient,
//              ProblemParameters parameters, std::span<const float> start,
//              std::span<const float> end) {
//     QueriesPool
//     pool{std::make_shared<JoinBarrier>(this->getThreads().get())};

//     std::vector<std::jthread> workers;
//     if (parameters.strategy == ExpansionStrategy::Star) {
//       for (std::size_t t = 1; t < this->getThreads().get(); ++t) {
//         workers.emplace_back(
//             spawn_worker(*getSlot(t).connector, t, pool.nn, pool.ns));
//       }
//     } else {
//       for (std::size_t t = 1; t < this->getThreads().get(); ++t) {
//         workers.emplace_back(spawn_worker(*getSlot(t).connector, t,
//         pool.nn));
//       }
//     }

//     // TODO code cloned from standard planner
//     auto solve_ = [&](auto extender) {
//       recipient.iterations = extend_many(extender);
//       extender.dump(recipient);
//     };

//     switch (parameters.strategy) {
//     case ExpansionStrategy::Single:
//     case ExpansionStrategy::Star:
//       solve_(ExtenderSingle{getSlot(0), parameters, end, Tree<C>{start,
//       pool}}); break;

//     case ExpansionStrategy::Bidir:
//       solve_(ExtenderBidirectional{getSlot(0), parameters, Tree<C>{start,
//       pool},
//                                    Tree<C>{end, pool}});
//       break;
//     }
//   }
// };
// } // namespace mt_rrt::parallelized_queries

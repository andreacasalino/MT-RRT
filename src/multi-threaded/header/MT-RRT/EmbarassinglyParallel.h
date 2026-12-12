/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/MultiThreadedPlanner.h>

#include <mutex>

namespace mt_rrt {
/**
 * @brief Into N different threads, N different solution are found running the
 * classical version of the planner. The best solution among thosw found by all
 * threads is returned.
 */
template <Connector C, Sampler S>
class EmbarassinglyParallelPlanner : public MultiThreadedPlanner<C, S> {
  using ExtenderSingle = ExtenderSingle<C, S, TreeBase>;
  using ExtenderBidirectional = ExtenderBidirectional<C, S, TreeBase>;

public:
  using MultiThreadedPlanner<C, S>::MultiThreadedPlanner;

  template <bool Diagnostics>
  void solve(PlannerSolution<Diagnostics> &recipient,
             ProblemParameters parameters, std::span<const float> start,
             std::span<const float> end) {
    recipient.iterations = 0;
    std::mutex recipient_mtx;

    auto solve_ = [&](std::size_t th_idx, auto extender) {
      std::size_t iterations = extend_many(extender);

      std::scoped_lock guard{recipient_mtx};
      recipient.iterations += iterations;
      if (auto best_sol = extender.materializeBestSolution();
          best_sol.has_value()) {
        if (!recipient.solution.has_value() ||
            best_sol->cost() < recipient.solution->cost()) {
          recipient.solution = std::move(best_sol);
        }
      }
      if constexpr (Diagnostics) {
        extender.dumpDiagnostics(recipient.diagnostics);
      }
    };

    this->spawnWorkers(
        std::size_t th_idx, std::stop_token _, [&](Problem<C, S> &problem) {
          switch (parameters.strategy) {
          case ExpansionStrategy::Single:
          case ExpansionStrategy::Star:
            solve_(th_idx,
                   ExtenderSingle{problem, parameters, end, TreeBase{start}});
            break;
          case ExpansionStrategy::Bidir:
            solve_(th_idx,
                   ExtenderBidirectional{problem, parameters, TreeBase{start},
                                         TreeBase{end}});
            break;
          }
        });
  }
};
} // namespace mt_rrt

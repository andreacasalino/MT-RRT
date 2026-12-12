/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/MultiThreadedPlanner.h>

namespace mt_rrt {
/**
 * @brief Into N different threads, N different solution are found running the
 * classical version of the planner. The best solution among thosw found by all
 * threads is returned.
 */
template <Connector C, Sampler S>
class EmbarassinglyParallelPlanner : public MultiThreadedPlanner<C, S> {
public:
  using MultiThreadedPlanner<C, S>::MultiThreadedPlanner;

  template <bool Diagnostics>
  void solve(PlannerSolution<Diagnostics> &recipient,
             ProblemParameters parameters, std::span<const float> start,
             std::span<const float> end) {
    // not in a cache line by its own as it is shared only at the end of the
    // extend_many,is fine ...
    std::vector<PlannerSolution<Diagnostics>> results;
    diag.resize(this->getThreads().get());

    auto solve_ = [&](std::size_t th_idx, auto extender) {
      auto &recipient = results[th_idx];
      recipient.iterations = extend_many(extender);
      recipient.solution = extender.materializeBestSolution();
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

    result.iterations = 0;
    for (auto &result : results) {
      recipient.iterations += result.iterations;
      recipient.solution = ; // TODO find best solution
      recipient.diagnostics.absorb(result.diagnostics);
    }
  }
};
} // namespace mt_rrt

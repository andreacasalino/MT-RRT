/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Connector.h>
#include <MT-RRT/ExtenderBidir.h>
#include <MT-RRT/ExtenderSingle.h>
#include <MT-RRT/Planner.h>
#include <MT-RRT/Problem.h>
#include <MT-RRT/Sampler.h>
#include <MT-RRT/TreeBase.h>

namespace mt_rrt {
/**
 * @brief the classical mon-thread solver described in Section "Background on
 * RRT" of the documentation.
 */
template <Connector C, Sampler S> class StandardPlanner {
  using ExtenderSingle = ExtenderSingle<C, S, TreeBase>;
  using ExtenderBidirectional = ExtenderBidirectional<C, S, TreeBase>;

public:
  StandardPlanner(Problem<C, S> problem) : problem_{std::move(problem)} {}

  template <bool Diagnostics>
  void solve(PlannerSolution<Diagnostics> &recipient,
             ProblemParameters parameters, std::span<const float> start,
             std::span<const float> end) {
    auto solve_ = [&](auto extender) {
      recipient.iterations = extend_many(extender);
      recipient.solution = extender.materializeBestSolution();
      if constexpr (Diagnostics) {
        extender.dumpDiagnostics(recipient.diagnostics);
      }
    };

    switch (parameters.strategy) {
    case ExpansionStrategy::Single:
    case ExpansionStrategy::Star:
      solve_(ExtenderSingle{problem_, parameters, end, TreeBase{start}});
      break;
    case ExpansionStrategy::Bidir:
      solve_(ExtenderBidirectional{problem_, parameters, TreeBase{start},
                                   TreeBase{end}});
      break;
    }
  }

protected:
  Problem<C, S> problem_;
};
} // namespace mt_rrt

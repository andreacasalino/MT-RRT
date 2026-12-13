/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Connector.h>
#include <MT-RRT/Extender.hxx>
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
template <IsProblem P> class StandardPlanner {
  using TheExtenderSingle = ExtenderSingle<P, TreeBase>;
  using TheExtenderBidirectional = ExtenderBidirectional<P, TreeBase>;

public:
  StandardPlanner(P problem) : problem_{std::move(problem)} {}

  template <bool Diagnostics>
  void solve(PlannerSolution<Diagnostics> &recipient,
             ProblemParameters parameters, std::span<const float> start,
             std::span<const float> end) {
    auto solve_ = [&](auto extender) {
      recipient.iterations = extend_many(extender);
      extender.dump(recipient);
    };

    switch (parameters.strategy) {
    case ExpansionStrategy::Single:
    case ExpansionStrategy::Star:
      solve_(TheExtenderSingle{problem_, parameters, end, TreeBase{start}});
      break;
    case ExpansionStrategy::Bidir:
      solve_(TheExtenderBidirectional{problem_, parameters, TreeBase{start},
                                      TreeBase{end}});
      break;
    }
  }

protected:
  P problem_;
};
} // namespace mt_rrt

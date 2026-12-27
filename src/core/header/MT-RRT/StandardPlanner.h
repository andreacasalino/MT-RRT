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

namespace mt_rrt::standard {
/**
 * @brief the classical mon-thread solver described in Section "Background on
 * RRT" of the documentation.
 */
template <IsProblem P> class Planner {
public:
  Planner(P problem) : problem_{std::move(problem)} {}

  template <bool Diagnostics>
  void solve(PlannerSolution<Diagnostics> &recipient,
             ProblemParameters parameters, std::span<const float> start,
             std::span<const float> end) {
    auto solve_ = [&](auto extender) {
      recipient.iterations = extend_many(extender);
      dump(recipient, extender);
    };

    switch (parameters.strategy) {
    case ExpansionStrategy::Single:
    case ExpansionStrategy::Star:
      solve_(ExtenderSingle<P, TreeBase>{problem_, parameters, end,
                                         TreeBase{start}});
      break;
    case ExpansionStrategy::Bidir:
      solve_(ExtenderBidirectional<P, TreeBase>{
          problem_, parameters, TreeBase{start}, TreeBase{end}});
      break;
    }
  }

protected:
  P problem_;
};
} // namespace mt_rrt::standard

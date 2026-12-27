/**
 * Author:    Andrea Casalino
 * Created:   16.02.2021
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Extender.hxx>
#include <MT-RRT/ExtenderBidir.h>
#include <MT-RRT/ExtenderSingle.h>
#include <MT-RRT/TreeBase.h>

#include <TestScenarios.h>

namespace mt_rrt::testing {
template <ExpansionStrategy strategy> struct ExtenderSelction {};

template <> struct ExtenderSelction<ExpansionStrategy::Single> {
  using extender_type =
      ExtenderSingle<trivial_problem::TrivialProblem, TreeBase>;
};

template <> struct ExtenderSelction<ExpansionStrategy::Star> {
  using extender_type =
      ExtenderSingle<trivial_problem::TrivialProblem, TreeBase>;
};

template <> struct ExtenderSelction<ExpansionStrategy::Bidir> {
  using extender_type =
      ExtenderBidirectional<trivial_problem::TrivialProblem, TreeBase>;
};

template <typename S, ExpansionStrategy strategy>
struct ExtendTestBase : public trivial_problem::TestScenarioBase<S, strategy> {
  using extender_type = typename ExtenderSelction<strategy>::extender_type;

  ExtendTestBase() : trivial_problem::TestScenarioBase<S, strategy>{} {
    if constexpr (std::is_same_v<extender_type,
                                 ExtenderSingle<trivial_problem::TrivialProblem,
                                                TreeBase>>) {
      extender.emplace(this->problem, this->parameters, this->end.asView(),
                       TreeBase{this->start.asView()});
    } else {
      extender.emplace(this->problem, this->parameters,
                       TreeBase{this->start.asView()},
                       TreeBase{this->end.asView()});
    }
  }

  void solve() {
    extend_many(*extender);
    this->solution = extender->materializeBestSolution();
    extender->materializeAllSolutions(this->diag.all_solutions);
    extender->dumpNodes(this->diag.nodes);
  }

  std::optional<extender_type> extender;
};
} // namespace mt_rrt::testing

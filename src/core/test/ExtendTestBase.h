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

template <trivial_problem::Kind kind, ExpansionStrategy strategy>
struct ExtendTestBase : public TestScenarioBase<kind, strategy> {
  using extender_type = typename ExtenderSelction<strategy>::extender_type;

  ExtendTestBase() : TestScenarioBase<kind, strategy>{} {
    if constexpr (std::is_same_v<extender_type,
                                 ExtenderSingle<trivial_problem::TrivialProblem,
                                                TreeBase>>) {
      extender.emplace(this->data.problem, this->data.paremeters,
                       this->data.end.asView(),
                       TreeBase{this->data.start.asView()});
    } else {
      extender.emplace(this->data.problem, this->data.paremeters,
                       TreeBase{this->data.start.asView()},
                       TreeBase{this->data.end.asView()});
    }
  }

  void solve() {
    extend_many(*extender);
    extender->dumpDiag(this->diag);
  }

  std::optional<extender_type> extender;
};
} // namespace mt_rrt::testing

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
  ExtendTestBase() {
    // TODO init extender
  }

  void solve() {
    // TODO extend

    // TODO populate this->diag values
  }

  // ~ExtendTestBase() {
  //   LogResult recipient;
  //   if constexpr (requires { extender->tree; }) {
  //     nlohmann::to_json(recipient.addToScene("start"),
  //                       extender->tree.root()->data().state);
  //     nlohmann::to_json(recipient.addToScene("end"), extender->target());
  //     recipient.addTree(extender->tree.getNodes());
  //   } else {
  //     nlohmann::to_json(recipient.addToScene("start"),
  //                       extender->trees.first.root()->data().state);
  //     nlohmann::to_json(recipient.addToScene("end"),
  //                       extender->trees.second.root()->data().state);
  //     recipient.addTree(extender->trees.first.getNodes());
  //     recipient.addTree(extender->trees.second.getNodes());
  //   }
  //   for (auto &&solution : extender->materializeAllSolutions()) {
  //     recipient.addSolution(solution);
  //   }

  //   to_json(recipient,
  //   *scenario->problem.connector->getChecker().getBoxes());
  //   Logger::get().add_test_result(recipient.get());
  // }

  using extender_type = typename ExtenderSelction<strategy>::extender_type;
  std::optional<extender_type> extender;
};
} // namespace mt_rrt::testing

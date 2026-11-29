/**
 * Author:    Andrea Casalino
 * Created:   16.02.2021
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <gtest/gtest.h>

#include <MT-RRT/Extender.h>
#include <MT-RRT/ExtenderBidir.h>
#include <MT-RRT/ExtenderSingle.h>

#include <LogResult.h>
#include <Logger.h>
#include <TestScenarios.h>

#include <optional>

namespace mt_rrt::testing {
template <typename TheExtender, ExpansionStrategy ExpansionStrategyT>
struct ExtendTestBase {
  ~ExtendTestBase() {
    LogResult recipient;
    if constexpr (requires { extender->tree; }) {
      nlohmann::to_json(recipient.addToScene("start"),
                        extender->tree.root()->data().state);
      nlohmann::to_json(recipient.addToScene("end"), extender->target());
      recipient.addTree(extender->tree.getNodes());
    } else {
      nlohmann::to_json(recipient.addToScene("start"),
                        extender->trees.first.root()->data().state);
      nlohmann::to_json(recipient.addToScene("end"),
                        extender->trees.second.root()->data().state);
      recipient.addTree(extender->trees.first.getNodes());
      recipient.addTree(extender->trees.second.getNodes());
    }
    for (auto &&solution : extender->materializeAllSolutions()) {
      recipient.addSolution(solution);
    }

    to_json(recipient, *scenario->problem.connector->getChecker().getBoxes());
    Logger::get().add_test_result(recipient.get());
  }

  auto &init(trivial_problem::Kind kind) {
    return scenario.emplace(trivial_problem::make_scenario<ExpansionStrategyT>(
        kind, ExpansionStrategyT));
  }

  std::optional<trivial_problem::ExtendProblem<ExpansionStrategyT>> scenario;
  std::optional<TheExtender> extender;
};
} // namespace mt_rrt::testing

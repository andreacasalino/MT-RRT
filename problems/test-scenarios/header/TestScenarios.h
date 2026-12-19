#pragma once

#include <MT-RRT/Extender.h>
#include <MT-RRT/Planner.h>

#include <Geometry.h>
#include <LogResult.h>
#include <Logger.h>
#include <TrivialProblem.h>

#include <array>

namespace mt_rrt::trivial_problem {
struct Scenario {
  TrivialProblem problem;
  ProblemParameters parameters;
  geom::PointAllocated start;
  geom::PointAllocated end;
};

struct EmptyScenario : Scenario {
  EmptyScenario(ExpansionStrategy strategy);

  Solution optimal;
};

struct NoSolutionScenario : Scenario {
  NoSolutionScenario(ExpansionStrategy strategy);
};

struct SmallObstacleScenario : Scenario {
  SmallObstacleScenario(ExpansionStrategy strategy);

  std::vector<Solution> optimal;
};

struct ClutteredScenario : Scenario {
  ClutteredScenario(ExpansionStrategy strategy);

  Solution optimal;
};

bool is_a_collision_present(const trivial_problem::Checker &scenario,
                            const Solution &sequence);

bool check_all_solutions(const trivial_problem::Checker &scenario,
                         const std::vector<Solution> &solutions,
                         const geom::Point &start, const geom::Point &end);

bool check_loopy_connections(const Nodes &tree);

template <typename scenario, ExpansionStrategy strategy>
struct TestScenarioBase : public scenario {
  TestScenarioBase() : scenario{strategy} {}

  ~TestScenarioBase() {
    LogResult recipient;

    nlohmann::to_json(recipient.addToScene("start"), this->start.asView());
    nlohmann::to_json(recipient.addToScene("end"), this->end.asView());

    for (const auto &tree : this->diag.nodes) {
      recipient.addTree(tree);
    }

    for (const auto &solution : this->diag.all_solutions) {
      recipient.addSolution(solution);
    }

    to_json(recipient, *this->problem.connector->getChecker().getBoxes());
    Logger::get().add_test_result(recipient.get());
  }

  [[nodiscard]] bool check_solutions() {
    if constexpr (requires { this->optimal; }) {
      if (!this->solution.has_value()) {
        return false;
      }

      if (!check_all_solutions(this->problem.connector->getChecker(),
                               diag.all_solutions, this->start, this->end)) {
        return false;
      }

      if constexpr (requires { this->optimal; } &&
                    strategy == ExpansionStrategy::Star) {
        return check_optimality(this->optimal);
      } else {
        return true;
      }
    } else {
      return !solution.has_value();
    }
  }

  std::optional<Solution> solution;
  DiagnosticsInfo<true> diag;
  float optimality_check_toll{0.2f};

private:
  template <typename O> bool check_optimality(const O &optimal) {
    if constexpr (std::is_same_v<O, Solution>) {
      return geom::curve_similarity(*this->solution, optimal) <
             optimality_check_toll;
    } else {
      return std::any_of(
          optimal.begin(), optimal.end(), [&](const auto &candidate) {
            return geom::curve_similarity(*this->solution, candidate) <=
                   optimality_check_toll;
          });
    }
  }
};
} // namespace mt_rrt::trivial_problem

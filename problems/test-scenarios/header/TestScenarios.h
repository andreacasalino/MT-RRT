#pragma once

#include <MT-RRT/Extender.h>
#include <MT-RRT/Planner.h>

#include <Geometry.h>
#include <LogResult.h>
#include <Logger.h>
#include <TrivialProblem.h>

#include <array>

namespace mt_rrt::trivial_problem {
enum class Kind { Empty, NoSolution, SmallObstacle, Cluttered };

struct ScenarioData {
  TrivialProblem problem;
  ProblemParameters parameters;
  geom::PointAllocated start;
  geom::PointAllocated end;

  static ScenarioData make(Kind kind, ExpansionStrategy strategy);
};

template <Kind kind, ExpansionStrategy strategy> struct Scenario {};

template <ExpansionStrategy strategy> struct Scenario<Kind::Empty, strategy> {
  ScenarioData data{ScenarioData::make(Kind::Empty)};

  Solution optimal;
};

template <ExpansionStrategy strategy>
struct Scenario<Kind::NoSolution, strategy> {
  ScenarioData data{ScenarioData::make(Kind::NoSolution)};
};

template <ExpansionStrategy strategy>
struct Scenario<Kind::SmallObstacle, strategy> {
  ScenarioData data{ScenarioData::make(Kind::SmallObstacle)};

  std::array<Solution, 2> optimal;
};

template <ExpansionStrategy strategy>
struct Scenario<Kind::Cluttered, strategy> {
  ScenarioData data{ScenarioData::make(Kind::Cluttered)};

  std::vector<Solution> optimal;
};

template <Kind kind, ExpansionStrategy strategy>
struct TestScenarioBase : public Scenario<kind, strategy> {
  ~TestScenarioBase() {
    nlohmann::to_json(recipient.addToScene("start"), this->data.start.data());
    nlohmann::to_json(recipient.addToScene("end"), this->data.end.data());

    for (const auto &tree : this->diag.nodes) {
      recipient.addTree(tree);
    }

    for (const auto &solution : this->diag.all_solutions) {
      recipient.addSolution(solution);
    }

    to_json(recipient, *this->data.problem.connector->getChecker().getBoxes());
    Logger::get().add_test_result(recipient.get());
  }

  bool check_optimality(TestScenarioBase<kind, strategy> &test, float toll) {
    if constexpr (requires { this->optimal; }) {
      const auto &ref = this->optimal;
      using T = decltype(ref);

      if constexpr (std::is_array_v<T, const Solution &>) {
        return geom::curve_similarity(*this->solution, this->optimal) < toll;
      } else {
        return std::any_of(this->optimal.begin(), this->optimal.end(),
                           [&](const auto &candidate) {
                             return geom::curve_similarity(*this->solution, ,
                                                           candidate) <= toll;
                           });
      }

    } else {
      return !solution.has_value();
    }
  }

  std::optional<Solution> solution;
  DiagnosticsInfo diag;
};

bool is_a_collision_present(const trivial_problem::Checker &scenario,
                            const Solution &sequence);

bool check_solutions(const trivial_problem::Checker &scenario,
                     const std::vector<Solution> &solutions,
                     const geom::Point &start, const geom::Point &end);

bool check_loopy_connections(const Nodes &tree);
} // namespace mt_rrt::trivial_problem

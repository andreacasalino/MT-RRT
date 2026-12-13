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

  static ScenarioData make(Kind kind);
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

  Solution solution;
  DiagnosticsInfo diag;
};

bool is_a_collision_present(const trivial_problem::Checker &scenario,
                            const Solution &sequence);

bool check_solutions(const trivial_problem::Checker &scenario,
                     const std::vector<Solution> &solutions,
                     const geom::Point &start, const geom::Point &end);

bool check_loopy_connections(const Nodes &tree);

template <Kind kind, ExpansionStrategy strategy>
bool check_optimality(TestScenarioBase<kind, strategy> &test);
} // namespace mt_rrt::trivial_problem

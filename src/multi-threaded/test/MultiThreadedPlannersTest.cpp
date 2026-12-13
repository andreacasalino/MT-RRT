#include <gtest/gtest.h>

#include <MT-RRT/EmbarassinglyParallel.h>
// #include <MT-RRT/LinkedTreesPlanner.h>
// #include <MT-RRT/MultiAgentPlanner.h>
// #include <MT-RRT/ParallelizedQueriesPlanner.h>
// #include <MT-RRT/SharedTreePlanner.h>

#include <TestScenarios.h>

#include "ScenariosAndStrategies.h"

namespace mt_rrt::testing {
template <typename PlannerImpl>
using ThePlanner =
    PlannerImpl<typename trivial_problem::TrivialProblem::connector_type,
                typename trivial_problem::TrivialProblem::sampler_type>;

template <typename SAndS> struct MultiThreadedPlannerTest : ::testing::Test {
  template <typename P> PlannerSolution<true> solve_(P &planner) {
    PlannerSolution<true> solution;

    planner.solve(solution, scenario.parameters, scenario.start.asView(),
                  scenario.end.asView());

    return solution;
  }

  trivial_problem::TestScenarioBase<typename SAndS::scenario_type,
                                    SAndS::strategy_type>
      scenario;
};

template <typename SAndS>
struct EmbarassinglyParallelPlannerTest : MultiThreadedPlannerTest<SAndS> {
  void SetUp() override { planner.emplace(std::move(scenario.problem), 2); }

  std::optional<ThePlanner<EmbarassinglyParallelPlanner>> planner;
};

using EmbarassinglyParallelPlannerTestTypes = MAKE_CARTESIAN_TYPES(
    (trivial_problem::EmptyScenario, trivial_problem::NoSolutionScenario,
     trivial_problem::SmallObstacleScenario,
     trivial_problem::ClutteredScenario),
    (ExpansionStrategy::Single, ExpansionStrategy::Bidir,
     ExpansionStrategy::Star));

TYPED_TEST_SUITE(EmbarassinglyParallelPlannerTest,
                 EmbarassinglyParallelPlannerTestTypes);

TYPED_TEST(EmbarassinglyParallelPlannerTest, check_planner) {
  auto solution = this->solve_(*planner);

  if constexpr (!std::is_same_v<typename TypParam::scenario_type,
                                trivial_problem::NoSolutionScenario>) {
    EXPECT_TRUE(solution.solution.has_value());
    EXPECT_FALSE(solution.diagnostics.all_solutions.empty());
    EXPECT_FALSE(solution.diagnostics.nodes.empty());
  }
}
} // namespace mt_rrt::testing

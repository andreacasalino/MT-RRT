#include <gtest/gtest.h>

#include <TestScenarios.h>

#include <MT-RRT/EmbarassinglyParallel.h>
// #include <MT-RRT/LinkedTreesPlanner.h>
// #include <MT-RRT/MultiAgentPlanner.h>
// #include <MT-RRT/ParallelizedQueriesPlanner.h>
// #include <MT-RRT/SharedTreePlanner.h>

#include <TestScenarios.h>

namespace mt_rrt::testing {
template <typename S> struct MultiThreadedPlannerTest : ::testing::Test {
  template <typename P>
  PlannerSolution<true> solve(P &planner, ExpansionStrategy strategy) {
    scenario.parameters.strategy = strategy;

    PlannerSolution<true> solution;

    planner.solve(solution, scenario.parameters, scenario.start.asView(),
                  scenario.end.asView());

    return solution;
  }

  trivial_problem::TestScenarioBase<S, ExpansionStrategy::Single> scenario;
};

using MultiThreadedPlannerTestTypes = ::testing::Types<
    trivial_problem::EmptyScenario, trivial_problem::NoSolutionScenario,
    trivial_problem::SmallObstacleScenario, trivial_problem::ClutteredScenario>;

TYPED_TEST_SUITE(MultiThreadedPlannerTest, MultiThreadedPlannerTestTypes);

TYPED_TEST(MultiThreadedPlannerTest,
           check_embarassingly_parallel_planner_single) {
  EmbarassinglyParallelPlanner planner{std::move(scenario.problem), 2};

  auto solution = this->solve(planner, ExpansionStrategy::Single);

  if (!std::is_same_v<TypeParam, trivial_problem::NoSolutionScenario>) {
    EXPECT_TRUE(solution.solution.has_value());
    EXPECT_FALSE(solution.diagnostics.all_solutions.empty());
    EXPECT_FALSE(solution.diagnostics.nodes.empty());
  }
}

TYPED_TEST(MultiThreadedPlannerTest,
           check_embarassingly_parallel_planner_bidr) {
  EmbarassinglyParallelPlanner planner{std::move(scenario.problem), 2};

  auto solution = this->solve(planner, ExpansionStrategy::Bidir);

  if (!std::is_same_v<TypeParam, trivial_problem::NoSolutionScenario>) {
    EXPECT_TRUE(solution.solution.has_value());
    EXPECT_FALSE(solution.diagnostics.all_solutions.empty());
    EXPECT_FALSE(solution.diagnostics.nodes.empty());
  }
}

TYPED_TEST(MultiThreadedPlannerTest,
           check_embarassingly_parallel_planner_star) {
  EmbarassinglyParallelPlanner planner{std::move(scenario.problem), 2};

  auto solution = this->solve(planner, ExpansionStrategy::Star);

  if (!std::is_same_v<TypeParam, trivial_problem::NoSolutionScenario>) {
    EXPECT_TRUE(solution.solution.has_value());
    EXPECT_FALSE(solution.diagnostics.all_solutions.empty());
    EXPECT_FALSE(solution.diagnostics.nodes.empty());
    EXPECT_TRUE(this->check_optimality(0.2f));
  }
}
} // namespace mt_rrt::testing

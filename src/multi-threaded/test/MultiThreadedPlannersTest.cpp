#include <gtest/gtest.h>

#include <MT-RRT/EmbarassinglyParallel.h>
// #include <MT-RRT/LinkedTreesPlanner.h>
// #include <MT-RRT/MultiAgentPlanner.h>
// #include <MT-RRT/ParallelizedQueriesPlanner.h>
// #include <MT-RRT/SharedTreePlanner.h>

#include <TestScenarios.h>

namespace mt_rrt::testing {
// using EmbarassinglyParallelPlannerTestTypes = MAKE_CARTESIAN_TYPES(
//     (trivial_problem::EmptyScenario, trivial_problem::NoSolutionScenario,
//      trivial_problem::SmallObstacleScenario,
//      trivial_problem::ClutteredScenario),
//     (ExpansionStrategy::Single, ExpansionStrategy::Bidir,
//      ExpansionStrategy::Star));

TEST(EmbarassinglyParallelPlannerTest, single_empty) {
  trivial_problem::TestScenarioBase<trivial_problem::EmptyScenario,
                                    ExpansionStrategy::Single>
      scenario;

  EmbarassinglyParallelPlanner<trivial_problem::TrivialProblem> planner{
      std::move(scenario.problem), 2};

  PlannerSolution<true> solution;

  planner.solve(solution, scenario.parameters, scenario.start.asView(),
                scenario.end.asView());

  EXPECT_TRUE(solution.solution.has_value());
  EXPECT_FALSE(solution.diagnostics.all_solutions.empty());
  EXPECT_FALSE(solution.diagnostics.nodes.empty());
}
} // namespace mt_rrt::testing

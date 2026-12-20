#include <gtest/gtest.h>

#include <MT-RRT/StandardPlanner.h>

#include <TestScenarios.h>

namespace mt_rrt::testing {
TEST(StandardPlannerTest, check_standard_planner) {
  trivial_problem::TestScenarioBase<trivial_problem::ClutteredScenario,
                                    ExpansionStrategy::Bidir>
      scenario;
  standard::Planner<trivial_problem::TrivialProblem> planner{
      std::move(scenario.problem)};

  PlannerSolution<true> solution;
  planner.solve(solution, scenario.parameters, scenario.start.asView(),
                scenario.end.asView());

  EXPECT_TRUE(solution.solution.has_value());
  EXPECT_FALSE(solution.diagnostics.value.all_solutions.empty());
  EXPECT_FALSE(solution.diagnostics.value.nodes.empty());
}
} // namespace mt_rrt::testing

#include <gtest/gtest.h>

#include <TestScenarios.h>

#include "MultiThreadedPlannerTestBase.h"

namespace mt_rrt::testing {
TEST(EmbarassinglyParallelPlannerTest, EmptyScenario_Single) {
  MultiThreadedPlannerTestBase<trivial_problem::EmptyScenario,
                               ExpansionStrategy::Single>
      test_base;

  test_base.template solve<EmbarassinglyParallelPlanner>();

  EXPECT_TRUE(test_base.the_scenario.check_solution());
}

TEST(EmbarassinglyParallelPlannerTest, EmptyScenario_Bidir) {
  MultiThreadedPlannerTestBase<trivial_problem::EmptyScenario,
                               ExpansionStrategy::Bidir>
      test_base;

  test_base.template solve<EmbarassinglyParallelPlanner>();

  EXPECT_TRUE(test_base.the_scenario.check_solution());
}

TEST(EmbarassinglyParallelPlannerTest, EmptyScenario_Star) {
  MultiThreadedPlannerTestBase<trivial_problem::EmptyScenario,
                               ExpansionStrategy::Star>
      test_base;

  test_base.template solve<EmbarassinglyParallelPlanner>();

  EXPECT_TRUE(test_base.the_scenario.check_solution());
}

TEST(EmbarassinglyParallelPlannerTest, NoSolutionScenario_Single) {
  MultiThreadedPlannerTestBase<trivial_problem::NoSolutionScenario,
                               ExpansionStrategy::Single>
      test_base;

  test_base.template solve<EmbarassinglyParallelPlanner>();

  EXPECT_TRUE(test_base.the_scenario.check_solution());
}

TEST(EmbarassinglyParallelPlannerTest, NoSolutionScenario_Bidir) {
  MultiThreadedPlannerTestBase<trivial_problem::NoSolutionScenario,
                               ExpansionStrategy::Bidir>
      test_base;

  test_base.template solve<EmbarassinglyParallelPlanner>();

  EXPECT_TRUE(test_base.the_scenario.check_solution());
}

TEST(EmbarassinglyParallelPlannerTest, NoSolutionScenario_Star) {
  MultiThreadedPlannerTestBase<trivial_problem::NoSolutionScenario,
                               ExpansionStrategy::Star>
      test_base;

  test_base.template solve<EmbarassinglyParallelPlanner>();

  EXPECT_TRUE(test_base.the_scenario.check_solution());
}

TEST(EmbarassinglyParallelPlannerTest, SmallObstacleScenario_Single) {
  MultiThreadedPlannerTestBase<trivial_problem::SmallObstacleScenario,
                               ExpansionStrategy::Single>
      test_base;

  test_base.template solve<EmbarassinglyParallelPlanner>();

  EXPECT_TRUE(test_base.the_scenario.check_solution());
}

TEST(EmbarassinglyParallelPlannerTest, SmallObstacleScenario_Bidir) {
  MultiThreadedPlannerTestBase<trivial_problem::SmallObstacleScenario,
                               ExpansionStrategy::Bidir>
      test_base;

  test_base.template solve<EmbarassinglyParallelPlanner>();

  EXPECT_TRUE(test_base.the_scenario.check_solution());
}

TEST(EmbarassinglyParallelPlannerTest, SmallObstacleScenario_Star) {
  MultiThreadedPlannerTestBase<trivial_problem::SmallObstacleScenario,
                               ExpansionStrategy::Star>
      test_base;

  test_base.template solve<EmbarassinglyParallelPlanner>();

  EXPECT_TRUE(test_base.the_scenario.check_solution());
}

TEST(EmbarassinglyParallelPlannerTest, ClutteredScenario_Single) {
  MultiThreadedPlannerTestBase<trivial_problem::ClutteredScenario,
                               ExpansionStrategy::Single>
      test_base;

  test_base.template solve<EmbarassinglyParallelPlanner>();

  EXPECT_TRUE(test_base.the_scenario.check_solution());
}

TEST(EmbarassinglyParallelPlannerTest, ClutteredScenario_Bidir) {
  MultiThreadedPlannerTestBase<trivial_problem::ClutteredScenario,
                               ExpansionStrategy::Bidir>
      test_base;

  test_base.template solve<EmbarassinglyParallelPlanner>();

  EXPECT_TRUE(test_base.the_scenario.check_solution());
}

TEST(EmbarassinglyParallelPlannerTest, ClutteredScenario_Star) {
  MultiThreadedPlannerTestBase<trivial_problem::ClutteredScenario,
                               ExpansionStrategy::Star>
      test_base;

  test_base.template solve<EmbarassinglyParallelPlanner>();

  EXPECT_TRUE(test_base.the_scenario.check_solution());
}

} // namespace mt_rrt::testing

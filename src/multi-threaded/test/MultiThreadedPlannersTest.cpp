#include <gtest/gtest.h>

#include <TestScenarios.h>

#include "MultiThreadedPlannerTestBase.h"

namespace mt_rrt::testing {
TEST(EmbarassinglyParallelPlannerTest, single_empty) {
  MultiThreadedPlannerTestBase<trivial_problem::EmptyScenario,
                               ExpansionStrategy::Single>
      test_base;

  test_base.template solve<EmbarassinglyParallelPlanner>();

  EXPECT_TRUE(test_base.the_scenario.check_solution());
}
} // namespace mt_rrt::testing

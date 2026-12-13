#include <gtest/gtest.h>

#include <MT-RRT/TreeBase.h>

#include "ExtendTestBase.h"

namespace mt_rrt::testing {
template <typename S> struct ExtendStarTest : ::testing::Test {};

using ExtendStarTestTypes =
    ::testing::Types<trivial_problem::EmptyScenario,
                     trivial_problem::SmallObstacleScenario,
                     trivial_problem::ClutteredScenario>;

TYPED_TEST_SUITE(ExtendStarTest, ExtendStarTestTypes);

TYPED_TEST(ExtendStarTest, check_optimality) {
  ExtendTestBase<TypeParam, ExpansionStrategy::Star> the_test;

  the_test.solve();

  ASSERT_FALSE(the_test.diag.all_solutions.empty());
  ASSERT_TRUE(check_solutions(the_test.problem.connector->getChecker(),
                              the_test.diag.all_solutions, the_test.start,
                              the_test.end));
  ASSERT_TRUE(the_test.check_optimality(0.2f));
}
} // namespace mt_rrt::testing

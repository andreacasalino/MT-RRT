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

  ASSERT_TRUE(the_test.check_solutions());
}
} // namespace mt_rrt::testing

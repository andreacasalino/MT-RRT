#include <gtest/gtest.h>

#include <MT-RRT/TreeBase.h>

#include "ExtendTestBase.h"

namespace mt_rrt::testing {
template <typename S> struct ExtendStarTest : ::testing::Test {};

using ExtendStarTestTypes =
    ::testing::Types<trivial_problem::EmptyScenario,
                     trivial_problem::SmallObstacleScenario,
                     trivial_problem::ClutteredScenario>;

// 3. Associate the test fixture with the list of types
TYPED_TEST_SUITE(ExtendStarTest, ExtendStarTestTypes);

// struct ExtendStarTestFixture :
// ::testing::TestWithParam<trivial_problem::Kind> {
//   std::vector<mt_rrt::Solution>
//   possibleOptimalSolutions(std::span<const float> start,
//                            std::span<const float> end) const {
//     auto to_array_ = [](std::span<const float> point) {
//       return std::array<float, 2>{point[0], point[1]};
//     };

//     switch (GetParam()) {
//     case trivial_problem::Kind::Empty:
//       return {trivial_problem::solution_from_points(
//           {to_array_(start), to_array_(end)})};
//     case trivial_problem::Kind::SmallObstacle:
//       return {trivial_problem::solution_from_points(
//                   {to_array_(start), {-0.8f, 0.8f}, to_array_(end)}),
//               trivial_problem::solution_from_points(
//                   {to_array_(start), {0.8f, -0.8f}, to_array_(end)})};
//     default:
//       // case trivial_problem::Kind::Cluttered:
//       return {trivial_problem::solution_from_points(
//           {to_array_(start), {1.f / 3.f, 0}, to_array_(end)})};
//     }
//   }
// };

TYPED_TEST(ExtendStarTest, check_optimality) {
  TestScenarioBase<TypeParam, ExpansionStrategy::Star> the_test;

  the_test.solve();

  ASSERT_FALSE(this->diag.solutions.empty());
  ASSERT_TRUE(check_solutions(*the_test.proble.getChecker(),
                              this->diag.solutions, the_test.start,
                              the_test.end));
  ASSERT_TRUE(this->check_optimality(0.2f));
}
} // namespace mt_rrt::testing

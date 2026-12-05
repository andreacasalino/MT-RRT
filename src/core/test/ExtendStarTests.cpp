#include <gtest/gtest.h>

#include <MT-RRT/TreeBase.h>

#include "ExtendTestBase.h"

namespace mt_rrt::testing {
using TheExtender =
    ExtenderSingle<trivial_problem::Connector, HyperBox, TreeBase>;

struct ExtendStarTestFixture : ::testing::TestWithParam<trivial_problem::Kind> {
  std::vector<mt_rrt::Solution>
  possibleOptimalSolutions(std::span<const float> start,
                           std::span<const float> end) const {
    auto to_array_ = [](std::span<const float> point) {
      return std::array<float, 2>{point[0], point[1]};
    };

    switch (GetParam()) {
    case trivial_problem::Kind::Empty:
      return {trivial_problem::solution_from_points(
          {to_array_(start), to_array_(end)})};
    case trivial_problem::Kind::SmallObstacle:
      return {trivial_problem::solution_from_points(
                  {to_array_(start), {-0.8f, 0.8f}, to_array_(end)}),
              trivial_problem::solution_from_points(
                  {to_array_(start), {0.8f, -0.8f}, to_array_(end)})};
    default:
      // case trivial_problem::Kind::Cluttered:
      return {trivial_problem::solution_from_points(
          {to_array_(start), {1.f / 3.f, 0}, to_array_(end)})};
    }
  }
};

TEST_P(ExtendStarTestFixture, search) {
  ExtendTestBase<TheExtender, ExpansionStrategy::Star> base;
  auto &[problem, parameters, start, end] = base.init(GetParam());
  base.extender.emplace(problem, parameters, end.asView(), start.asView());

  extend_many(*base.extender);

  ASSERT_FALSE(base.extender->getSolutions().empty());
  auto all_solutions = base.extender->materializeAllSolutions();
  ASSERT_FALSE(all_solutions.empty());

  bool solutions_ok =
      check_solutions(problem.connector->getChecker(),
                      base.extender->materializeAllSolutions(), start, end);
  ASSERT_TRUE(solutions_ok);

  auto optimal_paths = possibleOptimalSolutions(start.asView(), end.asView());

  bool is_optimal =
      std::any_of(optimal_paths.begin(), optimal_paths.end(),
                  [seq = base.extender->materializeBestSolution().value()](
                      const auto &candidate) {
                    return geom::curve_similarity(seq, candidate) <= 0.2f;
                  });
  EXPECT_TRUE(is_optimal);
}

INSTANTIATE_TEST_CASE_P(ExtendStarTest, ExtendStarTestFixture,
                        ::testing::Values(trivial_problem::Kind::Empty,
                                          trivial_problem::Kind::SmallObstacle,
                                          trivial_problem::Kind::Cluttered));
} // namespace mt_rrt::testing

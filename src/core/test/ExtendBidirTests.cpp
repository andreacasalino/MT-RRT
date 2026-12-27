#include <gtest/gtest.h>

#include <MT-RRT/TreeBase.h>

#include "ExtendTestBase.h"

namespace mt_rrt::testing {
TEST(ExtendBidirTest, nodes_deterministically_steered_only_once) {
  ExtendTestBase<trivial_problem::EmptyScenario, ExpansionStrategy::Bidir>
      the_test;
  the_test.parameters.determinism.set(1.f);

  the_test.solve();

  ASSERT_EQ(the_test.diag.all_solutions.size(), 1);

  std::vector<Solution> all_solutions;
  the_test.extender->materializeAllSolutions(all_solutions);

  bool solutions_ok =
      check_all_solutions(the_test.problem.connector->getChecker(),
                          std::move(all_solutions),
                          the_test.start, the_test.end);
  ASSERT_TRUE(solutions_ok);
}

TEST(ExtendBidirTest, only_random) {
  ExtendTestBase<trivial_problem::EmptyScenario, ExpansionStrategy::Bidir>
      the_test;
  the_test.parameters.determinism.set(0.f);

  the_test.solve();

  ASSERT_TRUE(the_test.diag.all_solutions.empty());
}

template <typename S> struct ExtendBidirTest : ::testing::Test {};

using ExtendBidirTestTypes = ::testing::Types<
    trivial_problem::EmptyScenario, trivial_problem::NoSolutionScenario,
    trivial_problem::SmallObstacleScenario, trivial_problem::ClutteredScenario>;

TYPED_TEST_SUITE(ExtendBidirTest, ExtendBidirTestTypes);

TYPED_TEST(ExtendBidirTest, search) {
  ExtendTestBase<trivial_problem::EmptyScenario, ExpansionStrategy::Bidir>
      the_test;

  the_test.solve();

  ASSERT_TRUE(the_test.check_solutions());
}
} // namespace mt_rrt::testing

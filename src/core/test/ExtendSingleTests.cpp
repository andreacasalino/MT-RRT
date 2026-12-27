#include <gtest/gtest.h>

#include <MT-RRT/TreeBase.h>

#include "ExtendTestBase.h"

namespace mt_rrt::testing {
TEST(ExtendSingleTest, nodes_deterministically_steered_only_once) {
  ExtendTestBase<trivial_problem::EmptyScenario, ExpansionStrategy::Single>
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

TEST(ExtendSingleTest, only_random) {
  ExtendTestBase<trivial_problem::EmptyScenario, ExpansionStrategy::Single>
      the_test;
  the_test.parameters.determinism.set(0.f);

  the_test.solve();

  ASSERT_TRUE(the_test.diag.all_solutions.empty());
}

template <typename S> struct ExtendSingleTest : ::testing::Test {};

using ExtendSingleTestTypes = ::testing::Types<
    trivial_problem::EmptyScenario, trivial_problem::NoSolutionScenario,
    trivial_problem::SmallObstacleScenario, trivial_problem::ClutteredScenario>;

TYPED_TEST_SUITE(ExtendSingleTest, ExtendSingleTestTypes);

TYPED_TEST(ExtendSingleTest, search) {
  ExtendTestBase<trivial_problem::EmptyScenario, ExpansionStrategy::Single>
      the_test;

  the_test.solve();

  ASSERT_TRUE(the_test.check_solutions());
}
} // namespace mt_rrt::testing

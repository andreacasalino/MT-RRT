// #include <gtest/gtest.h>

// #include <MT-RRT/TreeBase.h>

// #include "ExtendTestBase.h"

// namespace mt_rrt::testing {
// using TheExtender =
//     ExtenderSingle<trivial_problem::Connector, HyperBox, TreeBase>;

// TEST(ExtendSingleTest, nodes_deterministically_steered_only_once) {
//   ExtendTestBase<TheExtender, ExpansionStrategy::Single> base;
//   auto &[problem, parameters, start, end] =
//       base.init(trivial_problem::Kind::Empty);
//   parameters.determinism.set(1.f);
//   base.extender.emplace(problem, parameters, end.asView(), start.asView());

//   extend_many(*base.extender);

//   ASSERT_EQ(base.extender->getSolutions().size(), 1);

//   bool solutions_ok =
//       check_solutions(problem.connector->getChecker(),
//                       base.extender->materializeAllSolutions(), start, end);
//   ASSERT_TRUE(solutions_ok);
// }

// TEST(ExtendSingleTest, only_random) {
//   ExtendTestBase<TheExtender, ExpansionStrategy::Single> base;
//   auto &[problem, parameters, start, end] =
//       base.init(trivial_problem::Kind::Empty);
//   parameters.determinism.set(0.f);
//   base.extender.emplace(problem, parameters, end.asView(), start.asView());

//   extend_many(*base.extender);

//   ASSERT_TRUE(base.extender->getSolutions().empty());
// }

// struct ExtendSingleTestFixture
//     : ::testing::TestWithParam<trivial_problem::Kind> {};

// TEST_P(ExtendSingleTestFixture, search) {
//   ExtendTestBase<TheExtender, ExpansionStrategy::Single> base;
//   auto &[problem, parameters, start, end] = base.init(GetParam());
//   base.extender.emplace(problem, parameters, end.asView(), start.asView());

//   extend_many(*base.extender);

//   if (GetParam() == trivial_problem::Kind::NoSolution) {
//     ASSERT_TRUE(base.extender->getSolutions().empty());
//   } else {
//     ASSERT_FALSE(base.extender->getSolutions().empty());

//     bool solutions_ok =
//         check_solutions(problem.connector->getChecker(),
//                         base.extender->materializeAllSolutions(), start,
//                         end);
//     ASSERT_TRUE(solutions_ok);
//   }
// }

// INSTANTIATE_TEST_CASE_P(ExtendSingleTest, ExtendSingleTestFixture,
//                         ::testing::Values(trivial_problem::Kind::Empty,
//                                           trivial_problem::Kind::NoSolution,
//                                           trivial_problem::Kind::SmallObstacle,
//                                           trivial_problem::Kind::Cluttered));

// } // namespace mt_rrt::testing

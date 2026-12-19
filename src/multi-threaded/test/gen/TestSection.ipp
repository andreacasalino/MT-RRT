TEST($THE_PLANNER_Test, $THE_SCENARIO_$THE_STRATEGY) {
  MultiThreadedPlannerTestBase<trivial_problem::$THE_SCENARIO,
                               ExpansionStrategy::$THE_STRATEGY>
      test_base;

  test_base.template solve<$THE_TYPE_PLANNER>();

  EXPECT_TRUE(test_base.the_scenario.check_solutions());
}

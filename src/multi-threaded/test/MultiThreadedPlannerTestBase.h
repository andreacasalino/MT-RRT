/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/EmbarassinglyParallel.h>
#include <MT-RRT/ParallelizedQueries.hxx>
#include <MT-RRT/SharedTreesPlanner.h>

#include <TrivialProblem.h>

namespace mt_rrt::testing {
template <typename scenario, ExpansionStrategy strategy>
struct MultiThreadedPlannerTestBase {
  MultiThreadedPlannerTestBase() = default;

  trivial_problem::TestScenarioBase<trivial_problem::EmptyScenario,
                                    ExpansionStrategy::Single>
      the_scenario;

  PlannerSolution<true> solution;

  template <template <typename> class MTPlanner> void solve() {
    auto solve_ = [&](auto solver) {
      solver->solve(solution, the_scenario.parameters,
                    the_scenario.start.asView(), the_scenario.end.asView());
    };

    using P = MTPlanner<trivial_problem::TrivialProblem>;

    if constexpr (std::is_same_v<P, embarassingly_parallel::Planner<
                                        trivial_problem::TrivialProblem>>) {
      auto solver = std::make_unique<P>(std::move(the_scenario.problem), 2);
      solve_(std::move(solver));
    } else if constexpr (std::is_same_v<P,
                                        embarassingly_parallel::Planner<
                                            trivial_problem::TrivialProblem>>) {
      auto solver = std::make_unique<P>(std::move(the_scenario.problem), 2);
      solve_(std::move(solver));
    }
    else if constexpr (std::is_same_v<P, shared_trees::Planner<
                                        trivial_problem::TrivialProblem>>) {
      auto solver = std::make_unique<P>(std::move(the_scenario.problem), 2);
      solve_(std::move(solver));
    }
  }
};
} // namespace mt_rrt::testing

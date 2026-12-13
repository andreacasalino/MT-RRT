/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Nodes.h>
#include <MT-RRT/Solution.h>
#include <MT-RRT/Types.h>

#include <chrono>
#include <optional>
#include <type_traits>

namespace mt_rrt {
template <bool Diagnostics> struct DiagnosticsInfo {};

template <> struct DiagnosticsInfo<true> {
  std::vector<Solution> all_solutions;
  std::vector<Nodes> nodes;
};

/**
 * @brief Groups all the information characterizing a found solution
 */
template <bool Diagnostics> struct PlannerSolution {
  /**
   * @brief computation time spent for obtaining the solution, or trying to get
   * one.
   */
  std::chrono::nanoseconds time;

  /**
   * @brief iterations spent for obtaining the solution, or trying to get
   * one.
   */
  std::size_t iterations;

  /**
   * @brief The sequence of states forming the solution to the planning
   * problem. Is empty in case a solution was not found
   */
  std::optional<Solution> solution;

  DiagnosticsInfo<Diagnostics> diagnostics;
};

/**
 * @brief In order to solve any kind of problem you need to build a kind of
 * Planner, passing for sure the @ProblemDescription.
 * The same @Planner, can be used to solve (one at a time) multiple problems,
 * calling many times Planner::solve(...), possibly using different (or not)
 * @Parameters every time.
 *
 * When enabling SHOW_PLANNER_PROGRESS, all instantiated planners will display
 * the iterations in the console while running. This could be done mainly for
 * debug purpose and you should be aware that this of course affects
 * performances.
 */
template <typename P, bool Diagnostics>
concept Planner = requires(P obj, PlannerSolution<Diagnostics> &recipient,
                           ProblemParameters parameters,
                           std::span<const float> start,
                           std::span<const float> end) {
  { obj.solve(recipient, parameters, start, end) } -> std::same_as<void>;
};

template <typename P, bool Diagnostics>
void solve(P &planner, PlannerSolution<Diagnostics> &recipient,
           ProblemParameters parameters, std::span<const float> start,
           std::span<const float> end) {
  auto begin_tp = std::chrono::high_resolution_clock::now();
  planner.solve(recipient, parameters, start, end);
  auto end_tp =
      std::chrono::high_resolution_clock::now(); // TODO use steady clock ?
  recipient.time =
      std::chrono::duration_cast<std::chrono::nanoseconds>(begin_tp - end_tp);
}
} // namespace mt_rrt

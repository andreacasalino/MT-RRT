/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Connector.h>
#include <MT-RRT/Planner.h>
#include <MT-RRT/Problem.h>
#include <MT-RRT/Sampler.h>
#include <MT-RRT/Solution.h>
#include <MT-RRT/Tree.h>
#include <MT-RRT/Types.h>
#include <MT-RRT/Utils.hxx>

#include <deque>
#include <optional>
#include <ranges>
#include <variant>

namespace mt_rrt {
template <Connector C, typename T>
const Node *find_nearest_neighbour(std::span<const float> state, const T &tree,
                                   const C &connector);

template <typename S>
concept FoundSolution = requires(const S obj_const) {
  { obj_const.costTot } -> std::same_as<const float &>;

  { obj_const.materialize() } -> std::same_as<Solution>;
};

template <Connector C, Sampler S, FoundSolution Sol> class Extender {
public:
  std::optional<Solution> materializeBestSolution() const;

  std::vector<Solution> materializeAllSolutions() const;

  const auto &getSolutions() const { return solutions_; }

  void pushSolution(Sol &&to_add) {
    solutions_.emplace_back(std::forward<Sol>(to_add));
  }

  const auto &problem() const { return problem_; };

  const auto &parameters() const { return parameters_; }

  const auto &getDeterminismRegulator() const { return determinismRegulator_; }

  template <bool Diagnostics>
  void dump(PlannerSolution<Diagnostics> &recipient) {
    if (auto best_sol = this->materializeBestSolution(); best_sol.has_value()) {
      if (!recipient.solution.has_value() ||
          best_sol->cost() < recipient.solution->cost()) {
        recipient.solution = std::move(best_sol);
      }
    }
  }

protected:
  Extender(Problem<C, S> &problem, ProblemParameters parameters)
      : problem_{problem}, parameters_{parameters},
        determinismRegulator_{problem.sampler->sampleSeed(),
                              parameters.determinism} {}

  template <typename T, typename OnExtensionNotPossible, typename OnSteered>
  void extend_to_sampled(std::span<const float> target, T &tree,
                         OnExtensionNotPossible on_not_possible,
                         OnSteered on_steered) {
    this->template extend_<T, false>(target, tree, on_not_possible,
                                     std::monostate{}, on_steered);
  }

  template <typename T, typename OnExtensionNotPossible,
            typename OnTargetReached, typename OnSteered>
  void extend_to_target(std::span<const float> target, T &tree,
                        OnExtensionNotPossible on_not_possible,
                        OnTargetReached on_target_reached,
                        OnSteered on_steered) {
    this->template extend_<T, true>(target, tree, on_not_possible,
                                    on_target_reached, on_steered);
  }

  std::span<const float> sampleState() {
    static thread_local std::vector<float> buffer;
    buffer.clear();
    problem_.sampler->sampleState(buffer);
    return buffer;
  }

private:
  template <tree::HasBasicMethods T, bool IsDeterministic,
            typename OnExtensionNotPossible, typename OnTargetReached,
            typename OnSteered>
  void extend_(std::span<const float> target, T &tree,
               OnExtensionNotPossible on_not_possible,
               OnTargetReached on_target_reached, OnSteered on_steered);

  Problem<C, S> &problem_;
  ProblemParameters parameters_;
  std::vector<Sol> solutions_;
  DeterminismRegulator determinismRegulator_;

  std::vector<float> steer_buffer_;
};
} // namespace mt_rrt

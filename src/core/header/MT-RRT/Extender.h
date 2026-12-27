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
#include <MT-RRT/query/NearestNeighbour.h>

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

template <IsProblem P, FoundSolution Sol> class Extender {
public:
  std::optional<Solution> materializeBestSolution() const;

  void materializeAllSolutions(std::vector<Solution>& recipient) const;

  const auto &getSolutions() const { return solutions_; }

  void pushSolution(Sol &&to_add) {
    solutions_.emplace_back(std::forward<Sol>(to_add));
  }

  const auto &problem() const { return problem_; };

  const auto &parameters() const { return parameters_; }

  const auto &getDeterminismRegulator() const { return determinismRegulator_; }

protected:
  Extender(P &problem, ProblemParameters parameters)
      : problem_{problem}, parameters_{parameters},
        determinismRegulator_{problem.sampler->sampleSeed(),
                              parameters.determinism} {}

  template <typename T>
  std::optional<Steered> extend_to_sampled(std::span<const float> target,
                                           T &tree) {
    return this->template extend_<T, false>(target, tree, std::monostate{});
  }

  template <typename T, typename OnTargetReached>
  std::optional<Steered> extend_to_target(std::span<const float> target,
                                          T &tree,
                                          OnTargetReached on_target_reached) {
    return this->template extend_<T, true>(target, tree,
                                           std::move(on_target_reached));
  }

  std::span<const float> sampleState() {
    static thread_local std::vector<float> buffer;
    buffer.clear();
    problem_.sampler->sampleState(buffer);
    return buffer;
  }

private:
  template <tree::HasBasicMethods T, bool IsDeterministic,
            typename OnTargetReached>
  std::optional<Steered> extend_(std::span<const float> target, T &tree,
                                 OnTargetReached on_target_reached);

  P &problem_;
  ProblemParameters parameters_;
  std::vector<Sol> solutions_;
  DeterminismRegulator determinismRegulator_;

  std::vector<float> steer_buffer_;
};

template<typename E, bool Diagnostics>
void dumpSolution(PlannerSolution<Diagnostics> &recipient, E& extender) {
  if (auto best_sol = extender.materializeBestSolution(); best_sol.has_value()) {
    if (!recipient.solution.has_value() ||
        best_sol->cost() < recipient.solution->cost()) {
      recipient.solution = std::move(best_sol);
    }
  }
}

template<typename E, bool Diagnostics>
void dump(PlannerSolution<Diagnostics> &recipient, E& extender) {
  dumpSolution(recipient, extender);

  if constexpr (Diagnostics) {
    auto& diag = recipient.diagnostics.value;
    extender.materializeAllSolutions(diag.all_solutions);
    extender.dumpNodes(diag.nodes);
  }
}
} // namespace mt_rrt

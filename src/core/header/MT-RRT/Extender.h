/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Connector.h>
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

using ExtendNotPossible = std::monostate;
struct TargetReached {
  Positive cost2Go;
  // the existing node in the tree, from which the target is reachable
  const Node *pivot;
};
struct Steered {
  const Node *steered;
};
using ExtendResult = std::variant<ExtendNotPossible, TargetReached, Steered>;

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

protected:
  Extender(Problem<C, S> &problem, ProblemParameters parameters)
      : problem_{problem}, parameters_{parameters},
        determinismRegulator_{problem.sampler->sampleSeed(),
                              parameters.determinism} {}

  template <tree::HasBasicMethods T, bool IsDeterministic,
            typename SteeredExtraProcess>
  ExtendResult extend_(std::span<const float> target, T &tree,
                       SteeredExtraProcess extra_process);

  std::span<const float> sampleState() {
    static thread_local std::vector<float> buffer;
    buffer.clear();
    problem_.sampler->sampleState(buffer);
    return buffer;
  }

private:
  Problem<C, S> &problem_;
  ProblemParameters parameters_;
  std::vector<Sol> solutions_;
  DeterminismRegulator determinismRegulator_;
};

namespace detail {
template <ExpansionStrategy Strgy, typename E, bool IsBestEffort,
          typename SolutionFoundElsewhere>
std::size_t extend_many(E &ext, std::size_t iter_max,
                        SolutionFoundElsewhere check) {
  std::size_t iter = 0;
  for (; iter < iter_max; ++iter) {
    ext.extend();
    bool sol_found = !ext.getSolutions().empty();

    if constexpr (IsBestEffort) {
      if constexpr (std::is_same_v<SolutionFoundElsewhere,
                                   std::shared_ptr<std::atomic_bool>>) {
        if (check->load(std::memory_order_relaxed)) {
          break;
        }
        if (sol_found) {
          check->store(true, std::memory_order_relaxed);
        }
      }

      if (sol_found) {
        break;
      }
    }
  }
  return iter;
}

template <ExpansionStrategy Strgy, typename E, typename SolutionFoundElsewhere>
std::size_t extend_many_wrapper(E &ext, SolutionFoundElsewhere check) {
  const auto &pars = ext.parameters();
  if (pars.best_effort) {
    return extend_many<Strgy, E, true>(ext, pars.iterations.get(), check);
  } else {
    return extend_many<Strgy, E, false>(ext, pars.iterations.get(), check);
  }
}
} // namespace detail

template <ExpansionStrategy Strgy, typename E> std::size_t extend_many(E &ext) {
  return detail::extend_many_wrapper<Strgy>(ext, std::monostate{});
}

template <ExpansionStrategy Strgy, typename E>
std::size_t extend_many(E &ext,
                        std::shared_ptr<std::atomic_bool> shared_check) {
  return detail::extend_many_wrapper<Strgy>(ext, shared_check);
}

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

template <Connector C, typename T>
const Node *find_nearest_neighbour(std::span<const float> state, const T &tree,
                                   const C &connector) {
  if constexpr (tree::HasCustomNearestNeighbour<T, C>) {
    return tree.nearestNeighbour(state, connector).closest;
  }

  else if constexpr (tree::HasIter<T>) {
    NearestNeighbour query{state};
    for_each_nodes(tree.iter(), [&](const Node &candidate) {
      query.update(candidate, connector);
    });
    return query.closest;
  }
}

template <Connector C, Sampler S, FoundSolution Sol>
template <tree::HasBasicMethods T, bool IsDeterministic,
          typename SteeredExtraProcess>
ExtendResult Extender<C, S, Sol>::extend_(std::span<const float> target,
                                          T &tree,
                                          SteeredExtraProcess extra_process) {
  const Node *nearest =
      find_nearest_neighbour(target, tree, *problem_.connector);
  if (!nearest) {
    return ExtendNotPossible{};
  }
  if constexpr (IsDeterministic) {
    if (!determinismRegulator_.insert(*nearest, target.data())) {
      return ExtendNotPossible{};
    }
  }

  static thread_local std::vector<float> steer_buffer;
  steer_buffer.clear();

  auto steer_result =
      problem_.connector->steer(nearest->data().state, target, steer_buffer);
  if (!steer_result.has_value()) {
    return ExtendNotPossible{};
  }
  if constexpr (IsDeterministic) {
    if (steer_result->target_was_reached) {
      return TargetReached{steer_result->cost2Go, nearest};
    }
  }

  const Node *steer_node =
      tree.internalize(steer_buffer, *nearest, steer_result->cost2Go);

  auto res = Steered{steer_node};
  if constexpr (!std::is_same_v<SteeredExtraProcess, std::monostate>) {
    extra_process(res);
  }
  return res;
}

template <Connector C, Sampler S, FoundSolution Sol>
std::optional<Solution> Extender<C, S, Sol>::materializeBestSolution() const {
  auto it_best = std::min_element(
      solutions_.begin(), solutions_.end(),
      [&](const auto &a, const auto &b) { return a.costTot < b.costTot; });

  return it_best == solutions_.end()
             ? std::nullopt
             : std::make_optional(it_best->materialize());
}

template <Connector C, Sampler S, FoundSolution Sol>
std::vector<Solution> Extender<C, S, Sol>::materializeAllSolutions() const {
  auto rng = solutions_ | std::views::transform([](const auto &sol) {
               return sol.materialize();
             });
  return {rng.begin(), rng.end()};
}
} // namespace mt_rrt

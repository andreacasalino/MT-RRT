/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#include <MT-RRT/Extender.h>

namespace mt_rrt {
template <Connector C, typename T>
const Node *find_nearest_neighbour(std::span<const float> state, const T &tree,
                                   C &connector) {
  if constexpr (tree::HasCustomNearestNeighbour<T, C>) {
    return tree.nearestNeighbour(state, connector).closest;
  }

  else if constexpr (tree::HasIter<T>) {
    NearestNeighbour query{state};
    for_each_nodes(tree.iter(), [&](const Node *candidate) {
      query.update(candidate, connector);
    });
    return query.closest;
  }
}

namespace detail {
template <typename E, bool IsBestEffort, typename SolutionFoundElsewhere>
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

template <typename E, typename SolutionFoundElsewhere>
std::size_t extend_many_wrapper(E &ext, SolutionFoundElsewhere check) {
  const auto &pars = ext.parameters();
  if (pars.best_effort) {
    return extend_many<E, true>(ext, pars.iterations.get(), check);
  } else {
    return extend_many<E, false>(ext, pars.iterations.get(), check);
  }
}
} // namespace detail

template <typename E> std::size_t extend_many(E &ext) {
  return detail::extend_many_wrapper(ext, std::monostate{});
}

template <typename E>
std::size_t extend_many(E &ext,
                        std::shared_ptr<std::atomic_bool> shared_check) {
  return detail::extend_many_wrapper(ext, shared_check);
}

template <IsProblem P, FoundSolution Sol>
template <tree::HasBasicMethods T, bool IsDeterministic,
          typename OnExtensionNotPossible, typename OnTargetReached,
          typename OnSteered>
void Extender<P, Sol>::extend_(std::span<const float> target, T &tree,
                               OnExtensionNotPossible on_not_possible,
                               OnTargetReached on_target_reached,
                               OnSteered on_steered) {
  const Node *nearest =
      find_nearest_neighbour(target, tree, *problem_.connector);
  if (!nearest) {
    if constexpr (!std::is_same_v<OnExtensionNotPossible, std::monostate>) {
      on_not_possible();
    }
    return;
  }
  if constexpr (IsDeterministic) {
    if (!determinismRegulator_.insert(*nearest, target.data())) {
      if constexpr (!std::is_same_v<OnExtensionNotPossible, std::monostate>) {
        on_not_possible();
      }
      return;
    }
  }

  steer_buffer_.clear();

  auto steer_result =
      problem_.connector->steer(nearest->data().state, target, steer_buffer_);
  if (!steer_result.has_value()) {
    if constexpr (!std::is_same_v<OnExtensionNotPossible, std::monostate>) {
      on_not_possible();
    }
    return;
  }

  auto steer_ = [&](std::span<const float> state) {
    using Inserter = typename T::Inserter;
    Inserter ins{tree, state};
    Node *steered_node = ins.staged;
    steered_node->setParent(nearest, steer_result->cost2Go);
    if constexpr (!std::is_same_v<OnSteered, std::monostate>) {
      on_steered(steered_node);
    }
    // RAII on Inserter, d'tor will actually add the staged (steered) node to
    // the tree
  };

  if (steer_result->target_was_reached) {
    if constexpr (IsDeterministic) {
      if constexpr (!std::is_same_v<OnTargetReached, std::monostate>) {
        on_target_reached(nearest, steer_result->cost2Go);
      }
    } else {
      steer_(target);
    }
  } else {
    steer_(steer_buffer_);
  }
}

template <IsProblem P, FoundSolution Sol>
std::optional<Solution> Extender<P, Sol>::materializeBestSolution() const {
  auto it_best = std::min_element(
      solutions_.begin(), solutions_.end(),
      [&](const auto &a, const auto &b) { return a.costTot < b.costTot; });

  return it_best == solutions_.end()
             ? std::nullopt
             : std::make_optional(it_best->materialize());
}

template <IsProblem P, FoundSolution Sol>
std::vector<Solution> Extender<P, Sol>::materializeAllSolutions() const {
  auto rng = solutions_ | std::views::transform([](const auto &sol) {
               return sol.materialize();
             });
  return {rng.begin(), rng.end()};
}
} // namespace mt_rrt

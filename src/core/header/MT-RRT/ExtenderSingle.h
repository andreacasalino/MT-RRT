/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Extender.h>
#include <MT-RRT/Solution.h>

namespace mt_rrt {
struct ExtenderSingleSolution {
  float costTot;

  mt_rrt::Solution materialize() const;

  std::span<const float> target;
  const Node *pivot;
  Positive cost2Target;
};

template <Connector C, Sampler S, tree::HasBasicMethods T>
class ExtenderSingle : public Extender<C, S, ExtenderSingleSolution> {
public:
  ExtenderSingle(Problem<P> &prblm, std::span<const float> target, T t)
      : Extender<C, S, ExtenderSingleSolution>{prblm, target.size()},
        tree{std::move(t)}, target_{target} {}

  T tree;

  void extend();

  auto target() const { return target_; }

private:
  template <bool IsDeterministic>
  ExtendResult extend__(std::span<const float> target);

  std::span<const float> target_;
};

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

template <Connector C, Sampler S, tree::HasBasicMethods T>
template <bool IsDeterministic>
ExtendResult ExtenderSingle<C, S, T>::extend__<IsDeterministic>(
    std::span<const float> target) {
  ExtendResult res = this->template extend_<T, IsDeterministic>(target_, tree);

  // TODO was constexpr before and avoided if res was not Steered, with no extra
  // visiting
  if (Steered *steered = std::get_if<Steered>(&res);
      steered && problem().parameters.strategy == ExpansionStrategy::Star) {
    /////////////// star rewiring ///////////////
    static thread_local Rewiring rewiring;

    rewiring.update(*steered->steered, tree, *problem.first.connector);

    if constexpr (tree::HasCustomRewiring<T, typename P::connector_type>) {
      tree.applyRewiring(*steered->steered, rewiring.getRewires(),
                         *problem.first.connector);
    } else {
      for (const auto &rew : rewiring.getRewires()) {
        rew.involved_node->setParent(*steered->steered, rew.updatedCost2Go);
      }
    }
  }

  return res;
}

template <Connector C, Sampler S, tree::HasBasicMethods T>
void ExtenderSingle<C, S, T>::extend() {
  if (this->getDeterminismRegulator().shallThisBeDeterministic()) {
    auto res = this->template extend__<true>(target_);

    if (const TargetReached *trg_reached = std::get_if<TargetReached>(&res);
        trg_reached) {
      this->pushSolution(ExtenderSingleSolution{
          trg_reached->pivot->cost2Root() + trg_reached->cost2Go.get(), target_,
          trg_reached->pivot, trg_reached->cost2Go});
    }
  } else {
    this->template extend__<false>(this->sampleState());
  }
}
} // namespace mt_rrt

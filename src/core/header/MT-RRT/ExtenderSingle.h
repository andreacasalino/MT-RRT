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
  ExtenderSingle(Problem<C, S> &prblm, ProblemParameters parameters,
                 std::span<const float> target, T t)
      : Extender<C, S, ExtenderSingleSolution>{prblm, parameters},
        tree{std::move(t)}, target_{target}, rewiring_{prblm.gamma,
                                                       target_.size()} {}

  T tree;

  void extend();

  auto target() const { return target_; }

private:
  template <bool IsDeterministic>
  ExtendResult extend__(std::span<const float> target);

  std::span<const float> target_;
  Rewiring rewiring_;
};

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

template <Connector C, Sampler S, tree::HasBasicMethods T>
template <bool IsDeterministic>
ExtendResult ExtenderSingle<C, S, T>::extend__(std::span<const float> target) {
  ExtendResult res = this->template extend_<T, IsDeterministic>(
      target_, tree, [this](const Steered &steered) {
        if (this->parameters().strategy == ExpansionStrategy::Star) {
          /////////////// star rewiring ///////////////
          rewiring_.update(*const_cast<Node *>(steered.steered), tree,
                           *this->problem().connector);

          if constexpr (tree::HasCustomRewiring<T, C>) {
            tree.applyRewiring(*steered.steered, rewiring_.getRewires(),
                               *this->problem().connector);
          } else {
            for (const auto &rew : rewiring_.getRewires()) {
              rew.involved_node->setParent(*steered.steered,
                                           rew.updatedCost2Go);
            }
          }
        }
      });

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

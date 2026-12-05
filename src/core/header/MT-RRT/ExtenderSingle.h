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
  std::span<const float> target_;
  Rewiring rewiring_;
};

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

template <Connector C, Sampler S, tree::HasBasicMethods T>
void ExtenderSingle<C, S, T>::extend() {
  auto on_steered = [&](const Node *steered_const) {
    Node *steered = const_cast<Node *>(steered_const);
    if (this->parameters().strategy == ExpansionStrategy::Star) {
      /////////////// star rewiring ///////////////
      rewiring_.update(*steered, tree, *this->problem().connector);

      if constexpr (tree::HasCustomRewiring<T, C>) {
        tree.applyRewiring(*steered, rewiring_.getRewires(),
                           *this->problem().connector);
      } else {
        for (const auto &rew : rewiring_.getRewires()) {
          rew.involved_node->setParent(*steered_const, rew.updatedCost2Go);
        }
      }
    }
  };

  if (this->getDeterminismRegulator().shallThisBeDeterministic()) {
    this->extend_to_target(
        target_, tree, std::monostate{},
        [this](const Node *pivot, Positive cost2Go) {
          this->pushSolution(ExtenderSingleSolution{
              pivot->cost2Root() + cost2Go.get(), target_, pivot, cost2Go});
        },
        on_steered);
  } else {
    this->extend_to_sampled(this->sampleState(), tree, std::monostate{},
                            on_steered);
  }
}
} // namespace mt_rrt

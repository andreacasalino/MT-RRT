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

  template <bool Diagnostics>
  void dump(PlannerSolution<Diagnostics> &recipient) {
    this->Extender<C, S, ExtenderSingleSolution>::dump(recipient);
    if constexpr (Diagnostics) {
      recipient.nodes.emplace_back(tree.extractNodes());
      for (auto &&sol : this->materializeAllSolutions()) {
        recipient.all_solutions.emplace_back(std::move(sol));
      }
    }
  }

private:
  std::span<const float> target_;
  Rewiring rewiring_;
};

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

template <Connector C, Sampler S, tree::HasBasicMethods T>
void ExtenderSingle<C, S, T>::extend() {
  auto on_steered = [&](Node *steered) {
    if (this->parameters().strategy == ExpansionStrategy::Star) {
      /////////////// star rewiring ///////////////
      rewiring_.update(*steered, tree, *this->problem().connector);

      if constexpr (tree::HasCustomRewiring<T, C>) {
        tree.applyRewiring(*steered, rewiring_.getRewires(),
                           *this->problem().connector);
      } else {
        for (const auto &rew : rewiring_.getRewires()) {
          rew.involved_node->setParent(steered, rew.updatedCost2Go);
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

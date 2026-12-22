/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Extender.h>
#include <MT-RRT/Solution.h>
#include <MT-RRT/query/Rewiring.hxx>

namespace mt_rrt {
struct ExtenderSingleSolution {
  float costTot;

  mt_rrt::Solution materialize() const;

  std::span<const float> target;
  const Node *pivot;
  Positive cost2Target;
};

template <IsProblem P, tree::HasBasicMethods T>
class ExtenderSingle : public Extender<P, ExtenderSingleSolution> {
public:
  ExtenderSingle(P &prblm, ProblemParameters parameters,
                 std::span<const float> target, T t)
      : Extender<P, ExtenderSingleSolution>{prblm, parameters},
        tree{std::move(t)}, target_{target}, rewiring_{prblm.gamma,
                                                       target_.size()} {}

  T tree;

  void extend();

  auto target() const { return target_; }

  template <bool Diagnostics>
  void dump(PlannerSolution<Diagnostics> &recipient) {
    this->Extender<P, ExtenderSingleSolution>::dump(recipient);
    if constexpr (Diagnostics) {
      this->dumpDiag(recipient.diagnostics.value);
    }
  }

  void dumpDiag(DiagnosticsInfo &recipient) {
    recipient.nodes.emplace_back(tree.extractNodes());
    for (auto &&sol : this->materializeAllSolutions()) {
      recipient.all_solutions.emplace_back(std::move(sol));
    }
  }

private:
  std::span<const float> target_;
  Rewiring rewiring_;
};

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

template <IsProblem P, tree::HasBasicMethods T>
void ExtenderSingle<P, T>::extend() {
  auto steer_ = [&]() {
    if (this->getDeterminismRegulator().shallThisBeDeterministic()) {
      return this->extend_to_target(
          target_, tree, [this](const Node *pivot, Positive cost2Go) {
            this->pushSolution(ExtenderSingleSolution{
                pivot->cost2Root() + cost2Go.get(), target_, pivot, cost2Go});
          });
    } else {
      return this->extend_to_sampled(this->sampleState(), tree);
    }
  };

  if (auto steered = steer_();
      steered.has_value() &&
      this->parameters().strategy == ExpansionStrategy::Star) {
    /////////////// star rewiring ///////////////
    rewiring_.update(*steered, tree, *this->problem().connector);

    using C = typename P::connector_type;

    auto &added =
        tree.emplace(steered->state, steered->parent, steered->cost2Parent);

    if constexpr (tree::HasCustomRewiring<T, C>) {
      tree.applyRewiring(added, rewiring_.getRewires(),
                         *this->problem().connector);
    } else {
      for (const auto &rew : rewiring_.getRewires()) {
        rew.involved_node->setParent(&added, rew.updatedCost2Go);
      }
    }
  }
}
} // namespace mt_rrt

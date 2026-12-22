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
struct ExtenderBidirectionalSolution {
  float costTot;

  mt_rrt::Solution materialize() const;

  // node from the first tree
  const Node *front;
  // node from the second tree
  const Node *back;
  Positive cost2Bridge;
};

template <IsProblem P, tree::HasBasicMethods T>
class ExtenderBidirectional
    : public Extender<P, ExtenderBidirectionalSolution> {
public:
  ExtenderBidirectional(P &prblm, ProblemParameters parameters, T first,
                        T second)
      : Extender<P, ExtenderBidirectionalSolution>{prblm, parameters},
        trees{std::make_pair(std::move(first), std::move(second))},
        master_{&trees.first}, slave_{&trees.second} {
    using C = typename P::connector_type;
    if constexpr (!C::symmetry_flag) {
      throw Error{"Bidirectional strategies are not allowed for non simmetric "
                  "problem"};
    }
  }

  std::pair<T, T> trees;

  void extend();

  template <bool Diagnostics>
  void dump(PlannerSolution<Diagnostics> &recipient) {
    this->Extender<P, ExtenderBidirectionalSolution>::dump(recipient);
    if constexpr (Diagnostics) {
      this->dumpDiag(recipient.diagnostics.value);
    }
  }

  void dumpDiag(DiagnosticsInfo &recipient) {
    recipient.nodes.emplace_back(trees.first.extractNodes());
    recipient.nodes.emplace_back(trees.second.extractNodes());
    for (auto &&sol : this->materializeAllSolutions()) {
      recipient.all_solutions.emplace_back(std::move(sol));
    }
  }

private:
  struct RAIISwapper {
    ExtenderBidirectional *source;

    ~RAIISwapper() {
      T *tmp = source->master_;
      source->master_ = source->slave_;
      source->slave_ = tmp;
    }
  };

  T *master_;
  T *slave_;

  void pushSolution_(const Node &a, const Node &b, Positive cost2Bridge) {
    if (master_ == &trees.first) {
      this->pushSolution(ExtenderBidirectionalSolution{
          a.cost2Root() + b.cost2Root() + cost2Bridge.get(), &a, &b,
          cost2Bridge});
    } else {
      this->pushSolution(ExtenderBidirectionalSolution{
          a.cost2Root() + b.cost2Root() + cost2Bridge.get(), &b, &a,
          cost2Bridge});
    }
  }
};

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

template <IsProblem P, tree::HasBasicMethods T>
void ExtenderBidirectional<P, T>::extend() {
  RAIISwapper swapper{this};

  std::optional<std::pair<std::span<const float>, Positive>> res;

  ////////// master -> slave //////////
  if (this->getDeterminismRegulator().shallThisBeDeterministic()) {
    res = this->extend_to_target(slave_->root()->data().state, *master_,
                                 [this](const Node *pivot, Positive cost2Go) {
                                   // new solution: master reaches directly the
                                   // slave root
                                   this->pushSolution_(*pivot, *slave_->root(),
                                                       cost2Go);
                                 });
  } else {
    res = this->extend_to_sampled(this->sampleState(), *master_);
  }

  ////////// slave -> master //////////
  if (res.has_value()) {
    auto &added = tree.emplace(res->first, , res->second);

    this->extend_to_target(added.data().state, *slave_,
                           [&](const Node *pivot, Positive cost2Go) {
                             // new solution
                             this->pushSolution_(added, *pivot, cost2Go);
                           });
  }
}
} // namespace mt_rrt

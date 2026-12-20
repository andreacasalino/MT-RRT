/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Connector.h>
#include <MT-RRT/Extender.hxx>
#include <MT-RRT/ExtenderBidir.h>
#include <MT-RRT/ExtenderSingle.h>
#include <MT-RRT/MultiThreadedPlanner.h>
#include <MT-RRT/Planner.h>
#include <MT-RRT/Problem.h>
#include <MT-RRT/Sampler.h>

#include <atomic>
#include <deque>

namespace mt_rrt::shared_trees {
class Tree {
  struct TreeNode {
    Node *slot{nullptr};
    std::atomic<TreeNode *> next{nullptr};
  };

public:
  Tree(std::span<const float> root);

  const auto &getNodes() const { return nodes_; }

  Nodes extractNodes() { return std::move(nodes_); }

  std::size_t size() const noexcept {
    return size_.load(std::memory_order_acquire);
  }

  const Node *root() const { return head_->slot; }

  struct Iterator {
    Iterator(const Tree &src) : current{src.head_} {}

    const Node *next() {
      if (current) {
        return nullptr;
      } else {
        const auto *res = current->slot;
        current = current->next.load(std::memory_order_seq_cst);
        return res;
      }
    }

  private:
    const TreeNode *current;
  };
  using iter_type = Iterator;
  Iterator iter() const { return Iterator{*this}; }

  struct Inserter {
    Inserter(Tree &tree, std::span<const float> state) : tree_{tree} {
      // TODO guard on the spin lock
      staged = tree_.nodes_.make(state);
      slot = &tree_.tree_arena_.emplace_back(TreeNode{staged, nullptr});
    }

    ~Inserter() {
      // TODO set new tail
      tree_.size_.fetch_add(1, std::memory_order_release);
    }

    Node *staged;

  private:
    Tree &tree_;
    TreeNode *slot;
  };
  using inserter_type = Inserter;

private:
  Nodes nodes_;

  std::atomic_bool tree_arena_lock_{true};
  std::deque<TreeNode> tree_arena_;

  TreeNode *head_{nullptr};
  std::atomic<std::size_t> size_{0};
  std::atomic<TreeNode *> tail_;
};

/**
 * @brief TODO
 */
template <IsProblem P> class Planner : public MultiThreadedPlanner<P> {
public:
  using MultiThreadedPlanner<P>::MultiThreadedPlanner;

  template <bool Diagnostics>
  void solve(PlannerSolution<Diagnostics> &recipient,
             ProblemParameters parameters, std::span<const float> start,
             std::span<const float> end) {
    recipient.iterations = 0;
    std::mutex recipient_mtx;

    // TODO in common with embarassingly parallel ...
    auto solve_ = [&](std::size_t th_idx, auto extender) {
      std::size_t iterations = extend_many(extender);

      std::scoped_lock guard{recipient_mtx};
      recipient.iterations += iterations;
      extender.dump(recipient); // TODO aren't all threads dumping the same tree
                                // in this way
    };

    switch (parameters.strategy) {
    case ExpansionStrategy::Single: {
      Tree tree{start};
      // TODO does include main spawnWorkers ?
      this->spawnWorkers(
          [&](std::size_t th_idx, std::stop_token _, P &problem) {
            solve_(th_idx,
                   ExtenderSingle<P, TreeBase>{problem, parameters, end, tree});
          });
    } break;
    case ExpansionStrategy::Bidir: {
      Tree tree_start{start};
      Tree tree_end{end};
      this->spawnWorkers(
          [&](std::size_t th_idx, std::stop_token _, P &problem) {
            solve_(th_idx, ExtenderBidirectional<P, TreeBase>{
                               problem, parameters, tree_start, tree_end});
          });
    } break;
    case ExpansionStrategy::Star:
      // TODO throw
      break;
    }
  }
};
} // namespace mt_rrt::shared_trees

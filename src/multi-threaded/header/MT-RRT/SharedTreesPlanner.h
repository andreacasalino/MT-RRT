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
#include <MT-RRT/SpinLock.h>

#include <atomic>
#include <deque>

namespace mt_rrt::shared_trees {
struct TreeNode {
  Node *slot{nullptr};
  std::atomic<TreeNode *> next{nullptr};
};

class TreeNodesArena {
public:
  TreeNodesArena();

  ~TreeNodesArena();

  TreeNode& emplace(Node * slot) {
    if(tail_->len == BUFFER_CAPACITY) {
      auto* next = new Buffer{};
      tail_->next = next;
      tail_ = next;
    }
    TreeNode* ptr = &reinterpret_cast<TreeNode*>(tail_->ptr)[tail_->len];
    new (ptr) TreeNode {slot, nullptr};
    tail_->len += 1;
    return *ptr;
  }

private:
  static constexpr std::size_t BUFFER_CAPACITY = 1000;

  struct Buffer {
    std::size_t len{0};
    Buffer* next{nullptr};
    char ptr[sizeof(TreeNode) * BUFFER_CAPACITY];
  };
  Buffer head_;
  Buffer* tail_;
};

class Tree {
public:
  Tree(std::span<const float> root);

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
  Iterator iter() const { return Iterator{*this}; }

  const auto &getNodes() const { return nodes_; }

  Nodes extractNodes() { return std::move(nodes_); }

  std::size_t size() const noexcept {
    return size_.load(std::memory_order_acquire);
  }

  const Node *root() const { return head_->slot; }

  Node &emplace(std::span<const float> state, const Node *parent,
                Positive cost2Parent) {
    std::scoped_lock guard{tree_arena_lock_};
    auto *added_node = nodes_.make(state);
    added_node->setParent(parent, cost2Parent);
    auto &added = tree_arena_.emplace(added_node);
    tail_->next.store(&added, std::memory_order_seq_cst);
    tail_ = &added;
    size_ += 1;
  }

private:
  Nodes nodes_;

  Spinlock tree_arena_lock_;
  TreeNodesArena tree_arena_;

  TreeNode *head_;
  std::atomic<std::size_t> size_{0};
  TreeNode *tail_{nullptr};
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

    auto solve_ = [&](std::size_t th_idx, auto extender) {
      std::size_t iterations = extend_many(extender);

      std::scoped_lock guard{recipient_mtx};
      recipient.iterations += iterations;
      dumpSolution(recipient, extender);
      if constexpr(Diagnostics) {
        auto& diag = recipient.diagnostics.value;
        extender.materializeAllSolutions(diag.all_solutions);
        if(th_idx == 0) {
          extender.dumpNodes(diag.nodes);
        }
      }
    };

    switch (parameters.strategy) {
    case ExpansionStrategy::Single: {
      Tree tree{start};
      this->spawnWorkers(
          [&](std::size_t th_idx, std::stop_token _, P &problem) {
            solve_(th_idx,
                   ExtenderSingle<P, Tree>{problem, parameters, end, tree});
          });
    } break;
    case ExpansionStrategy::Bidir: {
      Tree tree_start{start};
      Tree tree_end{end};
      this->spawnWorkers(
          [&](std::size_t th_idx, std::stop_token _, P &problem) {
            solve_(th_idx, ExtenderBidirectional<P, Tree>{
                               problem, parameters, tree_start, tree_end});
          });
    } break;
    case ExpansionStrategy::Star:
      throw Error{"Cannot use Star startegy for shred trees Planner!"};
      break;
    }
  }
};
} // namespace mt_rrt::shared_trees

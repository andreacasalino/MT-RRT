/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#include <MT-RRT/SharedTreesPlanner.h>

namespace mt_rrt::shared_trees {
TreeNodesArena::TreeNodesArena() {
  tail_ = &head_;
}

TreeNodesArena::~TreeNodesArena() {
  Buffer* current = head_.next;
  while(current) {
    Buffer* next = current->next;
    delete current;
    current = next;
  }  
}

Tree::Tree(std::span<const float> root) : size_{1} {
  auto *root_node = nodes_.make(root);
  head_ = &tree_arena_.emplace(root_node);
  tail_ = head_;
}
} // namespace mt_rrt::shared_trees

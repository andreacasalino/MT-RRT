/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#include <MT-RRT/ParallelizedQueriesPlanner.hxx>

namespace mt_rrt {
void ParallelizedQueriesTree::waitWorkersCompletion() {
  std::size_t w = nn_.workers.size();
  while (results_ready_.load(std::memory_order_acquire) < w) {
  }
}
} // namespace mt_rrt

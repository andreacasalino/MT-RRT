/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#include <MT-RRT/JoinBarrier.h>

namespace mt_rrt {
JoinBarrier::JoinBarrier(Threads participants)
    : participants_{participants.get()} {}

void JoinBarrier::arriveAndWait() noexcept {
  this->arrive();
  while (generations_.load(std::memory_order_seq_cst) % participants_ != 0) {
  }
}
} // namespace mt_rrt

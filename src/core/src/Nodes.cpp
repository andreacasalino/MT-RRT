/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#include <MT-RRT/Nodes.h>

namespace mt_rrt {
Nodes::Nodes() : arena_{std::make_unique<MemoryArena<float>>()} {};
} // namespace mt_rrt

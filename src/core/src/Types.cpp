/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#include <MT-RRT/Types.h>

namespace mt_rrt {
DeterminismRegulator::DeterminismRegulator(const Seed &seed,
                                           const Determinism &determinism)
    : threshold_{determinism}, sampler_{0, 1.f, seed} {}
} // namespace mt_rrt

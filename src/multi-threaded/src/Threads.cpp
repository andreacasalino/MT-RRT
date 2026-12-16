/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#include <MT-RRT/Threads.h>

#include <thread>

namespace mt_rrt {
Threads max_threads_available() {
  return {static_cast<std::uint16_t>(std::thread::hardware_concurrency())};
}
} // namespace mt_rrt

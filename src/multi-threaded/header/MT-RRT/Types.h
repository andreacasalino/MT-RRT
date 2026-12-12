/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Limited.h>

#include <new>

namespace mt_rrt {
using Threads =
    Limited<std::uint16_t, 2, std::numeric_limits<std::uint16_t>::max()>;

Threads max_threads_available();

// Fallback if std::hardware_destructive_interference_size is not defined
#ifdef __cpp_lib_hardware_interference_size
constexpr std::size_t CACHE_LINE_SIZE =
    std::hardware_destructive_interference_size;
#else
constexpr std::size_t CACHE_LINE_SIZE = 64; // Common default for x86_64
#endif

} // namespace mt_rrt

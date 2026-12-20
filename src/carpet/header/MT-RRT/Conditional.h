/**
 * Author:    Andrea Casalino
 * Created:   16.02.2021
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

namespace mt_rrt {
template <bool Cond, typename T> struct Conditional {};

template <typename T> struct Conditional<true, T> { T value{}; };
} // namespace mt_rrt

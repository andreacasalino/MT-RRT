/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Connector.h>
#include <MT-RRT/Sampler.h>
#include <MT-RRT/Types.h>

#include <memory>
#include <type_traits>

namespace mt_rrt {
/**
 * @brief Groups together all the static information characterizing the class of
 * problems to solve.
 */
template <Connector C, Sampler S> struct Problem final {
  using connector_type = C;
  std::unique_ptr<C> connector;

  using sampler_type = S;
  std::unique_ptr<S> sampler;

  /**
   * @brief \gamma involved in the near set computation, refer to
   * Section 1.2.3 of the documentation
   */
  Positive gamma;
};

namespace detail {
template <Connector C, Sampler S> void accepts_a_problem(const Problem<C, S> &);
}

template <typename P>
concept IsProblem = !std::is_void_v<std::remove_cvref_t<P>> &&
                    requires(const std::remove_cvref_t<P> &obj) {
  detail::accepts_a_problem(obj);
};
} // namespace mt_rrt

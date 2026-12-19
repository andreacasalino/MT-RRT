/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Connector.h>
#include <MT-RRT/Limited.h>
#include <MT-RRT/Types.h>

#include <math.h>
#include <span>

namespace mt_rrt {
template <typename C>
concept TunneledConstraintsChecker = requires(C obj,
                                              std::span<const float> state) {
  { obj.check_at(state) } -> std::same_as<bool>;
};

template <typename C>
concept SegmentConstraintsChecker = requires(C obj, std::span<const float> from,
                                             std::span<const float> to) {
  { obj.check_from_to(from, to) } -> std::same_as<bool>;
};

template <typename C>
concept IsConstraintsChecker =
    (TunneledConstraintsChecker<C> ||
     SegmentConstraintsChecker<C>)&&std::is_base_of_v<Copiable<C>, C>;

[[nodiscard]] float euclidean_distance(std::span<const float> a,
                                       std::span<const float> b);

template <IsConstraintsChecker ConstraintsChecker>
class EuclidianConnector
    : public Copiable<EuclidianConnector<ConstraintsChecker>> {
public:
  EuclidianConnector(std::unique_ptr<ConstraintsChecker> checker,
                     Positive quantized_advancement, SteerIterations steers)
      : data_{quantized_advancement, steers, std::move(checker)} {}

  static constexpr bool symmetric_flag = true;

  // euclidean distance in the state space
  Positive minCost2Go(std::span<const float> start,
                      std::span<const float> target) {
    return {euclidean_distance(start, target)};
  }

  std::optional<TraverseResult> steer(std::span<const float> start,
                                      std::span<const float> target,
                                      std::vector<float> &reached);

  std::unique_ptr<EuclidianConnector<ConstraintsChecker>> copy() const final {
    return std::make_unique<EuclidianConnector<ConstraintsChecker>>(
        data_.checker->copy(), data_.quantized_advancement, data_.steers);
  }

  struct Data {
    Positive quantized_advancement;
    SteerIterations steers;
    std::unique_ptr<ConstraintsChecker> checker;
  };

  const Data &get() const { return data_; }

  const ConstraintsChecker &getChecker() const { return *data_.checker; }

  void setSteers(std::size_t val) { data_.steers.set(val); }

private:
  [[nodiscard]] bool canAdvance_(std::span<const float> current,
                                 std::span<const float> next) {
    if constexpr (SegmentConstraintsChecker<ConstraintsChecker>) {
      return data_.checker->check_from_to(current, next);
    } else {
      return data_.checker->check_at(next);
    }
  }

  Data data_;
  std::vector<float> next_pos_candidate_;
};

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

template <IsConstraintsChecker ConstraintsChecker>
std::optional<TraverseResult>
EuclidianConnector<ConstraintsChecker>::steer(std::span<const float> start,
                                              std::span<const float> target,
                                              std::vector<float> &reached) {
  float distance_tot = euclidean_distance(start, target);
  float distance_done{0};
  reached.clear();
  reached.insert(reached.end(), start.begin(), start.end());
  for (std::size_t i{0}; i < data_.steers.get(); ++i) {
    if (std::abs(distance_tot - distance_done) <=
        data_.quantized_advancement.get()) {
      if constexpr (TunneledConstraintsChecker<ConstraintsChecker>) {
        return TraverseResult{.target_was_reached = true,
                              .cost2Go = Positive{distance_tot}};
      } else {
        if (data_.checker->check_from_to(reached, target)) {
          return TraverseResult{.target_was_reached = true,
                                .cost2Go = Positive{distance_tot}};
        }
      }
      break;
    }

    float next_distance = distance_done + data_.quantized_advancement.get();
    float scale = next_distance / distance_tot;
    float scale_complement = 1.f - scale;
    next_pos_candidate_.clear();
    for (int i = 0; i < start.size(); ++i) {
      next_pos_candidate_.push_back(scale_complement * start[i] +
                                    scale * target[i]);
    }

    bool can_advance = canAdvance_(reached, next_pos_candidate_);
    if (!can_advance) {
      break;
    }
    std::swap(reached, next_pos_candidate_);
    distance_done = next_distance;
  }

  if (distance_done == 0) {
    return std::nullopt;
  } else {
    return TraverseResult{.target_was_reached = false,
                          .cost2Go = Positive{distance_done}};
  }
}
} // namespace mt_rrt

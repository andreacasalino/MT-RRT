/**
 * Author:    Andrea Casalino
 * Created:   16.02.2021
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Extender.h>
#include <MT-RRT/Node.h>
#include <MT-RRT/Planner.h>

#include <JsonConversions.h>
#include <Logger.h>

#include <filesystem>
#include <memory>
#include <string_view>

namespace mt_rrt {
template <typename O>
concept RecognizedObstacle = requires(const O obj, nlohmann::json &recipient) {
  { mt_rrt::to_json(recipient, obj) } -> std::same_as<void>;

  {
    std::string_view { O::type_name }
    } -> std::same_as<std::string_view>;
};

class LogResult {
public:
  LogResult();

  LogResult(LogResult &&) = default;
  LogResult &operator=(LogResult &&) = default;

  const auto &get() const { return content; }

  nlohmann::json &addToScene(const std::string &key) {
    return at_(scene_p)[key];
  }

  template <RecognizedObstacle O> void addObstacle(const O &subject) {
    auto &added = at_(obstacles_p).emplace_back();
    to_json(added, subject);
    added["type"] = O::type_name;
  }

  void addTree(const Nodes &tree) {
    to_json(at_(trees_p).emplace_back(), tree);
  }

  void addSolution(const Solution &solution);

  // void addPlannerSolution(const PlannerSolution &sol);

private:
  nlohmann::json content;

  std::filesystem::path scene_p{"scene"};
  std::filesystem::path obstacles_p{scene_p / "obstacles"};
  std::filesystem::path trees_p{"trees"};
  std::filesystem::path solutions_p{"solutions"};

  nlohmann::json &at_(const std::filesystem::path &p) {
    nlohmann::json *ptr = &content;
    for (const auto &pp : p) {
      auto &next = (*ptr)[pp];
      ptr = &next;
    }
    return *ptr;
  }
};
} // namespace mt_rrt

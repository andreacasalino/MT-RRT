#pragma once

#include <MT-RRT/Extender.h>

#include <Geometry.h>
#include <TrivialProblem.h>

#include <array>

namespace mt_rrt::trivial_problem {
enum class Kind { Empty, NoSolution, SmallObstacle, Cluttered };

struct ExtendProblem {
  TrivialProblem problem;
  ProblemParameters parameters;
  geom::PointAllocated start;
  geom::PointAllocated end;
};

ExtendProblem make_scenario(Kind kind, ExpansionStrategy strategy);

bool is_a_collision_present(const trivial_problem::Checker &scenario,
                            const Solution &sequence);

bool check_solutions(const trivial_problem::Checker &scenario,
                     const std::vector<Solution> &solutions,
                     const geom::Point &start, const geom::Point &end);

bool check_loopy_connections(const Nodes &tree);

Solution solution_from_points(std::vector<std::array<float, 2>> points);
} // namespace mt_rrt::trivial_problem

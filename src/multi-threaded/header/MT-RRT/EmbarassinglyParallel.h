/**
 * Author:    Andrea Casalino
 * Created:   16.05.2019
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <MT-RRT/Connector.h>
#include <MT-RRT/Extender.hxx>
#include <MT-RRT/ExtenderBidir.h>
#include <MT-RRT/ExtenderSingle.h>
#include <MT-RRT/MultiThreadedPlanner.h>
#include <MT-RRT/Planner.h>
#include <MT-RRT/Problem.h>
#include <MT-RRT/Sampler.h>
#include <MT-RRT/TreeBase.h>

#include <mutex>

namespace mt_rrt::embarassingly_parallel {
/**
 * @brief Into N different threads, N different solution are found running the
 * classical version of the planner. The best solution among thosw found by all
 * threads is returned.
 */
template <IsProblem P> class Planner : public MultiThreadedPlanner<P> {
  using TheExtenderSingle = ExtenderSingle<P, TreeBase>;
  using TheExtenderBidirectional = ExtenderBidirectional<P, TreeBase>;

public:
  using MultiThreadedPlanner<P>::MultiThreadedPlanner;

  template <bool Diagnostics>
  void solve(PlannerSolution<Diagnostics> &recipient,
             ProblemParameters parameters, std::span<const float> start,
             std::span<const float> end) {
    recipient.iterations = 0;
    std::mutex recipient_mtx;

    auto solve_ = [&](std::size_t th_idx, auto extender) {
      std::size_t iterations = extend_many(extender);

      std::scoped_lock guard{recipient_mtx};
      recipient.iterations += iterations;
      extender.dump(recipient);
    };

    this->spawnWorkers([&](std::size_t th_idx, std::stop_token _, P &problem) {
      switch (parameters.strategy) {
      case ExpansionStrategy::Single:
      case ExpansionStrategy::Star:
        solve_(th_idx,
               TheExtenderSingle{problem, parameters, end, TreeBase{start}});
        break;
      case ExpansionStrategy::Bidir:
        solve_(th_idx,
               TheExtenderBidirectional{problem, parameters, TreeBase{start},
                                        TreeBase{end}});
        break;
      }
    });
  }
};
} // namespace mt_rrt::embarassingly_parallel

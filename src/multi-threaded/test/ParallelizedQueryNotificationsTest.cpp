#include <gtest/gtest.h>

#include <MT-RRT/ParallelizedQueryNotifications.h>

namespace mt_rrt::testing {
struct ParallelizedQueryNotificationsTest : ::testing::Test {
  void SetUp() override {
    for (std::size_t t = 1; t < notif.participants.get(); ++t) {
      workers.emplace_back(notif.spawnWorker(
          t, [t = t, this](std::uint16_t sig) { last_signals[t - 1] = sig; }));
    }
  }

  std::vector<std::uint16_t> activate(std::uint16_t sig) {
    std::vector<std::uint16_t> expected;
    expected.resize(notif.participants.get() - 1, sig);
    last_signals.resize(notif.participants.get() - 1, 0);
    notif.activate(sig);
    return expected;
  }

  parallelized_queries::ParallelizedQueryNotifications notif{2};
  std::vector<std::jthread> workers;
  std::vector<std::uint16_t> last_signals;
};

TEST_F(ParallelizedQueryNotificationsTest, single_join) {
  auto expected_sig = this->activate(5);
  ASSERT_EQ(expected_sig, last_signals);
}

TEST_F(ParallelizedQueryNotificationsTest, multiple_join_different_signals) {
  for (std::size_t gens = 0; gens < 5; ++gens) {
    auto expected_sig = this->activate(gens + 3);
    ASSERT_EQ(expected_sig, last_signals);
  }
}
} // namespace mt_rrt::testing

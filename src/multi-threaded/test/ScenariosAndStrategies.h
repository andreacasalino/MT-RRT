// #pragma once

// #include <gtest/gtest.h>

// #include <TestScenarios.h>

// namespace mt_rrt::testing {

// template <typename S, ExpansionStrategy strategy> struct ScenarioAndStrategy
// {
//   using scenario_type = S;
//   static inline constexpr ExpansionStrategy strategy_type = strategy;
// };

// namespace detail {

// template <typename... Lists> struct ConcatTypes;

// template <typename... Ts> struct ConcatTypes<::testing::Types<Ts...>> {
//   using type = ::testing::Types<Ts...>;
// };

// template <typename... As, typename... Bs, typename... Rest>
// struct ConcatTypes<::testing::Types<As...>, ::testing::Types<Bs...>, Rest...>
//     : ConcatTypes<::testing::Types<As..., Bs...>, Rest...> {};

// template <typename StrategyList, typename... Scenarios>
// struct CartesianProductAll;

// template <typename StrategyList> struct CartesianProductAll<StrategyList> {
//   using type = ::testing::Types<>;
// };

// template <typename StrategyList, typename Scenario, typename...
// RestScenarios> struct CartesianProductAll<StrategyList, Scenario,
// RestScenarios...> {
//   template <typename... Strategies>
//   static auto pair_one(::testing::Types<Strategies...>)
//       -> ::testing::Types<ScenarioAndStrategy<Scenario, Strategies>...>;

//   using current = decltype(pair_one(StrategyList{}));
//   using type = typename ConcatTypes<
//       current,
//       typename CartesianProductAll<StrategyList,
//       RestScenarios...>::type>::type;
// };

// } // namespace detail

// template <typename ScenarioList, typename StrategyList>
// struct MakeScenarioStrategyTypes;

// template <typename... Scenarios, typename StrategyList>
// struct MakeScenarioStrategyTypes<::testing::Types<Scenarios...>,
// StrategyList> {
//   using type =
//       typename detail::CartesianProductAll<StrategyList, Scenarios...>::type;
// };

// #define EXPAND_ARGS(...) __VA_ARGS__
// #define UNWRAP(...) EXPAND_ARGS(__VA_ARGS__)

// #define MAKE_CARTESIAN_TYPES(SCENARIOS_TUPLE, STRATEGIES_TUPLE)                \
//   typename MakeScenarioStrategyTypes<                                          \
//       ::testing::Types<UNWRAP SCENARIOS_TUPLE>,                                \
//       ::testing::Types<UNWRAP STRATEGIES_TUPLE>>::type

// } // namespace mt_rrt::testing

#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: al_taieu",
          "[pathfinding][chains_of_promathia][zone:al_taieu]")
{
    RunZonePathfindingRegression("al_taieu");
}

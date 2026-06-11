#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: al_taieu_unrotated",
          "[pathfinding][chains_of_promathia][zone:al_taieu_unrotated]")
{
    RunZonePathfindingRegression("al_taieu_unrotated");
}

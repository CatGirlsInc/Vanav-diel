#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: bibiki_bay",
          "[pathfinding][chains_of_promathia][zone:bibiki_bay]")
{
    RunZonePathfindingRegression("bibiki_bay");
}

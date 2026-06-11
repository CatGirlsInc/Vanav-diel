#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: misareaux_coast",
          "[pathfinding][chains_of_promathia][zone:misareaux_coast]")
{
    RunZonePathfindingRegression("misareaux_coast");
}

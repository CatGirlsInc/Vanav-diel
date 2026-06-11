#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: attohwa_chasm",
          "[pathfinding][chains_of_promathia][zone:attohwa_chasm]")
{
    RunZonePathfindingRegression("attohwa_chasm");
}

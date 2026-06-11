#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: chateau_d_oraguille",
          "[pathfinding][base_game][zone:chateau_d_oraguille]")
{
    RunZonePathfindingRegression("chateau_d_oraguille");
}

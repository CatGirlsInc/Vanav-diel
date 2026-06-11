#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: port_jeuno",
          "[pathfinding][base_game][zone:port_jeuno]")
{
    RunZonePathfindingRegression("port_jeuno");
}

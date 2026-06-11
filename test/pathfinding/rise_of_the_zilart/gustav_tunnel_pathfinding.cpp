#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: gustav_tunnel",
          "[pathfinding][rise_of_the_zilart][zone:gustav_tunnel]")
{
    RunZonePathfindingRegression("gustav_tunnel");
}

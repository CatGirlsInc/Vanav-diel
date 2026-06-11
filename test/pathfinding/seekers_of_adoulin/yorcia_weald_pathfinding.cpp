#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: yorcia_weald",
          "[pathfinding][seekers_of_adoulin][zone:yorcia_weald]")
{
    RunZonePathfindingRegression("yorcia_weald");
}

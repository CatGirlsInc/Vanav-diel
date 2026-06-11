#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: yahse_hunting_grounds",
          "[pathfinding][seekers_of_adoulin][zone:yahse_hunting_grounds]")
{
    RunZonePathfindingRegression("yahse_hunting_grounds");
}

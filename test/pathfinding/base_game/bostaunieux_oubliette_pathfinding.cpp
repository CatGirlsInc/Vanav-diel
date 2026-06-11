#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: bostaunieux_oubliette",
          "[pathfinding][base_game][zone:bostaunieux_oubliette]")
{
    RunZonePathfindingRegression("bostaunieux_oubliette");
}

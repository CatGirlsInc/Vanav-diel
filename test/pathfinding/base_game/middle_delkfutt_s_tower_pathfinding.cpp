#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: middle_delkfutt_s_tower",
          "[pathfinding][base_game][zone:middle_delkfutt_s_tower]")
{
    RunZonePathfindingRegression("middle_delkfutt_s_tower");
}

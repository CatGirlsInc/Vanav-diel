#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: upper_delkfutt_s_tower",
          "[pathfinding][base_game][zone:upper_delkfutt_s_tower]")
{
    RunZonePathfindingRegression("upper_delkfutt_s_tower");
}

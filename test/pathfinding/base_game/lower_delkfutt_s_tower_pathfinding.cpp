#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: lower_delkfutt_s_tower",
          "[pathfinding][base_game][zone:lower_delkfutt_s_tower]")
{
    RunZonePathfindingRegression("lower_delkfutt_s_tower");
}

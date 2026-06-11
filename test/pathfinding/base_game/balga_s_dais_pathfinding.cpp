#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: balga_s_dais",
          "[pathfinding][base_game][zone:balga_s_dais]")
{
    RunZonePathfindingRegression("balga_s_dais");
}

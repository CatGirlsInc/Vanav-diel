#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: southern_san_d_oria_s",
          "[pathfinding][wings_of_the_goddess][zone:southern_san_d_oria_s]")
{
    RunZonePathfindingRegression("southern_san_d_oria_s");
}

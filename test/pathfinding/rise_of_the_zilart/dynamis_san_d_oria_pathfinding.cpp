#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: dynamis_san_d_oria",
          "[pathfinding][rise_of_the_zilart][zone:dynamis_san_d_oria]")
{
    RunZonePathfindingRegression("dynamis_san_d_oria");
}

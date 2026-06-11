#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: fort_karugo_narugo_s",
          "[pathfinding][wings_of_the_goddess][zone:fort_karugo_narugo_s]")
{
    RunZonePathfindingRegression("fort_karugo_narugo_s");
}

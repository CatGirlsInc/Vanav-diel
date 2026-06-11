#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: grand_palace_of_hu_xzoi",
          "[pathfinding][chains_of_promathia][zone:grand_palace_of_hu_xzoi]")
{
    RunZonePathfindingRegression("grand_palace_of_hu_xzoi");
}

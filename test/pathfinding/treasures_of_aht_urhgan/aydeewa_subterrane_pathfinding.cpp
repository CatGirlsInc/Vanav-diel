#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: aydeewa_subterrane",
          "[pathfinding][treasures_of_aht_urhgan][zone:aydeewa_subterrane]")
{
    RunZonePathfindingRegression("aydeewa_subterrane");
}

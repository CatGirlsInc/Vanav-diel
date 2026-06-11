#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: castle_zvahl_baileys_s",
          "[pathfinding][wings_of_the_goddess][zone:castle_zvahl_baileys_s]")
{
    RunZonePathfindingRegression("castle_zvahl_baileys_s");
}

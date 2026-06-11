#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: castle_zvahl_baileys",
          "[pathfinding][base_game][zone:castle_zvahl_baileys]")
{
    RunZonePathfindingRegression("castle_zvahl_baileys");
}

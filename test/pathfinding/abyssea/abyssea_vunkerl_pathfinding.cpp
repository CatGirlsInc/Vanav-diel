#include "../zone_regression_common.h"
#include "../db_npc_sequence_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: abyssea_vunkerl",
          "[pathfinding][abyssea][zone:abyssea_vunkerl]")
{
    RunZonePathfindingRegression("abyssea_vunkerl");
}

TEST_CASE("Veridical Conflux sequence walkability: abyssea_vunkerl",
          "[pathfinding][abyssea][confluxes][zone:abyssea_vunkerl]")
{
    RunDbNpcSequenceWalkChecks("abyssea_vunkerl", "Veridical Conflux #%");
}

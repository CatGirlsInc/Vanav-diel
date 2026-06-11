#include "../zone_regression_common.h"
#include "../db_npc_sequence_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: abyssea_tahrongi",
          "[pathfinding][abyssea][zone:abyssea_tahrongi]")
{
    RunZonePathfindingRegression("abyssea_tahrongi");
}

TEST_CASE("Veridical Conflux sequence walkability: abyssea_tahrongi",
          "[pathfinding][abyssea][confluxes][zone:abyssea_tahrongi]")
{
    RunDbNpcSequenceWalkChecks("abyssea_tahrongi", "Veridical Conflux #%");
}

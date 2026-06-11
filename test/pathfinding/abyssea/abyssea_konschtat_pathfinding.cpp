#include "../zone_regression_common.h"
#include "../db_npc_sequence_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: abyssea_konschtat",
          "[pathfinding][abyssea][zone:abyssea_konschtat]")
{
    RunZonePathfindingRegression("abyssea_konschtat");
}

TEST_CASE("Veridical Conflux sequence walkability: abyssea_konschtat",
          "[pathfinding][abyssea][confluxes][zone:abyssea_konschtat]")
{
    RunDbNpcSequenceWalkChecks("abyssea_konschtat", "Veridical Conflux #%");
}

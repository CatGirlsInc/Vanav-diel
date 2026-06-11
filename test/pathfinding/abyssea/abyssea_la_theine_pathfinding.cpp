#include "../zone_regression_common.h"
#include "../db_npc_sequence_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: abyssea_la_theine",
          "[pathfinding][abyssea][zone:abyssea_la_theine]")
{
    RunZonePathfindingRegression("abyssea_la_theine");
}

TEST_CASE("Veridical Conflux sequence walkability: abyssea_la_theine",
          "[pathfinding][abyssea][confluxes][zone:abyssea_la_theine]")
{
    RunDbNpcSequenceWalkChecks("abyssea_la_theine", "Veridical Conflux #%");
}

#include "../zone_regression_common.h"
#include "../db_npc_sequence_utils.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: abyssea_altepa",
          "[pathfinding][abyssea][zone:abyssea_altepa]")
{
    RunZonePathfindingRegression("abyssea_altepa");
}

TEST_CASE("Veridical Conflux sequence walkability: abyssea_altepa",
          "[pathfinding][abyssea][confluxes][zone:abyssea_altepa]")
{
    RunDbNpcSequenceWalkChecks("abyssea_altepa", "Veridical Conflux #%");
}

# Vanav-diel

Unified workspace for FFXI navmesh generation, routing, and visualization.

## Build

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

### Options

- `BUILD_BIN_CONVERT` – OBJ to navmesh converter (default: ON)
- `BUILD_BIN_ROUTING_CLI` – zone routing CLI (default: ON)
- `BUILD_BIN_ROUTING_SERVER` – HTTP routing server (default: ON)
- `BUILD_BIN_DEBUG_TOOL` – debug connectivity tool (default: ON)
- `BUILD_BIN_VISUALIZER` – navmesh visualizer (default: ON)
- `BUILD_UNIT_TESTS` – unit tests (default: ON)
- `VANAV_MSET_DIR` – path to navmesh directory (default: ./MSETs)

Useful `vanav_convert` runtime options:

- `--prune-unanchored-components` – prune disconnected navmesh components that have neither zone-line boundaries nor NPC anchors
- `--npc-db <path>` – SQLite `zone_graph.db` path for NPC anchor loading (defaults to `./zone_graph.db` when pruning is enabled and file exists)
- `--lock-cs` – keep the requested `--cs` and disable automatic cell-size fallback to coarser values
- `--normalize-winding` – legacy mixed-winding mode; flips downward-facing triangles upward, including ceilings

Example:

```bash
cmake -S . -B build -DBUILD_BIN_VISUALIZER=OFF -DBUILD_UNIT_TESTS=ON
```

## Binaries

- **vanav_convert** – OBJ to baked zone navmesh generator
- **vanav_query** – world and zone routing CLI
- **vanav_server** – local JSON REST routing server
- **vanav_debug** – connectivity diagnostic tool
- **vanav_viewer** – 3D navmesh visualizer

## vanav_server REST API

`vanav_server` exposes a small local HTTP API for name matching, zone lookup, and world-route generation.

### Start the Server

```bash
./build/vanav_server --db zone_graph.db --dir MSETs --host 127.0.0.1 --port 8765
```

Notes:

- Only `127.0.0.1` / `localhost` is accepted for `--host`
- Requests must use `POST /api`
- Responses use `Content-Type: application/json`
- Application-level failures are returned as JSON with `"ok": false`; unsupported methods and paths return HTTP `405` and `404`

### Common Response Shape

Successful responses:

```json
{
	"ok": true,
	"...": "command-specific payload"
}
```

Error responses:

```json
{
	"ok": false,
	"error": "message"
}
```

### Commands

#### `PING`

Request:

```json
{
	"command": "PING"
}
```

Response:

```json
{
	"ok": true,
	"result": "PONG"
}
```

#### `ZONE_NAME`

Looks up a zone name from a numeric zone ID.

Request:

```json
{
	"command": "ZONE_NAME",
	"zone_id": 230
}
```

Response:

```json
{
	"ok": true,
	"zone_name": "Southern San d'Oria"
}
```

#### `MATCH`

Returns the best NPC/target matches for a query string.

Request fields:

- `query` required string to search for
- `limit` optional integer, minimum `1`, default `10`

Request:

```json
{
	"command": "MATCH",
	"query": "Horst",
	"limit": 10
}
```

Response:

```json
{
	"ok": true,
	"matches": [
		{
			"index": 0,
			"score": 10000,
			"kind": "exact",
			"zone_name": "Port Jeuno",
			"name": "Horst",
			"matched_label": "Horst",
			"zone_id": 246,
			"pos_x": -95.5,
			"pos_y": -2.0,
			"pos_z": 12.25,
			"npcid": 17723456
		}
	]
}
```

Match fields:

- `index` zero-based index to feed into `start_index` or `end_index` for `WORLD_ROUTE`
- `score` match score used for ordering
- `kind` match type such as `exact`, `substring`, or `fuzzy`
- `matched_label` label text that matched the query
- `zone_name`, `zone_id`, `name`, `npcid` target identity
- `pos_x`, `pos_y`, `pos_z` target coordinates

#### `WORLD_ROUTE`

Builds a world route either from a named start target or from explicit start coordinates within a zone.

Required request patterns:

- Name-based start: `start_name` and `end_name`
- Coordinate-based start: `start_zone_id`, `start_x`, `start_y`, `start_z`, and `end_name`

Optional request fields:

- `start_index` zero-based disambiguation index for `start_name`, default `-1`
- `end_index` zero-based disambiguation index for `end_name`, default `-1`
- `file_output` boolean, default `true`
- `smooth_follow` boolean, default `false`
- `follow_step` float, minimum effective value `0.05`
- `follow_max` integer, minimum effective value `8`

Name-based request example:

```json
{
	"command": "WORLD_ROUTE",
	"start_name": "Port Jeuno",
	"end_name": "Horst",
	"start_index": -1,
	"end_index": 0,
	"file_output": true,
	"smooth_follow": true,
	"follow_step": 5.0,
	"follow_max": 2048
}
```

Coordinate-based request example:

```json
{
	"command": "WORLD_ROUTE",
	"start_zone_id": 246,
	"start_x": 10.0,
	"start_y": 0.0,
	"start_z": -20.0,
	"end_name": "Horst",
	"end_index": 0
}
```

Response:

```json
{
	"ok": true,
	"route_text": "...text output from PrintWorldRoute..."
}
```

`route_text` is the same textual route output produced by the routing code, JSON-escaped into a single string. It may include warnings appended as extra lines.

### Error Cases

Common error messages include:

- `missing command`
- `unknown command`
- `MATCH requires query`
- `ZONE_NAME requires zone_id`
- `unknown zone id`
- `WORLD_ROUTE requires end_name`
- `WORLD_ROUTE requires start_name, or start_zone_id with start_x/start_y/start_z`
- `WORLD_ROUTE requires all of start_x/start_y/start_z when any are provided`
- `WORLD_ROUTE with coordinate start requires start_zone_id`
- ambiguous match text listing candidate indices for `start_name` or `end_name`
- `start index out of range: N (max M)` / `end index out of range: N (max M)`

### curl Examples

```bash
curl -s http://127.0.0.1:8765/api \
	-H 'Content-Type: application/json' \
	-d '{"command":"PING"}'
```

```bash
curl -s http://127.0.0.1:8765/api \
	-H 'Content-Type: application/json' \
	-d '{"command":"MATCH","query":"Horst","limit":25}'
```

```bash
curl -s http://127.0.0.1:8765/api \
	-H 'Content-Type: application/json' \
	-d '{"command":"WORLD_ROUTE","start_name":"Port Jeuno","end_name":"Horst","end_index":0}'
```

## Conversion Features

Conversion code is split by stage:

- `src/conversion/preprocessing/` - OBJ-only mesh conditioning (flip, winding, weld, OBJ component pruning)
- `src/conversion/generation/` - Recast/Detour navmesh generation
- `src/conversion/postprocessing/` - navmesh-only processing (revoxelize, dead-component pruning, navmesh OBJ extraction)

### Default Coordinate Frame Transformation

`vanav_convert` applies this transform by default to convert FFXI's Y-down coordinate system to Recast's Y-up space:

```bash
./vanav_convert zone.obj zone.bin
```

Applies Rx(180°) rotation (Y→-Y, Z→-Z) to OBJ geometry before voxelization.

OBJ triangle winding is preserved by default so ceilings are not treated as
walkable floors. For mixed-winding exports, `--normalize-winding` restores the
legacy behavior, but can create walkable ceiling surfaces.

Database NPC coordinates are expected in the same frame as the resulting
navmesh. Zone connection JSON coordinates are transformed with the OBJ when
the default transform is enabled.

### --revoxelize: Legacy Second Pass

When used with the default transform, `--revoxelize` re-voxelizes the generated
navmesh surface in-process:

```bash
./vanav_convert --revoxelize zone.obj zone.bin
```

This opt-in legacy operation is lossy: it re-erodes an already-eroded surface,
omits original obstacles and detail geometry, and can raise surfaces, narrow
passages, or change connectivity. It does not guarantee better paths. Validate
the resulting mesh before use; `--lock-cs` applies to both passes.

See [ARCHITECTURE.md](ARCHITECTURE.md) for architectural context on coordinate-space handling, axis sensitivity, and revoxelization trade-offs.

## Tests

```bash
cmake --build build --target vanav_tests
./build/vanav_tests
```

Requires `BUILD_UNIT_TESTS=ON`.

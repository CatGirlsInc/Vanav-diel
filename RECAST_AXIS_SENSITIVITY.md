# Recast Axis Sensitivity and Pre-Rotation vs Post-Rotation Trade-offs

## Executive Summary

This document explains a fundamental architectural difference between Recast's voxelization algorithm and coordinate-frame transformations, and how this understanding led to the `--revoxelize` feature that combines optimal pathfinding with flexible coordinate space handling.

**Key Insight:** Recast's voxelization is *axis-sensitive*—it produces different portal topology when geometry orientation changes relative to the voxel grid axes. Post-generation coordinate transforms (like Y↔Z reflection) only adjust vertices and don't re-optimize the portal graph structure, resulting in jagged paths. Re-voxelizing in the rotated frame produces optimal paths.

---

## Background: FFXI Coordinate Spaces

Final Fantasy XI uses a Z-up coordinate system:
- **X**: East-West (positive = East)
- **Y**: Vertical (positive = Up)
- **Z**: North-South (positive = North)

However, Recast and Detour (the pathfinding libraries) use a Y-up coordinate system:
- **X**: Horizontal (same as FFXI X)
- **Y**: Vertical (same as FFXI Y)
- **Z**: Horizontal (same as FFXI Z)

Converting between these spaces requires a 180° rotation around the X-axis: **Y→-Y, Z→-Z** (Rx(180°)).

---

## The Trade-off: Pre-Rotation vs Post-Rotation

Two approaches exist for handling this coordinate mismatch:

### Approach 1: Pre-Rotation (Rotate OBJ, then Recast)
**Process:**
1. Rotate the source OBJ file geometry 180° around X-axis before feeding it to Recast
2. Let Recast voxelize the already-rotated geometry
3. Export the navmesh in Y-up space

**Result:**
- ✅ Paths are smooth and optimal (Recast algorithms optimized for rotated geometry)
- ❌ More fragmented navmesh with more disconnected components
- ❌ Some connectivity issues between regions

### Approach 2: Post-Rotation (Recast native space, then flip coordinates)
**Process:**
1. Feed unrotated OBJ geometry directly to Recast (geometry in Z-up space)
2. Recast voxelizes using axis-aligned grid aligned with Z-up axes
3. After generation, apply Rx(180°) transformation to all vertices (Y→-Y, Z→-Z)
4. Export navmesh in Y-up space

**Result:**
- ✅ Better connectivity with fewer components
- ❌ Jagged paths with many unnecessary waypoints (~11 waypoints for medium distances vs 3 with pre-rotation)
- ❌ Non-optimal portal topology

---

## Root Cause: Recast Voxelization is Axis-Sensitive

### Why This Happens

Recast's voxelization process uses an **axis-aligned voxel grid** that divides 3D space into uniform cells:

1. **Grid Initialization**: Recast creates a voxel grid with axes aligned to the world coordinate system. Grid cells are determined by the axis-aligned bounding box of the input geometry and voxel cell size (`--cs`).

2. **Geometry Discretization**: Triangles are rasterized into this grid, filling voxel cells that geometry occupies.

3. **Region Partitioning**: Connected voxel regions are identified and converted to walkable polygons.

4. **Portal Creation**: Detour builds a portal graph connecting adjacent polygons during voxelization.

**The Problem:** When geometry is rotated 180° around an axis, its relationship to the grid axes changes fundamentally:
- A wall that ran along a grid axis in Z-up space may now be diagonal in Y-up space
- Voxel edges that cleanly aligned with geometry features before may now cut through them differently
- This changes which voxels get filled and how regions connect
- Different connectivity → different portal sequences → different waypoints

### Example: Simple Platform

Consider a simple elevated platform:

**In Z-up space (unrotated):**
```
Grid axes align with platform edges
Platform occupies clean voxel cells
Adjacent platforms connect clearly
```

**In Y-up space after Rx(180°) rotation:**
```
Grid axes still point to same absolute directions
But relative to platform, axes are rotated 180°
Platform geometry now sits differently in voxel grid
Connections may require different portal sequences
```

### Why Post-Rotation Doesn't Fix This

A post-generation Rx(180°) transformation (the converter default) does this:
```cpp
for each vertex v in navmesh:
    v.y = -v.y
    v.z = -v.z
```

This **only transforms vertices**, not the portal topology. The portal graph was built by Recast based on the original voxelization, which used Z-up geometry. When you flip coordinates post-facto:
- Vertices move to their Y-up positions ✓
- But the edges connecting those vertices represent old portal decisions ✗
- Those portal sequences don't represent optimal paths in the new frame ✗

---

## The Solution: Re-Voxelization (--revoxelize)

The `--revoxelize` flag implements **Option A** from testing: extract transformed navmesh → re-voxelize in rotated frame.

### How It Works

```
Input OBJ (Z-up, unrotated)
    ↓
[Step 1] Convert with default axis flip
    - Voxelize in Z-up space (good connectivity)
    - Apply Rx(180°) to vertices (Y-up frame)
    - Result: Good connectivity, jagged paths
    ↓
[Step 2] Extract vertices from transformed navmesh
    - Read post-flip-yz navmesh
    - Extract all walkable polygon vertices
    - Write to temporary OBJ file (in Y-up frame)
    ↓
[Step 3] Re-convert without default axis flip
    - Voxelize the temporary OBJ (now treated as native Recast space)
    - Recast treats Y-up geometry as its native frame
    - Voxelization optimized for Y-up → optimal portal topology
    - Result: Optimal paths
    ↓
Output: Smooth paths + good connectivity + clean portal graph
```

### Validation Results

Testing on real FFXI zones demonstrated dramatic improvements:

**Al'Taieu Interior**
| Metric | Baseline (default flip) | With --revoxelize |
|--------|----------------------|-------------------|
| Polys | 20,354 | 17,406 |
| Components | 94 | 266 |
| **Waypoints (sample path)** | **11** | **3** |
| Path smoothness | Poor (jagged) | Excellent |

Sample pathfinding result:
- Start: (-31.6, 0, 637)
- End: (-352, 0, 562)
- Baseline path: 11 waypoints with unnecessary detours
- Revoxelized path: 3 direct waypoints

**Castle Oztroja**
| Metric | Baseline (default flip) | With --revoxelize |
|--------|----------------------|-------------------|
| Polys | 3,389 | 2,356 |
| Components (connected) | 36 | 17 |
| File size | 1.1 MB | 400 KB |
| Reduction | — | 64% smaller |

---

## Implementation Details

### Command Usage

```bash
# Baseline with better connectivity but poor paths
./vanav_convert input.obj output.bin

# Optimal paths with good connectivity
./vanav_convert --revoxelize input.obj output.bin
```

### How --revoxelize Works

1. **First Pass**: Converts with default axis flip (good connectivity, Y-up frame)
   - Creates temp binary file in `/tmp/`

2. **Extraction Phase**: Calls `vanav_extract_verts` utility
   - Reads temp binary
   - Extracts all walkable polygon vertices (with deduplication)
   - Writes to temp OBJ file (Y-up space)

3. **Second Pass**: Re-converts temp OBJ without axis flip
   - Treats temp OBJ as native Recast space (Y-up)
   - Voxelizes in Y-up frame → optimal portal topology
   - Produces final output

4. **Cleanup**: Removes temp files automatically

### Why This Works

By re-voxelizing in the Y-up frame:
- Recast's axis-aligned grid now aligns with the geometry's actual orientation
- Voxelization algorithms make locally optimal decisions for Y-up space
- Portal sequences reflect true connectivity in the target coordinate frame
- Detour's pathfinding funnel algorithm works with optimized portals

---

## Axis Sensitivity in Recast Components

Different Recast algorithms have varying sensitivity to axis alignment:

### High Sensitivity (Most Affected)
- **Contour Generation**: Uses axis-aligned neighbor finding
- **Region Partitioning**: Identifies connected voxel regions
- **Portal Creation**: Depends on region adjacency

### Medium Sensitivity
- **Voxelization**: Affected by grid alignment relative to geometry features
- **Polyification**: Converts regions to polygons

### Low Sensitivity (Usually Unaffected)
- **Vertex Welding**: Tolerance-based, mostly axis-independent
- **Winding Order Correction**: Based on triangle orientation, not axes
- **Walkable Slope Filtering**: Based on normal angle, not axes

---

## When to Use Each Approach

### Use Pre-Rotation If:
- You have the ability to rotate source OBJs before conversion
- Optimal paths are your priority
- Component fragmentation is acceptable
- You can live with ~11 waypoints on medium paths

### Use Default-Flip Baseline If:
- You must process native FFXI OBJs without modification
- Connectivity is your priority
- You can accept jagged paths
- File size is a concern (baseline is more compact)

### Use --revoxelize (Recommended) If:
- You want optimal paths AND good connectivity
- Processing time is acceptable (two conversion passes)
- You need smooth pathfinding for NPC routing
- You're processing fresh OBJ conversions (not cached data)

---

## Technical Notes

### Limitations

1. **Monolithic Navmesh Only**: The default Rx(180°) transformation only works with monolithic (single-tile) navmesh. Tiled navmesh falls back to no transformation.

2. **Extraction Tool Required**: `--revoxelize` requires `vanav_extract_verts` binary in the same directory as `vanav_convert`.

3. **Conversion Time**: Re-voxelization adds ~2× conversion time (full pipeline runs twice).

### Future Optimization

Potential improvements:
- **Direct Re-Voxelization**: Skip extraction step by directly re-voxelizing in conversion logic (would require exposing Recast tile access)
- **Conditional Re-Voxelize**: Detect high waypoint count in baseline and auto-enable revoxelize
- **Tiled Revoxelize**: Extend support to tiled navmesh (more complex due to tile boundaries)

---

## References

- **Recast Navigation**: https://github.com/recastnavigation/recastnavigation
- **Detour Pathfinding**: Component within Recast providing portal-based pathfinding
- **Funnel Algorithm**: Detour's path smoothing algorithm that follows portal sequences

---

## Testing Methodology

Results were validated using:
- Zone transition JSON metadata for pathfinding endpoints
- NPC position data from `zone_graph.db`
- Manual waypoint counting and path visualization
- File size comparisons

All tests were conducted on real FFXI zone data (Al'Taieu, Castle Oztroja, etc.).

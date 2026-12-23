# Supported Grid Cells from Multi-Frame Obstacle Points

## Problem

A vehicle records a sequence of **frames**. Each frame contains obstacle points detected by a sensor,
expressed in the sensor's **local** 2D coordinate system, together with the vehicle's pose in the
**world** frame at that moment.

For each frame, transform every point into world coordinates:

1. Rotate the point **counterclockwise** by the frame's `yaw` (radians).
2. Translate it by `(tx, ty)`.

```
wx = cos(yaw) * x - sin(yaw) * y + tx
wy = sin(yaw) * x + cos(yaw) * y + ty
```

The world is divided into square grid cells of side `resolution`. A world point `(wx, wy)` falls in
the cell

```
(floor(wx / resolution), floor(wy / resolution))
```

with each index a 64-bit signed integer.

Return every grid cell that is observed by **at least `min_support` distinct frames**.

**Distinct** means each frame contributes **at most once** to a given cell: if several points of the
same frame fall in the same cell, that frame still counts as one observation of the cell.

The order of the returned cells does not matter.

## Signature

```cpp
struct Point2 {
    double x, y;
};

struct Frame {
    std::vector<Point2> points;
    double yaw;     // Counterclockwise, radians
    double tx, ty;  // Translation in world coordinates
};

using Cell = std::pair<int64_t, int64_t>;

std::vector<Cell> supportedCells(
    const std::vector<Frame>& frames,
    double resolution,
    int min_support);
```

## Examples

| Frames (local points, yaw, tx, ty) | resolution | min_support | Result |
|---|---|---|---|
| `{(0.2, 0.3)}, 0, 0, 0` and `{(0.7, 0.1)}, 0, 0, 0` | 1.0 | 2 | `[(0, 0)]` |
| `{(0.1, 0.1), (0.5, 0.5), (0.9, 0.9)}, 0, 0, 0` (one frame) | 1.0 | 2 | `[]` (one frame = one vote) |
| `{(-0.5, -0.5)}, 0, 0, 0` | 1.0 | 1 | `[(-1, -1)]` |
| `{(1.5, 0.5)}, pi/2, 10, 0` | 1.0 | 1 | `[(9, 1)]` |
| `{(2.5, -0.1)}, 0, 0, 0` | 0.5 | 1 | `[(5, -1)]` |

## Things to watch for

- **Unbounded world.** Points can be anywhere (e.g. `(1, 1)` and `(10000, 10000)` in the same frame).
  A fixed-size 2D array sized to the extent of the data can blow up memory; store only the cells that
  are actually hit (hash map keyed by cell).
- **Negative coordinates.** Use `floor`, not truncation toward zero: `-0.5` must map to cell `-1`.
- **Per-frame de-duplication.** Collect the cells of one frame in a set before voting.
- **Edge cases.** No frames, frames with no points, and `min_support` larger than the number of frames.

## Follow-up discussion

- Complexity: O(total points) expected time; memory O(distinct cells).
- `std::pair` has no default `std::hash`; you need a custom hash for `unordered_map`/`unordered_set`.
- Floating-point points that lie exactly on a cell boundary after rotation can fall on either side.

The solution with tests is in [solution.cpp](solution.cpp).

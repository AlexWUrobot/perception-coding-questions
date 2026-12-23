# Grid Cells Observed by Multiple Frames

## Problem

Each frame contains validated obstacle points in its local coordinate system. Transform the points
into a common world coordinate system, then return every grid cell observed in at least `min_support`
distinct frames.

### Requirements

- Rotate each point counterclockwise by the frame's `yaw` in radians, then translate it by `(tx, ty)`.
- Compute the cell indices as `(floor(world_x / resolution), floor(world_y / resolution))`.
- Each frame contributes at most one vote per cell, even if several of its points land in that cell.
- Return each qualifying cell once, in any order. If no cells qualify, return `[]`.
- Assume finite inputs, `resolution > 0`, `min_support >= 1`, and cell indices that fit in a signed
  64-bit integer.

---

*The sections below are notes added after the interview; they are not part of the original
problem.*

## Transform

```
world_x = cos(yaw) * x - sin(yaw) * y + tx
world_y = sin(yaw) * x + cos(yaw) * y + ty
```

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

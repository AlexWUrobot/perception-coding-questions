#include <cmath>
#include <cstdint>
#include <cstdio>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

using namespace std;

struct Point2 {
    double x, y;
};

struct Frame {
    std::vector<Point2> points;
    double yaw;     // Counterclockwise, radians
    double tx, ty;  // Translation in world coordinates
};

using Cell = std::pair<int64_t, int64_t>;

// std::pair has no default hash. Mix each coordinate (SplitMix64 finalizer)
// so nearby grid cells spread evenly across buckets.
struct CellHash {
    static uint64_t mix(uint64_t x) noexcept {
        x ^= x >> 30;
        x *= 0xbf58476d1ce4e5b9ULL;
        x ^= x >> 27;
        x *= 0x94d049bb133111ebULL;
        x ^= x >> 31;
        return x;
    }
    size_t operator()(const Cell& c) const noexcept {
        const uint64_t h1 = mix(static_cast<uint64_t>(c.first));
        const uint64_t h2 = mix(static_cast<uint64_t>(c.second));
        return static_cast<size_t>(h1 ^ (h2 + 0x9e3779b97f4a7c15ULL + (h1 << 6) + (h1 >> 2)));
    }
};

std::vector<Cell> supportedCells(
    const std::vector<Frame>& frames,
    double resolution,
    int min_support) {
    // Inputs are guaranteed valid, but guard anyway.
    if (frames.empty() || resolution <= 0.0 || min_support <= 0) {
        return {};
    }

    std::unordered_map<Cell, int, CellHash> votes;  // cell -> number of distinct frames
    std::unordered_set<Cell, CellHash> seen;        // cells hit by the current frame

    for (const Frame& f : frames) {
        if (f.points.empty()) {
            continue;
        }

        const double c = std::cos(f.yaw);  // computed once per frame
        const double s = std::sin(f.yaw);

        seen.clear();  // reuse the set: avoids reallocating for every frame
        seen.reserve(f.points.size());

        for (const Point2& p : f.points) {
            // Rotate counterclockwise by yaw, then translate.
            const double wx = c * p.x - s * p.y + f.tx;
            const double wy = s * p.x + c * p.y + f.ty;
            // floor, not truncation: -0.5 must map to -1, not 0.
            seen.emplace(static_cast<int64_t>(std::floor(wx / resolution)),
                         static_cast<int64_t>(std::floor(wy / resolution)));
        }

        for (const Cell& cell : seen) {  // one vote per frame per cell
            ++votes[cell];
        }
    }

    std::vector<Cell> result;
    result.reserve(votes.size());
    for (const auto& kv : votes) {  // C++14: no structured bindings
        if (kv.second >= min_support) {
            result.push_back(kv.first);
        }
    }
    return result;
}

// ---------------- Tests ----------------

static void printCells(const char* name, std::vector<Cell> cells) {
    std::printf("%s: [", name);
    for (size_t i = 0; i < cells.size(); ++i) {
        std::printf("%s(%lld, %lld)", i ? ", " : "",
                    static_cast<long long>(cells[i].first),
                    static_cast<long long>(cells[i].second));
    }
    std::printf("]\n");
}

int main() {
    const double kPi = std::acos(-1.0);

    // 1. Same cell seen by two frames -> qualifies with min_support = 2.
    {
        std::vector<Frame> frames = {
            {{{0.2, 0.3}}, 0.0, 0.0, 0.0},
            {{{0.7, 0.1}}, 0.0, 0.0, 0.0},
        };
        printCells("two frames, same cell (expect (0, 0))", supportedCells(frames, 1.0, 2));
    }

    // 2. Several points of ONE frame in the same cell -> still one vote.
    {
        std::vector<Frame> frames = {
            {{{0.1, 0.1}, {0.5, 0.5}, {0.9, 0.9}}, 0.0, 0.0, 0.0},
        };
        printCells("one frame, three points (expect [])", supportedCells(frames, 1.0, 2));
    }

    // 3. Negative coordinates need floor, not truncation.
    {
        std::vector<Frame> frames = {
            {{{-0.5, -0.5}}, 0.0, 0.0, 0.0},
        };
        printCells("negative point (expect (-1, -1))", supportedCells(frames, 1.0, 1));
    }

    // 4. Rotation by 90 deg CCW: (1.5, 0.5) -> (-0.5, 1.5), then translate by (10, 0) -> (9.5, 1.5).
    {
        std::vector<Frame> frames = {
            {{{1.5, 0.5}}, kPi / 2.0, 10.0, 0.0},
        };
        printCells("rotate 90 + translate (expect (9, 1))", supportedCells(frames, 1.0, 1));
    }

    // 5. Resolution other than 1: world (2.5, -0.1) with resolution 0.5 -> (5, -1).
    {
        std::vector<Frame> frames = {
            {{{2.5, -0.1}}, 0.0, 0.0, 0.0},
        };
        printCells("resolution 0.5 (expect (5, -1))", supportedCells(frames, 0.5, 1));
    }

    // 6. Different local points that land in the same world cell after each frame's pose.
    {
        std::vector<Frame> frames = {
            {{{1.2, 0.2}}, 0.0, 0.0, 0.0},       // world (1.2, 0.2)
            {{{0.2, 0.2}}, 0.0, 1.0, 0.0},       // world (1.2, 0.2)
            {{{5.0, 5.0}}, 0.0, 0.0, 0.0},       // other cell, one vote only
        };
        printCells("two poses, same world cell (expect (1, 0))", supportedCells(frames, 1.0, 2));
    }

    // 7. Edge cases: no frames, and a frame with no points.
    {
        std::vector<Frame> none;
        printCells("no frames (expect [])", supportedCells(none, 1.0, 1));
        std::vector<Frame> empty = {{{}, 0.0, 0.0, 0.0}};
        printCells("empty frame (expect [])", supportedCells(empty, 1.0, 1));
    }

    return 0;
}

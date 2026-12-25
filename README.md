# Image / LiDAR Interview Questions

Coding questions on perception, sensor fusion and LiDAR / camera geometry, each with a problem
statement and a C++ solution.

| Question | Topic | Files |
|---|---|---|
| Grid cells observed by multiple frames | Frame transforms, BEV occupancy grid, hashing | [problem](grid_cells/problem.md) · [中文詳解](grid_cells/explanation_zh.md) · [solution](grid_cells/solution.cpp) |

![Grid cells observed by multiple frames](grid_cells/images/animation.gif)

## Build and run

```sh
g++ -std=c++14 -O2 grid_cells/solution.cpp -o grid_cells_demo
./grid_cells_demo
```

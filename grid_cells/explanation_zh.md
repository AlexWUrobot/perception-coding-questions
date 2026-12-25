# Grid Cells Observed by Multiple Frames：中文詳解

> 原題（英文）見 [problem.md](problem.md)，完整程式見 [solution.cpp](solution.cpp)。

![動畫](images/animation.gif)

---

## 1. 題目在問什麼？

想像一台車（或機器人）一路上拍了很多張 **frame**。每一張 frame 裡有一些障礙物的點，例如 LiDAR 或 BEV
偵測模型輸出的點。這些點的座標是用 **感測器自己的座標系（local frame）** 表示的，也就是「以車子當下的位置為原點、
車頭方向為 x 軸」。

每一張 frame 也附帶車子當下在 **世界座標（world frame）** 中的姿態（pose）：

| 欄位 | 意義 |
|---|---|
| `yaw` | 車頭相對於世界 x 軸的角度，單位是弧度，**逆時針為正** |
| `tx, ty` | 車子（感測器原點）在世界座標中的位置 |

要做的事情有三步：

1. 把每張 frame 的點從 local 座標 **轉換到 world 座標**。
2. 把 world 平面切成邊長 `resolution` 的正方形格子，算出每個點落在哪一格。
3. 回傳所有「**至少被 `min_support` 張不同 frame 看到**」的格子。

### 為什麼要這樣做？（實務背景）

單一 frame 的偵測常有雜訊（false positive）。如果某個格子在很多張不同的 frame 裡都被看到有障礙物，
它就比較可能是 **真的、靜態的** 障礙物。這就是一種最簡單的 **多幀投票（multi-frame voting）**，
常見於 BEV occupancy grid、靜態地圖建構、sensor fusion 的前處理。

---

## 2. 座標轉換：先旋轉，再平移

題目規定：**先逆時針旋轉 `yaw`，再平移 `(tx, ty)`**。

```
world_x = cos(yaw) * x - sin(yaw) * y + tx
world_y = sin(yaw) * x + cos(yaw) * y + ty
```

寫成矩陣形式：

```
[world_x]   [cos θ  -sin θ] [x]   [tx]
[world_y] = [sin θ   cos θ] [y] + [ty]
```

### 旋轉公式怎麼來的？

把點寫成極座標：`x = r cos φ`，`y = r sin φ`。逆時針轉 θ 之後，角度變成 `φ + θ`，長度 `r` 不變：

```
x' = r cos(φ + θ) = r cos φ cos θ - r sin φ sin θ = x cos θ - y sin θ
y' = r sin(φ + θ) = r sin φ cos θ + r cos φ sin θ = x sin θ + y cos θ
```

### 快速自我檢查

| yaw | 點 (1, 0) 轉完會到 | 直覺 |
|---|---|---|
| 0° | (1, 0) | 不動 |
| +90° | (0, 1) | x 軸轉到 y 軸（逆時針） |
| 180° | (-1, 0) | 反向 |
| -90° | (0, -1) | 順時針 |

### 常見錯誤

- **順序搞反**：先平移再旋轉，會讓平移量也被旋轉，結果完全不同。題目明確要求 **先旋轉、後平移**。
- **sin 的正負號寫反**：等於轉成順時針。可以用上表的 `(1, 0)` 轉 +90° 來驗算。
- **角度單位**：`yaw` 已經是弧度，**不要** 再乘 `π/180`。

---

## 3. 算格子：一定要用 `floor`

```
cell_x = floor(world_x / resolution)
cell_y = floor(world_y / resolution)
```

格子 `(i, j)` 代表的範圍是 `[i·res, (i+1)·res) × [j·res, (j+1)·res)`。

### 為什麼不能用 `(int)` 或 `static_cast<int64_t>` 直接轉？

C++ 的整數轉型是 **往 0 截斷（truncation）**，不是往下取整：

| world_x（res = 1） | `floor` | `(int64_t)` 截斷 | 正確格子 |
|---|---|---|---|
| 2.7 | 2 | 2 | 2 ✅ |
| -0.5 | **-1** | **0** ❌ | -1 |
| -1.2 | -2 | -1 ❌ | -2 |

如果用截斷，`(-1, 0)` 區間和 `[0, 1)` 區間都會被算進格子 0，格子 0 變成兩倍寬，負數那一側的格子全部錯一格。
**所以要先 `std::floor`，再轉成 `int64_t`。**

### 為什麼格子索引用 `int64_t`？

題目保證索引在 signed 64-bit 範圍內。若用 `int`（32-bit），在大地圖、小解析度時可能溢位，
例如世界座標 1e7 m、resolution 0.001 m，索引就是 1e10，超過 `int` 的上限約 2.1e9。

---

## 4. 「distinct frames」：每張 frame 對每個格子最多一票

這是本題最容易漏掉的條件。

> Each frame contributes at most one vote per cell, even if several of its points land in that cell.

例如 frame A 有 2 個點都落在格子 `(1, 1)`，那 A 只能給 `(1, 1)` **一票**，不是兩票。

**為什麼？** 我們要的是「有幾次獨立的觀測看到這格」。同一張 frame 裡多個點落在同一格，
只代表那個障礙物比較大或點比較密，不代表被多看了幾次。如果直接數點數，一張很密的 frame
就能讓某一格單獨達到 `min_support`，投票就失去意義了。

**做法：** 處理每張 frame 時，先把它打到的格子放進一個 **set** 去重，處理完整張 frame 後，
再對 set 裡每個格子 `+1`。

---

## 5. 資料結構：為什麼用 hash map，不用 2D 陣列？

### 直覺解法：開一個 2D 陣列

如果世界範圍已知而且很小，開一個 `votes[H][W]` 陣列最快。

### 問題：世界可以無限大

面試時面試官特別追問過這點：

> 第一張 frame 有一個點在 `(1, 1)`，另一個在 `(1000, 1000)`，然後又來一個 `(10000, 10000)`……

點的範圍沒有上限，2D 陣列的大小取決於 **最遠的點**，而不是 **點的數量**，記憶體會爆掉；
負數座標還要額外處理 offset。

### 正確做法：只存「有被打到」的格子（稀疏表示）

```cpp
std::unordered_map<Cell, int, CellHash> votes;  // 格子 -> 被幾張不同 frame 看到
std::unordered_set<Cell, CellHash> seen;        // 目前這張 frame 打到哪些格子
```

- 記憶體只跟「不同格子的數量」成正比。
- 負數索引不需要特別處理。
- 查詢和更新的期望時間都是 O(1)。

### `std::pair` 沒有預設的 hash

`std::unordered_map<std::pair<int64_t,int64_t>, int>` **直接寫會編譯失敗**，因為標準庫沒有提供
`std::hash<std::pair<...>>`，必須自己寫一個 hash：

```cpp
struct CellHash {
    static uint64_t mix(uint64_t x) noexcept { /* SplitMix64 finalizer */ }
    size_t operator()(const Cell& c) const noexcept {
        const uint64_t h1 = mix(static_cast<uint64_t>(c.first));
        const uint64_t h2 = mix(static_cast<uint64_t>(c.second));
        return h1 ^ (h2 + 0x9e3779b97f4a7c15ULL + (h1 << 6) + (h1 >> 2));
    }
};
```

- **為什麼要 `mix`？** 相鄰格子的索引只差 1。如果只寫 `x ^ y` 這種簡單的 hash，很多不同的格子會撞到同一個值，
  例如 `(1, 2)` 和 `(2, 1)`，或所有 `x == y` 的格子都得到 0，碰撞一多，`unordered_map` 會退化成接近 O(n)。
  SplitMix64 會把每個 bit 打散，讓相鄰格子分散到不同的 bucket。
- **為什麼兩個座標要分開 mix 再合併？** 這樣 `(a, b)` 和 `(b, a)` 會得到不同的 hash。

另一種常見寫法是把兩個 32-bit 座標塞進一個 64-bit key，但本題索引可能用到完整的 64-bit，
塞不下，所以這裡用 pair 加自訂 hash。

---

## 6. 演算法步驟

```
votes = {}                         # cell -> 票數
for 每張 frame f:
    c, s = cos(f.yaw), sin(f.yaw)  # 每張 frame 只算一次
    seen = {}                      # 這張 frame 打到的格子（去重用）
    for 每個點 p in f.points:
        wx = c*p.x - s*p.y + f.tx
        wy = s*p.x + c*p.y + f.ty
        seen.add( (floor(wx/res), floor(wy/res)) )
    for cell in seen:
        votes[cell] += 1           # 一張 frame 對一個格子只投一票
return [cell for cell, n in votes if n >= min_support]
```

### 複雜度

令 P = 所有 frame 的點數總和，C = 不同格子的數量（C ≤ P）。

| | |
|---|---|
| 時間 | **O(P)**（期望值，hash 操作平均 O(1)） |
| 空間 | **O(C)**，加上單張 frame 的 `seen`，最多等於該 frame 的點數 |

`cos` 和 `sin` 只在每張 frame 算一次，不是每個點都算；這在點很多時差很多。

---

## 7. 手算範例（對照圖片）

![示意圖](images/diagram.png)

參數：`resolution = 1`，`min_support = 2`。

### Frame A：yaw = 0°，(tx, ty) = (1, 1)

yaw = 0 時不用旋轉，直接加平移。

| local 點 | world 點 | 格子 |
|---|---|---|
| (0.30, 0.40) | (1.30, 1.40) | (1, 1) |
| (0.70, 0.75) | (1.70, 1.75) | (1, 1) ← 同格 |
| (2.50, 0.50) | (3.50, 1.50) | (3, 1) |
| (3.60, 2.60) | (4.60, 3.60) | (4, 3) |

去重後 A 打到的格子是 `{(1,1), (3,1), (4,3)}`，各 +1。
**注意 `(1, 1)` 有兩個點，但 A 只投一票。**

### Frame B：yaw = +90°，(tx, ty) = (4, 0)

cos 90° = 0，sin 90° = 1，所以旋轉後 `(x, y) → (-y, x)`。

| local 點 | 旋轉後 | world 點 | 格子 |
|---|---|---|---|
| (1.60, 2.50) | (-2.50, 1.60) | (1.50, 1.60) | (1, 1) |
| (1.30, 0.60) | (-0.60, 1.30) | (3.40, 1.30) | (3, 1) |
| (3.50, 1.50) | (-1.50, 3.50) | (2.50, 3.50) | (2, 3) |

B 打到的格子是 `{(1,1), (3,1), (2,3)}`，各 +1。

### Frame C：yaw = -45°，(tx, ty) = (0, 3)

cos(-45°) ≈ 0.7071，sin(-45°) ≈ -0.7071，所以
`world_x ≈ 0.7071·(x + y)`，`world_y ≈ 0.7071·(y - x) + 3`。

| local 點 | world 點 | 格子 |
|---|---|---|
| (2.19, -0.35) | (1.30, 1.20) | (1, 1) |
| (1.63, 2.05) | (2.60, 3.30) | (2, 3) |
| (0.00, -0.85) | **(-0.60, 2.40)** | **(-1, 2)** ← floor(-0.6) = -1 |

C 打到的格子是 `{(1,1), (2,3), (-1,2)}`，各 +1。

### 統計票數

| 格子 | 投票的 frame | 票數 | ≥ 2？ |
|---|---|---|---|
| (1, 1) | A, B, C | 3 | ✅ |
| (3, 1) | A, B | 2 | ✅ |
| (2, 3) | B, C | 2 | ✅ |
| (4, 3) | A | 1 | ❌ |
| (-1, 2) | C | 1 | ❌ |

**答案：`[(1, 1), (2, 3), (3, 1)]`**，順序不重要。

如果誤把同一張 frame 的點數都算進去，`(1, 1)` 會變成 4 票；在這個例子裡答案剛好不變，
但只要把 `min_support` 調成 4，就會錯誤地回傳 `(1, 1)`。

---

## 8. 程式碼重點逐段說明

```cpp
if (frames.empty() || resolution <= 0.0 || min_support <= 0) return {};
```
題目保證輸入合法，但加上防呆不花成本，也能讓面試官看到你有想到邊界情況。

```cpp
const double c = std::cos(f.yaw);
const double s = std::sin(f.yaw);
```
每張 frame 只算一次三角函數。

```cpp
seen.clear();
seen.reserve(f.points.size());
```
重複使用同一個 set，避免每張 frame 都重新配置記憶體；`reserve` 可以減少 rehash。

```cpp
seen.emplace(static_cast<int64_t>(std::floor(wx / resolution)),
             static_cast<int64_t>(std::floor(wy / resolution)));
```
先 `floor` 再轉型（見第 3 節）。用 set 自動去重（見第 4 節）。

```cpp
for (const Cell& cell : seen) ++votes[cell];
```
整張 frame 處理完才投票，保證一張 frame 對一個格子只有一票。

```cpp
for (const auto& kv : votes) if (kv.second >= min_support) result.push_back(kv.first);
```
最後篩選。每個格子在 map 裡只出現一次，所以結果天然不重複。

---

## 9. 邊界情況清單

| 情況 | 預期結果 | 程式中的處理 |
|---|---|---|
| 沒有任何 frame | `[]` | 開頭直接 return |
| 某張 frame 沒有點 | 該 frame 不投票 | `continue` |
| 負數座標 | 用 `floor` 正確對應 | `std::floor` |
| 同 frame 多點同格 | 只算一票 | `unordered_set` 去重 |
| `min_support` > frame 數 | `[]` | 自然篩不到 |
| 點非常分散（無限大世界） | 記憶體只跟格子數成正比 | hash map 稀疏儲存 |
| 點剛好在格線上 | `floor` 歸到右／上方的格子 | 依定義 `[i, i+1)` |
| `resolution` 不是 1 | 先除再 floor | `wx / resolution` |

`solution.cpp` 的 `main()` 有 7 組測試，涵蓋上面大部分情況。

---

## 10. 面試可能的追問

1. **浮點誤差**：旋轉後的點如果非常接近格線（例如 0.9999999 和 1.0000001），可能被分到不同格子。
   實務上可以加一個很小的 epsilon，或接受這個誤差，因為它只影響邊界上的點。
2. **如果 frame 是串流進來的？** 維護 `votes` 即可，每來一張就更新；若只看最近 N 張（sliding window），
   還要記住每張 frame 投了哪些格子，frame 過期時把票扣回來。
3. **如果要平行化？** 每張 frame 各自算出 `seen` 可以平行處理；合併時再加總票數，或用每個 thread
   各自的 map 最後 reduce。
4. **如果要更省記憶體？** 可以把兩個座標壓成一個 64-bit key（前提是範圍夠小），或用 open addressing
   的 hash map（例如 `absl::flat_hash_map`）取代 `std::unordered_map`。
5. **跟真實系統的關係？** 這是 BEV occupancy / 靜態地圖融合的簡化版。真實系統還會考慮每個觀測的不確定性
   （用機率或 log-odds，而不是整數票數）、時間衰減，以及動態物體的濾除。

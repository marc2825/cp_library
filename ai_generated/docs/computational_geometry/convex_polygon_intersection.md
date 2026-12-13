---
documentation_of: //computational_geometry/convex_polygon_intersection.hpp
---

# 凸多角形の共通部分（H-13）

[カテゴリ](README.md) / [H全22項目](../geometry_extensions/README.md) / [実装](../../computational_geometry/convex_polygon_intersection.hpp) / [操作できる図解](../../visualizations/computational_geometry/index.html#convex_polygon_intersection)

## API・使用条件

`rational::convex_polygon_intersection(a,b)`。

入力の凸頂点集合をstrict CCWへ正規化する。戻り値は空・一点・線分・凸多角形を区別できる頂点列。整数・旧128bit有理点はrational::Pointへ明示変換できる。

C++17、namespace `cp::geometry::rational`。`rational::Point`は座標が任意精度の有理数`BigRational`（`rational::Scalar`）の点で、`exact::Point`（int64）や`exact::RationalPoint`から明示的に変換できます。EPSを使わず厳密に計算します。BigIntのためBoost.Multiprecisionのヘッダを使いますが、追加リンクは不要です。各ヘッダまたはcomputational_geometry/all.hppから利用できます。

## 原理・計算量

片方の各辺の左側で他方を切断し、点・線分に退化した交差も厳密に残す。

入力n,mの凸包構築を含めO(n log n+m log m+m(n+m))（bの各辺でaを切り、途中の多角形は高々n+m頂点）、O(n+m)追加領域。

## 使用例

[コンパイル可能なソース](../../examples/geometry_extensions/convex_polygon_intersection.cpp)。

```cpp
#include "computational_geometry/convex_polygon_intersection.hpp"
#include <iomanip>
#include <iostream>
using namespace cp::geometry;
int main() {
    std::cout << std::setprecision(6);
    auto p = rational::convex_polygon_intersection({{0, 0}, {3, 0}, {3, 3}, {0, 3}},
                                                   {{2, -1}, {4, -1}, {4, 2}, {2, 2}});
    std::cout << p.size() << " " << rational::approximate(cp::abs(rational::signed_area2(p)) / 2) << "\n";
}
```

出力:

```text
4 2
```

## 使用する問題・検証

凸多角形の共通部分を必要とする領域処理・幾何クエリ。競技用途では入力規模と退化条件を先に確認してください。

[比較検証一覧](../geometry_extensions/README.md#検証)。格子の全列挙・独立数値積分・空円条件・Eulerの式・面の向きと体積などで照合し、Debug/NDEBUG・libstdc++ debug mode・sanitizerを確認します。オンライン提出ACは未確認です。

[一次資料・設計判断](../geometry_extensions/references.md) / [図解で省略していること](../../visualizations/computational_geometry/index.html#convex_polygon_intersection)。

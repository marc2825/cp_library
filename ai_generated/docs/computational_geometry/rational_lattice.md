---
documentation_of: //computational_geometry/rational_lattice.hpp
---

# 有理凸領域の格子点・整数凸包（H-10）

[カテゴリ](README.md) / [H全22項目](../geometry_extensions/README.md) / [実装](../../computational_geometry/rational_lattice.hpp) / [操作できる図解](../../visualizations/computational_geometry/index.html#rational_lattice)

## API・使用条件

`rational::count_lattice_points(points)`、`integer_hull(points,max_columns=1000000)`。

任意の有理点の集合を受け取り、その凸包（境界込み）を領域とする。空・点・線分も扱う。計数結果BigInt。整数凸包だけは整数x列を走査し、予算超過をlength_errorで拒否する。

C++17、namespace `cp::geometry::rational`。`rational::Point`は座標が任意精度の有理数`BigRational`（`rational::Scalar`）の点で、`exact::Point`（int64）や`exact::RationalPoint`から明示的に変換できます。EPSを使わず厳密に計算します。BigIntのためBoost.Multiprecisionのヘッダを使いますが、追加リンクは不要です。各ヘッダまたはcomputational_geometry/all.hppから利用できます。

## 原理・計算量

上下境界の一次式にfloor-sumを適用する。整数凸包は各整数x列の最下端・最上端だけを凸包へ入れる。

頂点n、floor-sumのEuclid反復数Lとして計数O(n²+nL)。整数凸包は走査列WでO(n²+W log(W+1))、O(n+W)領域。bit計算量は別。

## 使用例

[コンパイル可能なソース](../../examples/geometry_extensions/rational_lattice.cpp)。

```cpp
#include "computational_geometry/rational_lattice.hpp"
#include <iomanip>
#include <iostream>
using namespace cp::geometry;
int main() {
    std::cout << std::setprecision(6);
    std::vector<rational::Point> p{{0, 0}, {3, 0}, {3, 2}, {0, 2}};
    std::cout << rational::count_lattice_points(p) << " " << rational::integer_hull(p).size() << "\n";
}
```

出力:

```text
12 4
```

## 使用する問題・検証

有理凸領域の格子点・整数凸包を必要とする領域処理・幾何クエリ。競技用途では入力規模と退化条件を先に確認してください。

[比較検証一覧](../geometry_extensions/README.md#検証)。格子の全列挙・独立数値積分・空円条件・Eulerの式・面の向きと体積などで照合し、Debug/NDEBUG・libstdc++ debug mode・sanitizerを確認します。オンライン提出ACは未確認です。

[一次資料・設計判断](../geometry_extensions/references.md) / [図解で省略していること](../../visualizations/computational_geometry/index.html#rational_lattice)。

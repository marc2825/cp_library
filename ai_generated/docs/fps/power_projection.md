---
title: Power Projection（Q-27）
documentation_of: //fps/power_projection.hpp
---

# Power Projection（Q-27）

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../fps/power_projection.hpp) / [操作できる図解](../../visualizations/fps/index.html#power_projection)

## API・使用条件

`power_projection<Mod,Root>(weights,g,count)` → count項、結果k=Σ weights[i][x^i]g^k。

weights長が打切り精度。gの定数は非零でも可。空weightsは全0、count=0は空。max(n,count)がfps_max_sizeを超えるか、n≥2かつcount≥2で最初の段の2変数の積（xを幅2n−1で詰めた長さ6n−3）がntt_max_sizeを超えると`length_error`（既定の法ではn≤1,398,101、法97ではn≤5、法17ではn≤3）。

C++17、namespace `cp`。既定は `Mod=998244353, Root=3`（NTTの素数と原始根）。結果はちょうどcount項です。

例外は上の`length_error`だけです。

## 原理・計算量

[x^(n−1)] reverse(weights)/(1−yg(x))を二変数Bostan–Moriで縮約。x次数を半分、y次数を倍にする。

O(M(n) log n+M(count))時間、保持する段のplanを含めO(n log n+count)領域。 M(n) はNTTによる長さnの積の時間です。

## 使用例

[コンパイルして動かすソース](../../examples/fps/power_projection.cpp)。

```cpp
#include "fps/power_projection.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() { print(cp::power_projection({1, 2, 3, 4}, {0, 1, 1}, 4)); }
```

出力:

```text
1 5 11 4
```

## 使用する問題・検証範囲

通常FPSの双対合成、冪の係数に対する重み付き集約に使用します。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。`python3 verify/run_fps.py`でも、[素朴な別実装との乱択比較](../../verify/fps/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類）を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/fps/index.html#power_projection)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。

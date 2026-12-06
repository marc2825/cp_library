---
title: GCD / LCM Convolution（共通入口）
documentation_of: //convolution/gcd_lcm_convolution.hpp
---

# GCD / LCM Convolution（共通入口）

約数・倍数の変換を使う3.14の実装を共有します。

[カテゴリ索引](README.md) / [B項目の一覧](../b_16_20/README.md) / [操作できる図解](../../visualizations/convolution/index.html#gcd_lcm_convolution) / [一次資料と設計判断](../b_16_20/references.md)

## API・使用条件

`gcd_convolution(const vector<T>& a, const vector<T>& b) -> vector<T>`、`lcm_convolution`も同じ形。添字0は使いません。出力長はmax(|a|,|b|)で、短い方を0で補います（一方が空なら他方と同じ長さの0列）。

[GCDの既存説明](../number_theory_convolution/gcd_convolution.md)と[LCMの既存説明](../number_theory_convolution/lcm_convolution.md)を参照。LCMは出力範囲外の組を捨てます。標準整数の途中超過は例外。

## usage

```cpp
#include <iostream>
#include <vector>
#include "../../convolution/gcd_lcm_convolution.hpp"

int main() {
    auto c = cp::gcd_convolution(std::vector<int>{0, 1, 2}, std::vector<int>{0, 3, 4});
    std::cout << c[1] << " " << c[2] << "\n";
}
```

出力:

```text
13 8
```

[コンパイルして動く例](../../examples/convolution/gcd_lcm_convolution_b.cpp)。

## 計算量

長さN=max(|a|,|b|)でO(N log log(N+2))時間（素数の篩を含む）、O(N)領域。係数型の演算費用を掛けます。

## 使用する問題・検証範囲

[Gcd Convolution](https://judge.yosupo.jp/problem/gcd_convolution) / [Lcm Convolution](https://judge.yosupo.jp/problem/lcm_convolution)。

5要素の例でgcd/lcmの全添字対と比較します。長さ違い・整数の極値・100万の上限などは3.14の`python3 verify/run_number_theory_convolution.py`で検証しています。 `python3 verify/run_b_16_20.py` / `--sanitize`。使用例とこのusageの一致、単独・重複include、debug/releaseを確認します。オンライン提出・AC、全ジャッジ最大制約での時間内完了は未確認です。

`python3 verify/run_convolution.py`でも、[素朴な別実装との乱択比較](../../verify/convolution/random_test.cpp)を debug/release・ASan/UBSan で実行します。

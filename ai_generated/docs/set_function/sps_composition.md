---
title: SPSの合成
documentation_of: //set_function/sps_composition.hpp
---

# SPSの合成

有限の1変数多項式を集合冪級数へ代入します。

[カテゴリ索引](README.md) / [3.16〜3.20 B項目の一覧](../b_16_20/README.md) / [操作できる図解](../../visualizations/set_function/index.html#sps_composition) / [一次資料と設計判断](../b_16_20/references.md)

## API・使用条件

`sps_compose<Mod>(outer, inner)` → Σ_k outer[k]·inner^k（inner^k は部分集合畳み込みでの k 乗）。outer は昇冪の係数で、空なら 0 の表を返します。

inner の長さは N = 2^n（正の 2 冪）で、違えば invalid_argument。inner[∅] ≠ 0 でも使えます。Mod は素数です（合成数はコンパイルエラー）。入力は法で正規化します。

inner = c + N（c = inner[∅]）と分けると N^(n+1) = 0 なので、outer(c + y) を y^(n+1) 未満まで求めて（除算なし）、N に Horner 法で代入します。outer の高い次数の係数もすべて使います。小さい素数の法でも、有限多項式の合成として正しい値です。

## usage

```cpp
#include <iostream>
#include <vector>
#include "../../set_function/sps_composition.hpp"

int main() {
    auto c = cp::sps_compose(std::vector<int>{1, 2, 1}, std::vector<int>{0, 1, 1, 0});
    std::cout << c[0] << " " << c[3] << "\n";
}
```

出力:

```text
1 2
```

[コンパイルして動く例](../../examples/set_function/sps_composition_b.cpp)。

## 計算量

外側長d、集合の変数数nとしてO(dn+n³2^n)時間、O(n2^n+d)の保守的領域上界。

## 使用する問題・検証範囲

[Polynomial Composite Set Power Series](https://judge.yosupo.jp/problem/polynomial_composite_set_power_series)。

部分集合積を繰り返す独立な多項式評価、非零定数項、小標数を比較。 `python3 verify/run_b_16_20.py` / `--sanitize`。`python3 verify/run_set_function.py`（`--sanitize` 対応）でも、[素朴な別実装との乱択比較](../../verify/set_function/random_test.cpp)（法2・3・5・7・17・97・998244353・10^9+7、例外の種類も）を debug/release で実行します。使用例とこのusageの一致、単独・重複include、debug/releaseを確認します。オンライン提出・AC、全ジャッジ最大制約での時間内完了は未確認です。

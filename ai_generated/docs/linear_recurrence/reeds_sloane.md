---
title: Reeds–Sloane（Q-37）
documentation_of: //linear_recurrence/reeds_sloane.hpp
---

# Reeds–Sloane（Q-37）

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../linear_recurrence/reeds_sloane.hpp) / [操作できる図解](../../visualizations/linear_recurrence/index.html#reeds_sloane)

## API・使用条件

`reeds_sloane(samples,modulus)` → 観測を満たす最短の係数 c（s[i] = Σ c[j]·s[i−1−j]、i ≥ c.size()）。各係数は [0, modulus) です。

modulus は実行時の int で、1〜2×10^9（合成数・素数冪も可）。範囲外は `invalid_argument`。法 1 か空の観測なら空を返します。末尾の 0 の係数も、漸化式の長さとして必要なら残します。有限の観測に合う最短の式で、将来の項は保証しません。法が素数なら [berlekamp_massey](berlekamp_massey.md) と同じ長さです。

C++17、namespace `cp`。テンプレートではなく、法は実行時の引数です。NTT を使いません。

## 原理・計算量

法を試し割りで素因数分解し、各素数冪 p^e で、不一致量を p の冪（付値）と単元に分けながら組 (a(x), b(x)) を e 本並べて更新します（原論文 Section IV）。各成分の最短の式を中国剰余定理で合成し、長さは各成分の最大です。

O(N²·Σe + √modulus) 時間、O(N·Σe) 領域（N は観測の数、Σe は素因数の指数の和）。

## 使用例

[コンパイルして動かすソース](../../examples/linear_recurrence/reeds_sloane.cpp)。

```cpp
#include "linear_recurrence/reeds_sloane.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() { print(cp::reeds_sloane({1, 1, 2, 3, 5, 8, 4, 3}, 9)); }
```

出力:

```text
1 1
```

## 使用する問題・検証範囲

合成数法での漸化式推定、shift-register synthesis。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。`python3 verify/run_linear_recurrence.py`でも、[素朴な別実装との乱択比較](../../verify/linear_recurrence/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類。体の演算だけの関数は法2・3・5・7でも）を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/linear_recurrence/index.html#reeds_sloane)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。

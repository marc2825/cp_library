---
title: 有限体上の多項式因数分解（Q-03）
documentation_of: //fps/polynomial_factorization.hpp
---

# 有限体上の多項式因数分解（Q-03）

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../fps/polynomial_factorization.hpp) / [操作できる図解](../../visualizations/fps/index.html#polynomial_factorization)

## API・使用条件

polynomial_square_free_factorization、polynomial_distinct_degree_factorization、`polynomial_factorization<Mod>(f,seed=0)`。最終結果はleading_coefficientと{polynomial,multiplicity}列。

素数Mod。ゼロ多項式はdomain_error。定数は因子なし。DDF入口はmonicかつsquare-freeが必要（違反と零多項式は`invalid_argument`）。最終因子は次数・係数の辞書順。seedで再現可能なLas Vegas法。

C++17、namespace `cp`。テンプレート引数は `Mod`（既定998244353、2〜2×10^9の素数）だけです。NTTを使わないのでfps_max_sizeの上限はなく、小さい標数でも動きます。因子はmonicで、係数は[0,Mod)です。

例外は上の2種類（零多項式の`domain_error`、DDFの入力違反の`invalid_argument`）だけです。

## 原理・計算量

微分とのGCDで重複を分け、微分0ならp乗根へ再帰。Frobeniusで次数別分解し、奇標数は二次指標、標数2はtraceで分割する。

素朴除算で剰余積はO(D²)。DDFはO(D³ log Mod)の保守的上限、EDFは乱択試行に依存し決定的時間上限なし。領域O(D²)以下。

## 使用例

[コンパイルして動かすソース](../../examples/fps/polynomial_factorization.cpp)。

```cpp
#include "fps/polynomial_factorization.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() {
    auto f = cp::polynomial_factorization<3>({2, 1, 0, 1, 2});
    std::cout << f.leading_coefficient << "\n";
    for (const auto &part : f.factors) {
        print(part.polynomial);
        std::cout << part.multiplicity << "\n";
    }
}
```

出力:

```text
2
2 1
4
```

## 使用する問題・検証範囲

有限体多項式の既約因子、誤り訂正符号の代数計算。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。`python3 verify/run_fps.py`でも、[素朴な別実装との乱択比較](../../verify/fps/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類）を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/fps/index.html#polynomial_factorization)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。

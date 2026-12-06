---
title: Subset Convolution
documentation_of: //set_function/subset_convolution.hpp
---

# Subset Convolution

[カテゴリ索引](README.md) / [図解](../../visualizations/set_function/index.html#subset_convolution) / [実装](../../set_function/subset_convolution.hpp) / [一次資料・設計判断](../advanced/references.md)

## usage

```cpp
#include <iostream>
#include "set_function/subset_convolution.hpp"
int main() {
    auto c = cp::subset_convolution(std::vector<long long>{1, 2, 3, 4}, std::vector<long long>{5, 6, 7, 8});
    for (auto x : c) std::cout << x << ' ';
    std::cout << '\n';
}
```

出力:

```text
5 16 22 60
```

[実行できる使用例](../../examples/set_function/subset_convolution.cpp)。C++17、namespace cp。ライブラリルートをincludeパスに追加してください。

## API・使用条件

`subset_convolution<T>(const vector<T>& a, const vector<T>& b) -> vector<T>`。h[S] = Σ_(T⊆S) a[T]·b[S∖T]（互いに素な T と S∖T の積の和）。a と b は同じ長さ 2^k（正の 2 冪）。a の長さが 2 冪でなければ、次に b の長さが a と違えば invalid_argument。入力は書き換えません。

係数は T(0)・+=・-=・* を持つ可換環です（bool は不可）。除算を使わないので、合成数の法の型（法 12 など）でも使えます。素数の法の int 配列なら [subset_convolution_mod](fast_subset_convolution.md) が使えます。

標準整数は途中の加減乗算を検査し、超えれば overflow_error です。要素数ごとの層のゼータ変換で値が大きくなるので、最終結果が収まっても拒否することがあります（例：M = LLONG_MAX、a = {0, M, M, 0}、b = {1, 0, 0, 0}。答えは a ですが、層のゼータで M + M を作ります）。符号なし整数も使えます（0 以上の入力なら、メビウス変換の途中も負になりません）。

## 計算量・原理

O(k² 2^k)時間、O(k 2^k)領域。k=0（長さ1）も可。

要素数rank別にゼータ変換し、rank方向に畳み込み、メビウス変換して|S|のrankだけを取り出します。|T|+|U|=|S|の条件により、T∪U=Sの組の重複部分を除外できます。OR畳み込みとは異なります。

## 使用する問題・検証

[Library Checker Subset Convolution](https://judge.yosupo.jp/problem/subset_convolution)。

`python3 verify/run_set_function.py`（`--sanitize` 対応）の[乱択比較](../../verify/set_function/random_test.cpp)で、定義どおりの和（long long・unsigned long long・法 12 の型）と比べ、長さの誤りと途中の超過の例外も確かめます。`python3 verify/run_advanced.py` でも、ジャッジ形式のラッパと素朴解を比べます。オンライン提出のACは未確認です。

図解は C++ と同じ手順・同じ例外の条件で小さい入力を追います。図で省いていることは、図解の「図で省略していること」に書いています。

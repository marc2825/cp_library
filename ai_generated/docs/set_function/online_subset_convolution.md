---
title: オンライン集合関数畳み込み（Q-41）
documentation_of: //set_function/online_subset_convolution.hpp
---

# オンライン集合関数畳み込み（Q-41）

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../set_function/online_subset_convolution.hpp) / [操作できる図解](../../visualizations/set_function/index.html#online_subset_convolution)

## API・使用条件

`OnlineSubsetConvolution<Mod>(bits)` を作り、mask = 0, 1, 2, … の順に `push(a[mask], b[mask])` を呼ぶと、h[mask] = Σ_(T⊆mask) a[T]·b[mask∖T] を返します。いま push した a[mask]・b[mask] もその場で使います（mask ≠ ∅ なら、h[mask] は a[mask]·b[∅] + a[∅]·b[mask] を含みます）。次に渡す値は、それまでに返した値から決めてかまいません。`size()` は push した個数、`max_size()` は 2^bits です。

bits ≤ 24 で、25 以上はコンストラクタが length_error。2^bits 個を push した後の push は length_error で、状態は変わりません。Mod は素数です（合成数はコンパイルエラー）。コピーはできず、move はできます。

C++17、namespace `cp`。既定は `Mod=998244353`。入力は法で正規化します。

## 原理・計算量

最上位のビットで前半（そのビットを含まない mask）と後半に分けます。前半は半分の大きさの同じ問題です。後半の mask では、h は「a の前半 × b の後半」と「a の後半 × b の前半」の和です（後半どうしは互いに素になりません）。前半を入れ終えた時点で a・b の前半は決まっているので、どちらも「片方が固定の online 畳み込み」になります。これも同じ分け方で再帰し、固定側の後半と入力の前半の積は、前半を入れ終えたときに部分集合畳み込みでまとめて求めます。

2^b 個すべての push で O(b³2^b) 時間、作業領域 O(b2^b)。前半がそろった push では部分集合畳み込みを 1 回行うので、1 回の push の最悪は O(b²2^b) です。

## 使用例

[コンパイルして動かすソース](../../examples/set_function/online_subset_convolution.cpp)。

```cpp
#include "set_function/online_subset_convolution.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() {
    cp::OnlineSubsetConvolution<> online(2);
    std::vector<int> out;
    for (int i = 0; i < 4; ++i)
        out.push_back(online.push(i + 1, 1));
    print(out);
}
```

出力:

```text
1 3 4 10
```

## 使用する問題・検証範囲

逐次的な集合DP、入力が直前の答えに依存する問題。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。`python3 verify/run_set_function.py`（`--sanitize` 対応）でも、[素朴な別実装との乱択比較](../../verify/set_function/random_test.cpp)（法2・3・5・7・17・97・998244353・10^9+7。前の答えから次の入力を決める場合も、例外の種類も）を debug/release で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。図解は C++ と同じ手順・同じ例外の条件で小さい入力を追います。図で省いていることは、図解の「図で省略していること」に書いています。

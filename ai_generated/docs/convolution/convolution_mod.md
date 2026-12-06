---
title: 任意mod畳み込み
documentation_of: //convolution/convolution_mod.hpp
---

# 任意mod畳み込み

3つのNTT素数とCRTで、1〜2×10^9の任意の法の畳み込みを求めます。

[カテゴリ索引](README.md) / [図解](../../visualizations/convolution/index.html#convolution_mod) / [実装](../../convolution/convolution_mod.hpp) / [一次資料・設計判断](../advanced/references.md)

## usage

```cpp
#include <iostream>
#include "convolution/convolution_mod.hpp"
int main() {
    auto c = cp::convolution_mod(std::vector<int>{-1, 2}, std::vector<int>{3, 4}, 1000000007);
    for (int x : c) std::cout << x << ' ';
    std::cout << '\n';
}
```

出力:

```text
1000000004 2 8
```

[実行できる使用例](../../examples/convolution/convolution_mod.cpp)。C++17、namespace cp。ライブラリルートをincludeパスに追加してください。

## API・使用条件

`convolution_mod(const vector<T>& a, const vector<U>& b, int modulus) -> vector<int>`。法は1..2×10^9、合成数・法1可。不正法はinvalid_argument。bool以外の64bit以下の標準整数型、異種型・負数・UINT64_MAX可。係数は先に目的の法で正規化。片方が空なら空、非空の結果はn+m−1個、末尾0も保持。結果長は2^24以下、超過length_error。

## 計算量・原理

パディング長Nで3回のNTT畳み込み、O(N log N)時間・O(N)領域。

167772161,469762049,1224736769で畳み込み、混合基数CRTの桁を目的の法へ復元します。3素数の積は約9.65×10^25。正規化後の1係数はmin(n,m)(mod−1)² < 3.36×10^25（結果長2^24以下）なのでCRTで一意に復元できます。整数全体が64bitを超えても、2桁目までの値と各積はlong long内です。NTT素数だけでなく目的の法に対する剰余を最後に計算します。

## 使用する問題・検証

[Convolution (Mod 1,000,000,007)](https://judge.yosupo.jp/problem/convolution_mod_1000000007)。

[追加分の検証入口](../../verify/run_advanced.py)の`algebra_test.cpp`で、法1・2・6・998244353・10^9+7・2×10^9と長さ70未満の300組を素朴な二重和と比較し、UINT64_MAXと負数の混在、長さ65,537同士で係数が64ビットを超えるCRT、法0の拒否を確認します。オンライン提出のACは未確認です。

`python3 verify/run_convolution.py`でも、[素朴な別実装との乱択比較](../../verify/convolution/random_test.cpp)を debug/release・ASan/UBSan で実行します。

[図解](../../visualizations/convolution/index.html#convolution_mod)は C++ と同じ値・同じ例外の条件で動きます。図で省略していること（3 回の畳み込みの値を定義どおりの和で求める）は、図解の「図で省略していること」に書いています。

---
documentation_of: //convolution/ntt_doubling.hpp
---

# NTT Doubling（Q-07）

長さnのNTTの結果から、0埋めした長さ2nのNTTの結果を求めます。

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../convolution/ntt_doubling.hpp) / [操作できる図解](../../visualizations/convolution/index.html#ntt_doubling)

## API・使用条件

`ntt_doubling<Mod,Root>(vector<int>& transformed)`。

既存nttと同じ自然順。空は空。非空は2冪で、2倍長がNTT容量内。元係数を0埋めしたDFTを返す。

C++17・`namespace cp`。既定は`Mod=998244353, Root=3`。非2冪はinvalid_argument、2nがNTT容量を超えるとlength_errorで、どちらも配列を変えずに投げます。値は[0,Mod)へ正規化します。

## 原理・計算量

偶数周波数は既知の変換値、奇数周波数だけ逆変換・twist・再変換で補う。

O(n log n)時間・O(n)領域。

## 使用例

[コンパイルして動かすソース](../../examples/convolution/ntt_doubling.cpp)。

```cpp
#include "convolution/ntt_doubling.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() {
    std::vector<int> a{1, 2};
    cp::ntt<17, 3>(a);
    cp::ntt_doubling<17, 3>(a);
    print(a);
}
```

出力:

```text
3 10 16 9
```

## 使用する問題・検証範囲

FPSのNewton法（inv・exp・log）で、長さnの変換値を長さ2nへ延ばす処理。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。

`python3 verify/run_convolution.py`でも、[素朴な別実装との乱択比較](../../verify/convolution/random_test.cpp)を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/convolution/index.html#ntt_doubling)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。

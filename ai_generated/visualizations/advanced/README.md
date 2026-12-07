# 高度なアルゴリズムのインタラクティブ解説

[開く](index.html) / [実装と検証一覧](../../docs/advanced/README.md) / [全図解](../index.html)

> 区間クエリの 1 件（[beats](../range_query/index.html#beats)）は、新しい UI の[区間クエリの図解](../range_query/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移動先の「図で省略していること」が最新です。
>
> Union-Find の 2 件（[rollback](../union_find/index.html#rollback)・[connectivity → offline_dynamic_connectivity](../union_find/index.html#offline_dynamic_connectivity)）は、新しい UI の[Union-Find の図解](../union_find/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します（名前の変わったモードは新しい名前へ）。下の記述のうちこれらのモードの部分は、移す前の記録です。
>
> 静的クエリの 1 件（[wavelet](../static_query/index.html#wavelet)）は、新しい UI の[静的クエリの図解](../static_query/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。

> 平衡二分探索木・永続データ構造の 3 件（[persistent → persistent_segment_tree](../ordered_structure/index.html#persistent_segment_tree)・[persistent-kth → persistent_order_statistics](../ordered_structure/index.html#persistent_order_statistics)・[treap → implicit_treap](../ordered_structure/index.html#implicit_treap)）は、新しい UI の[平衡二分探索木・永続データ構造の図解](../ordered_structure/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します（名前の変わったモードは新しい名前へ）。下の記述のうちこれらのモードの部分は、移す前の記録です。
>
> オフラインクエリ・二次元データ構造の 1 件（[mo → mo_with_updates](../offline_query/index.html#mo_with_updates)）は、新しい UI の[オフラインクエリ・二次元データ構造の図解](../offline_query/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します（名前の変わったモードは新しい名前へ）。下の記述のうちこれらのモードの部分は、移す前の記録です。

> 木の 3 件（[virtual → virtual_tree](../tree/index.html#virtual_tree)・[sack → dsu_on_tree](../tree/index.html#dsu_on_tree)・[lct → link_cut_tree](../tree/index.html#link_cut_tree)）は、新しい UI の[木の図解](../tree/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します（名前の変わったモードは新しい名前へ）。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> 動的計画法・DP最適化の 4 件（[lichao → li_chao_tree](../dp_optimization/index.html#li_chao_tree)・[monotone → monotone_minima](../dp_optimization/index.html#monotone_minima)・[smawk](../dp_optimization/index.html#smawk)・[minplus → min_plus_convolution](../dp_optimization/index.html#min_plus_convolution)）は、新しい UI の[動的計画法・DP最適化の図解](../dp_optimization/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します（名前の変わったモードは新しい名前へ）。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> 高度な数論の 2 件（[primality](../number_theory_convolution/index.html#primality)・[rho](../number_theory_convolution/index.html#rho)）は、新しい UI の[高度な数論の図解](../number_theory_convolution/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> 畳み込みの 1 件（[crt → convolution_mod](../convolution/index.html#convolution_mod)）は、新しい UI の[畳み込みの図解](../convolution/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します（名前の変わったモードは新しい名前へ）。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> 集合関数の 1 件（[subset → subset_convolution](../set_function/index.html#subset_convolution)）は、新しい UI の[集合関数の図解](../set_function/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します（新しい名前へ）。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> 文字列アルゴリズムの 2 件（[aho → aho_corasick](../string_algorithm/index.html#aho_corasick)・[eertree](../string_algorithm/index.html#eertree)）は、新しい UI の[文字列アルゴリズムの図解](../string_algorithm/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します（名前の変わったモードは新しい名前へ）。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> これでこのページの図解はすべて分野ごとのページへ移りました。[このページ](index.html)は移した先の一覧を表示します。

20モード。アルゴリズムを選び、JSON入力を変更して「入力を反映」で履歴を再構築します。最初・前後・最後・再生に対応し、各段階の候補・集約・親・履歴・rankを表と配列／グラフの図で表示します。入力変更は常に新しいバッチとして扱い、更新途中の状態から別操作を始めません。外部通信・追加パッケージは不要です。

学習のため次の範囲に簡略化しています。

- 配列16要素・木16頂点・操作40個まで。親配列は根を−1、親番号が子番号未満の森を指定。これは図の入力制限で、C++ APIの制限ではありません。
- Beatsは極値条件による分岐を実行し、表示用配列には遅延を展開。Waveletはrankを配列走査で求め、C++のbit辞書は再現しません。
- 永続木はコピーしたノードIDと共有参照を表示。区間k番目はprefix頻度差とbitごとの絞り込みを表示します。
- Treapは論理列のsplit／mergeと反転を表示し、乱数優先度の木を描きません。Link-Cutは表現する森と露出したパスを示し、補助splay木の回転を再現しません。
- 動的連結性は時間セグメント木とRollback DSUを実行。MoはL/Rブロックと時間で整列しますが、C++の交互方向ソートによる移動回数の改善は省略。
- Virtual Treeは隣接LCAと祖先スタック、DSU on Treeは重い子の保持と軽い子の再追加を実行。小さい図のDFSには再帰を使います。
- Li Chaoは全直線の挿入を実行。C++の線分追加は個別説明と検証プログラムを参照。
- Monotone Minima／SMAWKの行列は `(r−c)²+offset[c]` に限定し、Monge性を保証。Min-Plusはbが凸か検査します。
- Miller–RabinはBigIntで同じ7基底を実行。Rhoは10^9以下の1回の因数分割をFloydの2速度で表示し、C++のBrent・バッチGCDとは異なります。再試行上限に達すれば未発見と表示。分割した因数が素数とは限りません。
- Subset Convolutionはrank別ゼータ・rank積・メビウスを実行。係数の絶対値は1000以下に制限しNumberで正確に保持。CRTはBigInt、剰余の生成は直接積で行いNTTは再現しません。
- ACとEertreeはJavaScriptの文字単位です。C++のAPIはunsigned byteなので、非ASCII文字の位置・ノード数は一致しない場合があります。ACの図の報告はfailure鎖をたどり、C++の出力link最適化は省略。

モデルはNode.jsでも動きます。

```sh
node verify/visualizations/advanced_model_test.js
node verify/visualizations/advanced_browser_test.mjs --browser /path/to/chromium
```

モデルの最終値は全submask列挙・直接文字列比較・BFS・素朴配列・試し割り・二重ループと照合します。C++側の検証は `python3 verify/run_advanced.py` です。

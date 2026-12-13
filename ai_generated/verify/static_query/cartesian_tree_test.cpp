// CartesianTree を区間ごとの再帰的な定義（素朴解）と比較する。
#include <algorithm>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <random>
#include <stdexcept>
#include <vector>
#include "static_query/cartesian_tree.hpp"
#include "data_structure/cartesian_tree.hpp"

// NDEBUG でも確認するため assert ではなく CHECK を使う。
#define CHECK(cond) do { if (!(cond)) { std::cerr << "check failed: " #cond " (line " << __LINE__ << ")\n"; std::exit(1); } } while (0)

namespace {
std::mt19937 rng(20261214);

struct Expected { int root; std::vector<int> parent, left, right; };

// [l,r) の根は優先度が最も高い要素。同順位なら tie break で最左か最右。
template <class Compare>
int build(const std::vector<int>& a, int l, int r, int p, bool rightmost, Compare compare, Expected& e) {
    if (l >= r) return -1;
    int best = l;
    for (int i = l + 1; i < r; ++i) {
        if (compare(a[i], a[best])) best = i;
        else if (rightmost && !compare(a[best], a[i])) best = i;
    }
    e.parent[best] = p;
    e.left[best] = build(a, l, best, best, rightmost, compare, e);
    e.right[best] = build(a, best + 1, r, best, rightmost, compare, e);
    return best;
}

template <class Compare>
Expected brute(const std::vector<int>& a, bool rightmost, Compare compare) {
    int n = static_cast<int>(a.size());
    Expected e{-1, std::vector<int>(n, -1), std::vector<int>(n, -1), std::vector<int>(n, -1)};
    e.root = build(a, 0, n, -1, rightmost, compare, e);
    return e;
}

template <class Tree>
void check(const Tree& t, const Expected& e) {
    CHECK(t.root == e.root && t.parent == e.parent && t.left == e.left && t.right == e.right);
    CHECK(t.size() == static_cast<int>(e.parent.size()) && t.empty() == e.parent.empty());
    for (int v = 0; v < t.size(); ++v) CHECK(t.parent_or_self(v) == (e.parent[v] == -1 ? v : e.parent[v]));
}

// 状態を持つ比較器（呼び出し回数を数える）。
struct CountingLess {
    long long* calls;
    bool operator()(int a, int b) const { ++*calls; return a < b; }
};
} // namespace

int main() {
    using cp::CartesianTreeTieBreak;
    int cases = 0;
    for (int round = 0; round < 3000; ++round) {
        int n = static_cast<int>(rng() % 13), span = 1 + static_cast<int>(rng() % 5);
        std::vector<int> a(n);
        for (int& x : a) x = static_cast<int>(rng() % span); // 同じ値を多く含める
        for (bool rightmost : {false, true}) {
            auto tie = rightmost ? CartesianTreeTieBreak::rightmost : CartesianTreeTieBreak::leftmost;
            check(cp::CartesianTree<int>(a, tie), brute(a, rightmost, std::less<int>()));
            check(cp::MaxCartesianTree<int>(a, tie), brute(a, rightmost, std::greater<int>()));
            long long calls = 0;
            cp::CartesianTree<int, CountingLess> counted(a, CountingLess{&calls}, tie);
            check(counted, brute(a, rightmost, std::less<int>()));
            CHECK(calls <= 4LL * n); // 比較は O(N) 回
            cases += 3;
        }
    }
    // 空列・1 要素・tie break の取得
    cp::CartesianTree<int> empty(std::vector<int>{});
    CHECK(empty.root == -1 && empty.empty() && empty.size() == 0);
    cp::CartesianTree<int> one(std::vector<int>{7}, CartesianTreeTieBreak::rightmost);
    CHECK(one.root == 0 && one.parent_or_self(0) == 0 && one.tie_break() == CartesianTreeTieBreak::rightmost);
    // 自分の配列を入力にして再構築しても壊れない（T == int の退避）
    cp::CartesianTree<int> self(std::vector<int>{3, 1, 2});
    std::vector<int> parent_before = self.parent;
    self.build(self.parent);
    check(self, brute(parent_before, false, std::less<int>()));
    // 単調な長い列（深さ N の木）でも再帰しない
    std::vector<int> increasing(200000);
    for (int i = 0; i < 200000; ++i) increasing[i] = i;
    cp::CartesianTree<int> chain(increasing);
    CHECK(chain.root == 0 && chain.parent[199999] == 199998 && chain.left[199999] == -1);
    // 旧パスの互換名（グローバル名前空間）
    ::CartesianTree<int> legacy(std::vector<int>{2, 0, 1});
    ::MinCartesianTree<int> legacy_min(std::vector<int>{2, 0, 1});
    ::MaxCartesianTree<int> legacy_max(std::vector<int>{2, 0, 1}, ::CartesianTreeTieBreak::leftmost);
    CHECK(legacy.root == 1 && legacy_min.root == 1 && legacy_max.root == 0);
    std::cout << "cartesian tree: " << cases << " random trees matched the recursive definition; empty/self-input/200000-chain/legacy names passed\n";
}

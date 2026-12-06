// set_function/ の拡張 11 件（列挙・SOS・4 変換の基本 7 件以外）を、素朴な別実装と乱択で比べる。
// ・素数の法が要る API（subset_convolution_mod・sps_*・sps_compose・set_partition_sum・sps_power_projection・
//   OnlineSubsetConvolution）は法 2・3・5・7・17・97・998244353・10^9+7 で比べる。
// ・加算と乗算だけの API（intersection_size_convolution・set_partition_by_blocks）は合成数の法と法 1 でも比べる。
// ・型を選べる API（fwht・bitwise_*_convolution・ranked_zeta/mobius・subset_convolution）は long long・
//   unsigned long long・素数体の型・合成数の法の型で比べ、途中の超過（overflow_error）と整数の逆 FWHT の
//   割り切れ（domain_error）が起きる入力も、定義から求めた条件と照らす。
// ・長さ・形の誤り（invalid_argument）、f[∅] の条件（domain_error）、容量（length_error）の種類と、
//   例外のときに入力を書き換えないことを確かめる。
// verify/run_set_function.py が debug/release（と --sanitize）で実行する。
#include <climits>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include "set_function/all.hpp"

namespace {
using ll = long long;
using ull = unsigned long long;
using V = std::vector<int>;
using VV = std::vector<V>;
using L = std::vector<ll>;
using LL = std::vector<L>;
std::mt19937_64 rng(319);
std::size_t checks = 0;

void check(bool ok, const std::string& what) {
    ++checks;
    if (!ok) {
        std::cerr << "FAILED: " << what << "\n";
        std::exit(1);
    }
}
// 例外の種類を文字で返す（"" は例外なし）
template <class F> std::string thrown(F&& f) {
    try {
        f();
    } catch (const std::invalid_argument&) {
        return "invalid_argument";
    } catch (const std::domain_error&) {
        return "domain_error";
    } catch (const std::length_error&) {
        return "length_error";
    } catch (const std::overflow_error&) {
        return "overflow_error";
    } catch (const std::exception& e) {
        return std::string("other: ") + e.what();
    }
    return "";
}
ll uniform(ll lo, ll hi) { return std::uniform_int_distribution<ll>(lo, hi)(rng); }
int any_int() {
    static const int edge[] = {INT_MIN, INT_MAX, -1, 0, 1, 998244353, -998244353, 1000000007};
    return uniform(0, 3) ? int(uniform(INT_MIN, INT_MAX)) : edge[uniform(0, 7)];
}
// 小さい値・0・法の境目を多めに混ぜる
int small() { return uniform(0, 3) ? int(uniform(-3, 3)) : any_int(); }
V smalls(std::size_t n) {
    V a(n);
    for (auto& x : a) x = small();
    return a;
}
int popcount(std::size_t x) { return __builtin_popcountll(x); }
std::string show(const V& a) {
    std::string s = "[";
    for (std::size_t i = 0; i < a.size(); ++i) s += (i ? " " : "") + std::to_string(a[i]);
    return s + "]";
}
template <class T> std::vector<T> cast(const L& a) { return std::vector<T>(a.begin(), a.end()); }

// ---- 素朴な Z/pZ（p は実行時の値、1 も可）--------------------------------------------------------------
struct Ring {
    ll p;
    ll norm(ll x) const { x %= p; return x < 0 ? x + p : x; }
    ll mul(ll a, ll b) const { return a * b % p; }  // a, b < 2^31
    ll inv(ll a) const {  // p は素数
        ll r = 1 % p, e = p - 2;
        for (a = norm(a); e; e >>= 1, a = mul(a, a))
            if (e & 1) r = mul(r, a);
        return r;
    }
    L norms(const V& a) const {
        L r(a.size());
        for (std::size_t i = 0; i < a.size(); ++i) r[i] = norm(a[i]);
        return r;
    }
    // 定義どおりの部分集合畳み込み h[S] = Σ_{T⊆S} a[T] b[S\T]（O(3^n)）
    L conv(const L& a, const L& b) const {
        L h(a.size());
        for (std::size_t s = 0; s < a.size(); ++s)
            for (std::size_t t = s;; t = (t - 1) & s) {
                h[s] = norm(h[s] + mul(a[t], b[s ^ t]));
                if (!t) break;
            }
        return h;
    }
    L unit(std::size_t n) const {
        L u(n);
        u[0] = norm(1);
        return u;
    }
    // inv：g[∅] = 1/f[∅]、g[S] = −(1/f[∅]) Σ_{∅≠T⊆S} f[T] g[S\T]
    L inverse(const L& f) const {
        L g(f.size());
        const ll i0 = inv(f[0]);
        g[0] = i0;
        for (std::size_t s = 1; s < f.size(); ++s) {
            ll sum = 0;
            for (std::size_t t = s; t; t = (t - 1) & s) sum = norm(sum + mul(f[t], g[s ^ t]));
            g[s] = norm(-mul(i0, sum));
        }
        return g;
    }
    // exp（f[∅] = 0）：S の最小要素を含むブロック T を選ぶ。e[S] = Σ_{T∋min S} f[T] e[S\T]
    L exp(const L& f) const {
        L e(f.size());
        e[0] = norm(1);
        for (std::size_t s = 1; s < f.size(); ++s) {
            const auto low = s & (~s + 1), rest = s ^ low;
            for (std::size_t u = rest;; u = (u - 1) & rest) {
                e[s] = norm(e[s] + mul(f[u | low], e[rest ^ u]));
                if (!u) break;
            }
        }
        return e;
    }
    // log（f[∅] = 1）：exp の式 f[S] = Σ_{T∋min S} l[T] f[S\T] を l[S] について解く
    L log(const L& f) const {
        L l(f.size());
        for (std::size_t s = 1; s < f.size(); ++s) {
            const auto low = s & (~s + 1), rest = s ^ low;
            ll sum = 0;
            for (std::size_t u = rest; u; u = (u - 1) & rest) sum = norm(sum + mul(l[(rest ^ u) | low], f[u]));
            l[s] = norm(f[s] - sum);
        }
        return l;
    }
    // 集合分割：ブロック数ごとに重みの積を足す（最小要素を含むブロックを選ぶ）
    LL partitions(const L& w) const {
        std::size_t bits = 0;
        while ((std::size_t(1) << bits) < w.size()) ++bits;
        LL b(bits + 1, L(w.size()));
        b[0][0] = norm(1);
        for (std::size_t k = 1; k <= bits; ++k)
            for (std::size_t s = 1; s < w.size(); ++s) {
                const auto low = s & (~s + 1), rest = s ^ low;
                for (std::size_t u = rest;; u = (u - 1) & rest) {
                    b[k][s] = norm(b[k][s] + mul(w[u | low], b[k - 1][rest ^ u]));
                    if (!u) break;
                }
            }
        return b;
    }
    // 交差の大きさ別：A ∪ B = S、|A ∩ B| = k の組をすべて足す
    LL intersection(const L& f, const L& g) const {
        std::size_t bits = 0;
        while ((std::size_t(1) << bits) < f.size()) ++bits;
        LL r(bits + 1, L(f.size()));
        for (std::size_t a = 0; a < f.size(); ++a)
            for (std::size_t b = 0; b < f.size(); ++b) {
                auto& x = r[popcount(a & b)][a | b];
                x = norm(x + mul(f[a], g[b]));
            }
        return r;
    }
};
bool same(const V& got, const L& want) {
    if (got.size() != want.size()) return false;
    for (std::size_t i = 0; i < got.size(); ++i)
        if (ll(got[i]) != want[i]) return false;
    return true;
}
bool same(const VV& got, const LL& want) {
    if (got.size() != want.size()) return false;
    for (std::size_t i = 0; i < got.size(); ++i)
        if (!same(got[i], want[i])) return false;
    return true;
}
// 2 冪でない長さ（0 を含む）
std::size_t bad_size() {
    static const std::size_t sizes[] = {0, 3, 5, 6, 7, 12};
    return sizes[uniform(0, 5)];
}

// ---- 素数の法が要る API ---------------------------------------------------------------------------
template <int Mod> void prime_apis(int trials) {
    const Ring R{Mod};
    const std::string tag = " mod " + std::to_string(Mod);
    for (int trial = 0; trial < trials; ++trial) {
        const int bits = int(uniform(0, 5));
        const std::size_t n = std::size_t(1) << bits;
        const V a = smalls(n), b = smalls(n);
        const L x = R.norms(a), y = R.norms(b);
        // subset_convolution_mod
        check(same(cp::subset_convolution_mod<Mod>(a, b), R.conv(x, y)), "subset_convolution_mod" + tag + show(a) + show(b));
        // sps_inv / exp / log：f[∅] を条件に合わせたものと、わざと外したもの
        V f = a;
        if (!R.norm(f[0])) f[0] = 1;
        check(same(cp::sps_inv<Mod>(f), R.inverse(R.norms(f))), "sps_inv" + tag + show(f));
        {
            const ll zero = uniform(-2, 2) * ll(Mod);  // 法の倍数（int に収まらなければ 0）
            f[0] = zero < INT_MIN || zero > INT_MAX ? 0 : int(zero);
        }
        check(same(cp::sps_exp<Mod>(f), R.exp(R.norms(f))), "sps_exp" + tag + show(f));
        f[0] = 1 + (Mod < 1000 ? Mod * int(uniform(-3, 3)) : 0);
        check(same(cp::sps_log<Mod>(f), R.log(R.norms(f))), "sps_log" + tag + show(f));
        // exp と log は互いに逆
        {
            V e = a;
            e[0] = 0;
            check(same(cp::sps_log<Mod>(cp::sps_exp<Mod>(e)), R.norms(e)), "log(exp)" + tag + show(e));
        }
        // 条件を外すと domain_error（長さの検査が先）
        {
            V g = a;
            g[0] = 0;
            check(thrown([&] { cp::sps_inv<Mod>(g); }) == "domain_error", "sps_inv f0=0" + tag);
            g[0] = 1 % Mod ? 1 : 2;
            check(thrown([&] { cp::sps_exp<Mod>(g); }) == "domain_error", "sps_exp f0!=0" + tag);
            g[0] = Mod == 2 ? 0 : 2;
            check(thrown([&] { cp::sps_log<Mod>(g); }) == "domain_error", "sps_log f0!=1" + tag);
            V h(bad_size(), 0);
            check(thrown([&] { cp::sps_inv<Mod>(h); }) == "invalid_argument", "sps_inv size" + tag);
            check(thrown([&] { cp::sps_exp<Mod>(V(h.size(), 1)); }) == "invalid_argument", "sps_exp size" + tag);
            check(thrown([&] { cp::sps_log<Mod>(h); }) == "invalid_argument", "sps_log size" + tag);
        }
        // sps_compose：Σ outer[k] inner^k（inner[∅] ≠ 0 も、outer が空も）
        {
            const V outer = smalls(std::size_t(uniform(0, 7)));
            L want(n), power = R.unit(n);
            for (std::size_t k = 0; k < outer.size(); ++k) {
                for (std::size_t s = 0; s < n; ++s) want[s] = R.norm(want[s] + R.mul(R.norm(outer[k]), power[s]));
                power = R.conv(power, y);
            }
            check(same(cp::sps_compose<Mod>(outer, b), want), "sps_compose" + tag + show(outer) + show(b));
        }
        // 集合分割
        {
            const auto want = R.partitions(x);
            L sum(n);
            for (const auto& row : want)
                for (std::size_t s = 0; s < n; ++s) sum[s] = R.norm(sum[s] + row[s]);
            check(same(cp::set_partition_sum<Mod>(a), sum), "set_partition_sum" + tag + show(a));
            check(same(cp::set_partition_by_blocks<Mod>(a), want), "set_partition_by_blocks" + tag + show(a));
        }
        // sps_power_projection：Σ_S w[S] (f^k)[S]、k < count（count は b を超える値も 0 も）
        {
            const std::size_t count = std::size_t(uniform(0, bits + 4));
            L want(count), power = R.unit(n);
            for (std::size_t k = 0; k < count; ++k) {
                for (std::size_t s = 0; s < n; ++s) want[k] = R.norm(want[k] + R.mul(x[s], power[s]));
                power = R.conv(power, y);
            }
            check(same(cp::sps_power_projection<Mod>(a, b, count), want), "sps_power_projection" + tag + show(a) + show(b));
        }
        // OnlineSubsetConvolution：次の入力が前の出力に依存してもよい
        {
            cp::OnlineSubsetConvolution<Mod> online(static_cast<std::size_t>(bits));
            check(online.max_size() == n && online.size() == 0, "online size" + tag);
            V in_a(n), in_b(n), out(n);
            for (std::size_t m = 0; m < n; ++m) {
                in_a[m] = m && uniform(0, 1) ? int((ll(out[m - 1]) + small()) % Mod) : small();
                in_b[m] = m && uniform(0, 2) == 0 ? out[uniform(0, ll(m) - 1)] : small();
                out[m] = online.push(in_a[m], in_b[m]);
                check(online.size() == m + 1, "online size after push" + tag);
            }
            check(same(out, R.conv(R.norms(in_a), R.norms(in_b))), "online" + tag + show(in_a) + show(in_b));
            check(thrown([&] { online.push(1, 1); }) == "length_error" && online.size() == n, "online full" + tag);
        }
        // intersection_size_convolution（素数の法でも）
        check(same(cp::intersection_size_convolution<Mod>(a, b), R.intersection(x, y)), "intersection" + tag);
        // 長さ・形の誤り
        {
            const V bad(bad_size(), 1), half(n > 1 ? n / 2 : 2, 1);
            check(thrown([&] { cp::subset_convolution_mod<Mod>(bad, bad); }) == "invalid_argument", "conv size" + tag);
            check(thrown([&] { cp::subset_convolution_mod<Mod>(a, half); }) == "invalid_argument", "conv mismatch" + tag);
            check(thrown([&] { cp::sps_compose<Mod>(a, bad); }) == "invalid_argument", "compose size" + tag);
            check(thrown([&] { cp::set_partition_sum<Mod>(bad); }) == "invalid_argument", "partition_sum size" + tag);
            check(thrown([&] { cp::set_partition_by_blocks<Mod>(bad); }) == "invalid_argument", "by_blocks size" + tag);
            check(thrown([&] { cp::sps_power_projection<Mod>(bad, bad, 3); }) == "invalid_argument", "projection size" + tag);
            check(thrown([&] { cp::sps_power_projection<Mod>(half, a, 3); }) == "invalid_argument", "projection mismatch" + tag);
            check(thrown([&] { cp::sps_power_projection<Mod>(a, bad, 0); }) == "invalid_argument", "projection f size first" + tag);
            check(thrown([&] { cp::intersection_size_convolution<Mod>(bad, bad); }) == "invalid_argument", "intersection size" + tag);
            check(thrown([&] { cp::intersection_size_convolution<Mod>(a, half); }) == "invalid_argument", "intersection mismatch" + tag);
        }
    }
    // 容量：24 ビットまで（25 以上は length_error）。24 ビットでも push は少しなら軽い
    check(thrown([] { (void)cp::OnlineSubsetConvolution<Mod>(25); }) == "length_error", "online 25 bits" + tag);
    check(thrown([] { (void)cp::OnlineSubsetConvolution<Mod>(std::numeric_limits<std::size_t>::max()); }) == "length_error", "online huge bits" + tag);
    {
        cp::OnlineSubsetConvolution<Mod> online(24);
        check(online.max_size() == (std::size_t(1) << 24), "online 24 bits" + tag);
        V out;
        for (int i = 0; i < 4; ++i) out.push_back(online.push(i + 1, 1));
        check(same(out, R.conv(R.norms({1, 2, 3, 4}), R.norms({1, 1, 1, 1}))), "online 24 bits values" + tag);
        // move できる
        auto moved = std::move(online);
        check(moved.size() == 4 && moved.push(5, 1) == R.norm(5 + 1), "online move" + tag);
    }
}

// ---- 加算と乗算だけの API（合成数の法・法 1 も）-------------------------------------------------------
template <int Mod> void any_mod_apis(int trials) {
    const Ring R{Mod};
    const std::string tag = " mod " + std::to_string(Mod);
    for (int trial = 0; trial < trials; ++trial) {
        const int bits = int(uniform(0, 5));
        const std::size_t n = std::size_t(1) << bits;
        const V a = smalls(n), b = smalls(n);
        const L x = R.norms(a), y = R.norms(b);
        check(same(cp::intersection_size_convolution<Mod>(a, b), R.intersection(x, y)), "intersection" + tag + show(a) + show(b));
        check(same(cp::set_partition_by_blocks<Mod>(a), R.partitions(x)), "set_partition_by_blocks" + tag + show(a));
    }
}

// ---- 型を選べる API -----------------------------------------------------------------------------
// 合成数の法 12 の型（加減乗だけ。除算なし）
struct Z12 {
    int v = 0;
    Z12(ll x = 0) : v(int((x % 12 + 12) % 12)) {}
    Z12& operator+=(const Z12& o) { v = (v + o.v) % 12; return *this; }
    Z12& operator-=(const Z12& o) { v = (v - o.v + 12) % 12; return *this; }
    friend Z12 operator*(const Z12& a, const Z12& b) { return Z12(ll(a.v) * b.v); }
    friend bool operator==(const Z12& a, const Z12& b) { return a.v == b.v; }
};
using P = cp::linear_algebra_detail::PrimeField<998244353>;

L hadamard(const L& f, std::size_t processed) {  // processed のビットだけ変換した値
    L g(f.size());
    for (std::size_t s = 0; s < f.size(); ++s)
        for (std::size_t t = 0; t < f.size(); ++t)
            if (((s ^ t) & ~processed) == 0) g[s] += (popcount(s & t & processed) % 2 ? -1 : 1) * f[t];
    return g;
}
L random_small(std::size_t n, ll lo, ll hi) {
    L a(n);
    for (auto& v : a) v = uniform(lo, hi);
    return a;
}
template <class T> bool equal(const std::vector<T>& a, const L& b) {
    if (a.size() != b.size()) return false;
    for (std::size_t i = 0; i < a.size(); ++i)
        if (!(a[i] == T(b[i]))) return false;
    return true;
}

void generic_apis(int trials) {
    for (int trial = 0; trial < trials; ++trial) {
        const int bits = int(uniform(0, 6));
        const std::size_t n = std::size_t(1) << bits, full = n - 1;
        const L a = random_small(n, -5, 5), b = random_small(n, -5, 5);
        // fwht：F[S] = Σ_T (−1)^{|S∩T|} f[T]（正規化なし）
        {
            auto f = a;
            cp::fwht(f);
            check(f == hadamard(a, full), "fwht forward");
            cp::fwht(f, true);
            check(f == a, "fwht round trip");
            // 逆変換はビットを上から 1 つずつ処理し、各段で 2 で割る。段 k までの部分変換が 2^k で割り切れなければ domain_error
            auto g = a;
            bool exact = true;
            std::size_t processed = 0;
            for (int k = 1; k <= bits && exact; ++k) {
                processed |= std::size_t(1) << (bits - k);
                for (auto v : hadamard(a, processed)) exact = exact && v % (ll(1) << k) == 0;
            }
            const auto got = thrown([&] { cp::fwht(g, true); });
            check(got == (exact ? "" : "domain_error"), "fwht inverse exactness");
            if (exact) {
                L want = hadamard(a, full);
                for (auto& v : want) v /= ll(n);
                check(g == want, "fwht inverse value");
            }
            // 素数体の型・浮動小数点の型でも同じ
            auto p = cast<P>(a);
            cp::fwht(p);
            check(equal(p, hadamard(a, full)), "fwht prime field");
            cp::fwht(p, true);
            check(equal(p, a), "fwht prime field round trip");
            auto d = cast<double>(a);
            cp::fwht(d);
            cp::fwht(d, true);
            check(d == cast<double>(a), "fwht double round trip");
        }
        // AND / OR / XOR
        {
            L want_and(n), want_or(n), want_xor(n);
            for (std::size_t i = 0; i < n; ++i)
                for (std::size_t j = 0; j < n; ++j) {
                    want_and[i & j] += a[i] * b[j];
                    want_or[i | j] += a[i] * b[j];
                    want_xor[i ^ j] += a[i] * b[j];
                }
            check(cp::bitwise_and_convolution(a, b) == want_and, "and");
            check(cp::bitwise_or_convolution(a, b) == want_or, "or");
            check(cp::bitwise_xor_convolution(a, b) == want_xor, "xor");
            check(equal(cp::bitwise_and_convolution(cast<Z12>(a), cast<Z12>(b)), want_and), "and Z12");
            check(equal(cp::bitwise_or_convolution(cast<Z12>(a), cast<Z12>(b)), want_or), "or Z12");
            check(equal(cp::bitwise_xor_convolution(cast<P>(a), cast<P>(b)), want_xor), "xor prime field");
            // 符号なし：AND・OR は途中も負にならない（0 以上の入力）
            const L ua = random_small(n, 0, 5), ub = random_small(n, 0, 5);
            L u_and(n), u_or(n);
            for (std::size_t i = 0; i < n; ++i)
                for (std::size_t j = 0; j < n; ++j) u_and[i & j] += ua[i] * ub[j], u_or[i | j] += ua[i] * ub[j];
            check(cp::bitwise_and_convolution(cast<ull>(ua), cast<ull>(ub)) == cast<ull>(u_and), "and unsigned");
            check(cp::bitwise_or_convolution(cast<ull>(ua), cast<ull>(ub)) == cast<ull>(u_or), "or unsigned");
            const L bad(bad_size(), 1), other(n == 1 ? 2 : n / 2, 1);
            check(thrown([&] { cp::bitwise_and_convolution(bad, bad); }) == "invalid_argument", "and size");
            check(thrown([&] { cp::bitwise_or_convolution(a, other); }) == "invalid_argument", "or mismatch");
            check(thrown([&] { cp::bitwise_xor_convolution(other, a); }) == "invalid_argument", "xor mismatch");
        }
        // ranked_zeta / ranked_mobius
        {
            const auto z = cp::ranked_zeta_transform(a);
            LL want(bits + 1, L(n));
            for (std::size_t s = 0; s < n; ++s)
                for (std::size_t t = s;; t = (t - 1) & s) {
                    want[popcount(t)][s] += a[t];
                    if (!t) break;
                }
            check(z == want, "ranked zeta");
            auto back = z;
            cp::ranked_mobius_transform(back);
            LL layered(bits + 1, L(n));
            for (std::size_t s = 0; s < n; ++s) layered[popcount(s)][s] = a[s];
            check(back == layered, "ranked mobius");
            // 形の誤りは書き換える前に invalid_argument
            auto broken = z;
            switch (uniform(0, 3)) {
            case 0: broken.clear(); break;                 // rank 0 の行がない
            case 1: broken.push_back(L(n)); break;         // rank の数が多い
            case 2: broken.front().resize(3); break;       // 2 冪でない長さ
            default: broken.back().push_back(1); break;    // 行の長さがそろわない（n = 1 なら rank の数が足りない）
            }
            const auto before = broken;
            check(thrown([&] { cp::ranked_mobius_transform(broken); }) == "invalid_argument" && broken == before, "ranked mobius shape");
            check(thrown([&] { cp::ranked_zeta_transform(L(bad_size(), 1)); }) == "invalid_argument", "ranked zeta size");
        }
        // subset_convolution（long long・unsigned・合成数の法の型）
        {
            L want(n);
            for (std::size_t s = 0; s < n; ++s)
                for (std::size_t t = s;; t = (t - 1) & s) {
                    want[s] += a[t] * b[s ^ t];
                    if (!t) break;
                }
            check(cp::subset_convolution(a, b) == want, "subset_convolution");
            check(equal(cp::subset_convolution(cast<Z12>(a), cast<Z12>(b)), want), "subset_convolution Z12");
            const L ua = random_small(n, 0, 5), ub = random_small(n, 0, 5);
            L uw(n);
            for (std::size_t s = 0; s < n; ++s)
                for (std::size_t t = s;; t = (t - 1) & s) {
                    uw[s] += ua[t] * ub[s ^ t];
                    if (!t) break;
                }
            check(cp::subset_convolution(cast<ull>(ua), cast<ull>(ub)) == cast<ull>(uw), "subset_convolution unsigned");
            check(thrown([&] { cp::subset_convolution(L(bad_size(), 1), L(3, 1)); }) == "invalid_argument", "subset_convolution size");
            check(thrown([&] { cp::subset_convolution(a, L(2 * n, 1)); }) == "invalid_argument", "subset_convolution mismatch");
        }
    }
    // 途中の超過は overflow_error（最終結果が収まっても）
    const ll M = LLONG_MAX;
    {
        L f{M, 1};
        check(thrown([&] { cp::fwht(f); }) == "overflow_error", "fwht overflow");
        std::vector<ull> u{0, 1};
        check(thrown([&] { cp::fwht(u); }) == "overflow_error", "fwht unsigned negative");
        check(thrown([&] { cp::bitwise_xor_convolution(std::vector<ull>{0, 1}, std::vector<ull>{1, 0}); }) == "overflow_error", "xor unsigned");
        check(thrown([&] { cp::bitwise_or_convolution(L{0, M, M, 0}, L{1, 0, 0, 0}); }) == "overflow_error", "or overflow in zeta");
        check(thrown([&] { cp::ranked_zeta_transform(L{0, M, M, 0}); }) == "overflow_error", "ranked zeta overflow");
        // 答えは {0, M, M, 0} に収まるが、rank 1 の層のゼータで M + M を作る
        check(thrown([&] { cp::subset_convolution(L{0, M, M, 0}, L{1, 0, 0, 0}); }) == "overflow_error", "subset_convolution overflow");
        check(cp::subset_convolution(L{ll(1) << 31, 0}, L{ll(1) << 31, 0}) == L{ll(1) << 62, 0}, "subset_convolution 2^62");
        check(thrown([&] { cp::subset_convolution(L{ll(1) << 32, 0}, L{ll(1) << 31, 0}); }) == "overflow_error", "subset_convolution 2^63");
    }
    // 長さ 0・2 冪でない長さは invalid_argument で、配列は書き換えない
    {
        L f{1, 2, 3};
        check(thrown([&] { cp::fwht(f); }) == "invalid_argument" && f == L{1, 2, 3}, "fwht size");
        L e;
        check(thrown([&] { cp::fwht(e, true); }) == "invalid_argument", "fwht empty");
    }
}
} // namespace

int main() {
    prime_apis<2>(400);
    prime_apis<3>(400);
    prime_apis<5>(300);
    prime_apis<7>(300);
    prime_apis<17>(300);
    prime_apis<97>(300);
    prime_apis<998244353>(400);
    prime_apis<1000000007>(300);
    any_mod_apis<1>(200);
    any_mod_apis<4>(300);
    any_mod_apis<12>(300);
    any_mod_apis<1000000000>(300);
    any_mod_apis<2000000000>(300);
    generic_apis(1500);
    std::cout << "set_function random test: " << checks << " checks passed\n";
}

// convolution/ の拡張ヘッダ（3.16 の基本 5 件以外）を、素朴な別実装と乱択で比べる。
// 小さい入力の素朴な積と NTT・Karatsuba の切り替え（32 項）、NTT の容量、ブロックの分割、AVX2 の 8 個ずつの段を
// またぐ長さを選ぶ。例外の種類も確かめる。verify/run_convolution.py が debug/release（と --sanitize）で実行する。
#include <algorithm>
#include <climits>
#include <complex>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>
#include "convolution/all.hpp"

namespace {
using ll = long long;
using u64 = std::uint64_t;
__extension__ typedef __int128 i128;
__extension__ typedef unsigned __int128 u128;
std::mt19937_64 rng(316);
std::size_t checks = 0;

void check(bool ok, const std::string& what) {
    ++checks;
    if (!ok) {
        std::cerr << "FAILED: " << what << "\n";
        std::exit(1);
    }
}
template <class E, class F> void expect_throw(F&& f, const std::string& what) {
    try {
        f();
    } catch (const E&) {
        ++checks;
        return;
    } catch (const std::exception& e) {
        check(false, what + " threw another exception: " + e.what());
    }
    check(false, what + " did not throw");
}
ll uniform(ll lo, ll hi) { return std::uniform_int_distribution<ll>(lo, hi)(rng); }
std::size_t size_up_to(std::size_t n) { return std::size_t(uniform(0, ll(n))); }
ll mod(i128 x, ll m) { x %= m; return ll(x < 0 ? x + m : x); }
ll power(ll a, ll e, ll m) {
    ll r = 1 % m;
    for (a = mod(a, m); e; e >>= 1, a = ll(i128(a) * a % m))
        if (e & 1) r = ll(i128(r) * a % m);
    return r;
}
// 64 ビットの端の値を混ぜた乱数
ll any_ll() {
    static const ll edge[] = {LLONG_MIN, LLONG_MIN + 1, LLONG_MAX, -1, 0, 1, 998244353, -998244353, 1LL << 62};
    return uniform(0, 3) ? uniform(LLONG_MIN, LLONG_MAX) : edge[uniform(0, 8)];
}
int any_int() { return int(uniform(0, 3) ? uniform(INT32_MIN, INT32_MAX) : uniform(-3, 3)); }
std::vector<int> ints(std::size_t n) { std::vector<int> a(n); for (auto& x : a) x = any_int(); return a; }
std::vector<ll> naive_mod(const std::vector<ll>& a, const std::vector<ll>& b, ll m) {
    if (a.empty() || b.empty()) return {};
    std::vector<ll> c(a.size() + b.size() - 1, 0);
    for (std::size_t i = 0; i < a.size(); ++i)
        for (std::size_t j = 0; j < b.size(); ++j) c[i + j] = mod(i128(c[i + j]) + i128(mod(a[i], m)) * mod(b[j], m), m);
    return c;
}
std::vector<ll> widen(const std::vector<int>& a) { return std::vector<ll>(a.begin(), a.end()); }
template <class T> std::vector<ll> as_ll(const std::vector<T>& a) { return std::vector<ll>(a.begin(), a.end()); }

// ---- 任意の法・mod 2^64・Karatsuba -----------------------------------------------------------------
void test_convolution_mod() {
    for (int t = 0; t < 300; ++t) {
        const ll m = uniform(0, 4) ? uniform(1, 2000000000) : std::vector<ll>{1, 2, 998244353, 1000000007, 2000000000}[uniform(0, 4)];
        const std::size_t n = size_up_to(t < 200 ? 40 : 300), k = size_up_to(t < 200 ? 40 : 300);
        std::vector<ll> a(n), b(k);
        for (auto& x : a) x = any_ll();
        for (auto& x : b) x = any_ll();
        check(as_ll(cp::convolution_mod(a, b, int(m))) == naive_mod(a, b, m), "convolution_mod");
    }
    expect_throw<std::invalid_argument>([] { cp::convolution_mod(std::vector<ll>{1}, std::vector<ll>{1}, 0); }, "convolution_mod modulus 0");
    expect_throw<std::invalid_argument>([] { cp::convolution_mod(std::vector<ll>{1}, std::vector<ll>{1}, 2000000001); }, "convolution_mod modulus 2e9+1");
}
void test_convolution_u64() {
    for (int t = 0; t < 200; ++t) {
        const std::size_t n = size_up_to(t < 100 ? 40 : 160), k = size_up_to(t < 100 ? 40 : 160);
        std::vector<u64> a(n), b(k);
        for (auto& x : a) x = uniform(0, 2) ? u64(rng()) : u64(uniform(0, 70000));
        for (auto& x : b) x = uniform(0, 2) ? u64(rng()) : u64(uniform(0, 70000));
        std::vector<u64> c(n && k ? n + k - 1 : 0, 0);
        for (std::size_t i = 0; i < n; ++i)
            for (std::size_t j = 0; j < k; ++j) c[i + j] += a[i] * b[j];
        check(cp::convolution_u64(a, b) == c, "convolution_u64");
    }
}
void test_karatsuba() {
    for (int t = 0; t < 200; ++t) {
        const std::size_t n = size_up_to(t < 100 ? 40 : 300), k = size_up_to(t < 100 ? 40 : 300);
        std::vector<ll> a(n), b(k);
        for (auto& x : a) x = uniform(-1000000, 1000000);
        for (auto& x : b) x = uniform(-1000000, 1000000);
        std::vector<ll> c(n && k ? n + k - 1 : 0, 0);
        for (std::size_t i = 0; i < n; ++i)
            for (std::size_t j = 0; j < k; ++j) c[i + j] += a[i] * b[j];
        check(cp::convolution_karatsuba(a, b) == c, "convolution_karatsuba");
    }
    expect_throw<std::overflow_error>([] { cp::convolution_karatsuba(std::vector<ll>{LLONG_MAX, LLONG_MAX}, std::vector<ll>{2}); }, "karatsuba overflow");
}

// ---- nimber：nim 積は Fermat 2 冪 F = 2^h で x = x1·F ⊕ x0 と分けて (F⊗F = F ⊕ F/2) から定義どおりに計算する ----
u64 nim(u64 a, u64 b, int half = 32) {
    if (a < 2 || b < 2) return a * b;
    while (half > 1 && (a >> half) == 0 && (b >> half) == 0) half /= 2;
    const u64 mask = (u64(1) << half) - 1, a1 = a >> half, a0 = a & mask, b1 = b >> half, b0 = b & mask;
    const u64 hi = nim(a1, b1, half / 2);
    // (a1 F ⊕ a0)(b1 F ⊕ b0) = a1b1 (F ⊕ F/2) ⊕ (a1b0 ⊕ a0b1) F ⊕ a0b0
    return ((hi ^ nim(a1, b0, half / 2) ^ nim(a0, b1, half / 2)) << half) ^ nim(hi, u64(1) << (half - 1), half / 2) ^ nim(a0, b0, half / 2);
}
void test_nimber() {
    // 16 未満は mex の定義 x⊗y = mex{(x'⊗y) ⊕ (x⊗y') ⊕ (x'⊗y')} と一致する
    unsigned table[16][16];
    for (unsigned x = 0; x < 16; ++x)
        for (unsigned y = 0; y < 16; ++y) {
            bool seen[64] = {};
            for (unsigned i = 0; i < x; ++i)
                for (unsigned j = 0; j < y; ++j) seen[table[i][y] ^ table[x][j] ^ table[i][j]] = true;
            unsigned v = 0;
            while (seen[v]) ++v;
            table[x][y] = v;
            check(nim(x, y) == v, "nim product vs mex");
        }
    // 64 ビットでは体の公理（交換・結合・分配・1）
    for (int t = 0; t < 2000; ++t) {
        const u64 a = rng(), b = rng(), c = rng();
        check(nim(a, b) == nim(b, a) && nim(nim(a, b), c) == nim(a, nim(b, c)) && nim(a, b ^ c) == (nim(a, b) ^ nim(a, c)) && nim(a, 1) == a, "nim field axioms");
    }
    for (int t = 0; t < 120; ++t) {
        const std::size_t n = size_up_to(t < 60 ? 40 : 120), k = size_up_to(t < 60 ? 40 : 120);
        std::vector<u64> a(n), b(k), c(n && k ? n + k - 1 : 0, 0);
        for (auto& x : a) x = uniform(0, 1) ? rng() : u64(uniform(0, 15));
        for (auto& x : b) x = uniform(0, 1) ? rng() : u64(uniform(0, 15));
        for (std::size_t i = 0; i < n; ++i)
            for (std::size_t j = 0; j < k; ++j) c[i + j] ^= nim(a[i], b[j]);
        check(cp::convolution_nimber(a, b) == c, "convolution_nimber");
    }
}

// ---- 法 Mod のテンプレートを持つもの ----------------------------------------------------------------
template <int Mod, int Root> struct Field {
    static constexpr ll p = Mod;
    static constexpr std::size_t cap = cp::ntt_max_size<Mod, Root>();
    static std::vector<ll> dft(const std::vector<int>& a, bool inverse) {
        const std::size_t n = a.size();
        ll w = power(Root, (p - 1) / ll(n), p);
        if (inverse) w = power(w, p - 2, p);
        std::vector<ll> out(n, 0);
        for (std::size_t k = 0; k < n; ++k)
            for (std::size_t j = 0; j < n; ++j) out[k] = (out[k] + mod(a[j], p) * power(w, ll(j * k % n), p)) % p;
        if (inverse)
            for (auto& x : out) x = x * power(ll(n), p - 2, p) % p;
        return out;
    }
};

template <int Mod, int Root> void test_middle_products() {
    using F = Field<Mod, Root>;
    for (int t = 0; t < 150; ++t) {
        const std::size_t n = 1 + size_up_to(std::min<std::size_t>(F::cap, 200) - 1);
        const bool fast = t % 2;
        const std::size_t k = 1 + size_up_to(fast ? n - 1 : std::min(n, F::cap + 1 - n) - 1);
        const auto a = ints(n), b = ints(k);
        std::vector<ll> h(n - k + 1, 0);
        for (std::size_t s = 0; s < h.size(); ++s)
            for (std::size_t i = 0; i < k; ++i) h[s] = mod(i128(h[s]) + i128(mod(a[s + i], F::p)) * mod(b[i], F::p), F::p);
        check(widen(fast ? cp::fast_middle_product<Mod, Root>(a, b) : cp::middle_product<Mod, Root>(a, b)) == h, fast ? "fast_middle_product" : "middle_product");
    }
    expect_throw<std::invalid_argument>([] { cp::middle_product<Mod, Root>({1}, {1, 2}); }, "middle_product |b| > |a|");
    expect_throw<std::invalid_argument>([] { cp::fast_middle_product<Mod, Root>({1}, {}); }, "fast_middle_product empty b");
    if (F::cap < 1000) expect_throw<std::length_error>([] { cp::fast_middle_product<Mod, Root>(std::vector<int>(F::cap + 1, 1), {1}); }, "fast_middle_product capacity");
}
template <int Mod, int Root> void test_convolution_large() {
    using F = Field<Mod, Root>;
    const std::size_t half = std::max<std::size_t>(1, F::cap / 2);
    for (int t = 0; t < 120; ++t) {
        std::size_t block = 1;
        while (block * 2 <= std::min<std::size_t>(half, 64) && uniform(0, 2)) block *= 2;
        const auto a = ints(size_up_to(150)), b = ints(size_up_to(150));
        check(widen(cp::convolution_large<Mod, Root>(a, b, block)) == naive_mod(widen(a), widen(b), F::p), "convolution_large");
    }
    expect_throw<std::invalid_argument>([] { cp::convolution_large<Mod, Root>({1}, {1}, 3); }, "convolution_large block 3");
}
std::size_t flat(const std::vector<std::size_t>& index, const std::vector<std::size_t>& shape) {
    std::size_t r = 0;
    for (std::size_t d = 0; d < shape.size(); ++d) r = r * shape[d] + index[d];
    return r;
}
std::vector<std::vector<std::size_t>> indices(const std::vector<std::size_t>& shape) {
    std::vector<std::vector<std::size_t>> out{{}};
    for (auto len : shape) {
        std::vector<std::vector<std::size_t>> next;
        for (auto& pre : out)
            for (std::size_t i = 0; i < len; ++i) { next.push_back(pre); next.back().push_back(i); }
        out.swap(next);
    }
    return out;
}
template <int Mod, int Root> void test_multidimensional() {
    using F = Field<Mod, Root>;
    for (int t = 0; t < 120; ++t) {
        const std::size_t rank = size_up_to(3);
        std::vector<std::size_t> as(rank), bs(rank), dims(rank);
        for (std::size_t d = 0; d < rank; ++d) { as[d] = 1 + size_up_to(4); bs[d] = 1 + size_up_to(4); dims[d] = as[d] + bs[d] - 1; }
        std::size_t va = 1, vb = 1, vc = 1;
        for (std::size_t d = 0; d < rank; ++d) { va *= as[d]; vb *= bs[d]; vc *= dims[d]; }
        if (vc > F::cap) continue;
        const auto a = ints(va), b = ints(vb);
        std::vector<ll> c(vc, 0);
        for (auto& i : indices(as))
            for (auto& j : indices(bs)) {
                std::vector<std::size_t> k(rank);
                for (std::size_t d = 0; d < rank; ++d) k[d] = i[d] + j[d];
                auto& slot = c[flat(k, dims)];
                slot = mod(i128(slot) + i128(mod(a[flat(i, as)], F::p)) * mod(b[flat(j, bs)], F::p), F::p);
            }
        const auto r = cp::multidimensional_convolution<Mod, Root>(a, as, b, bs);
        check(r.shape == dims && widen(r.coefficients) == c, "multidimensional_convolution");
        // 巡回：同じ形の 2 つのテンソルを各軸 (i + j) mod s へ
        const auto x = ints(va), y = ints(va);
        std::vector<ll> z(va, 0);
        for (auto& i : indices(as))
            for (auto& j : indices(as)) {
                std::vector<std::size_t> k(rank);
                for (std::size_t d = 0; d < rank; ++d) k[d] = (i[d] + j[d]) % as[d];
                auto& slot = z[flat(k, as)];
                slot = mod(i128(slot) + i128(mod(x[flat(i, as)], F::p)) * mod(y[flat(j, as)], F::p), F::p);
            }
        std::size_t full = 1;
        for (auto s : as) full *= 2 * s - 1;
        if (full <= F::cap) check(widen(cp::multidimensional_cyclic_convolution<Mod, Root>(x, y, as)) == z, "multidimensional_cyclic_convolution");
    }
    expect_throw<std::invalid_argument>([] { cp::multidimensional_convolution<Mod, Root>({1, 2}, {2}, {1}, {1, 1}); }, "multidimensional rank mismatch");
    expect_throw<std::invalid_argument>([] { cp::multidimensional_cyclic_convolution<Mod, Root>({1}, {1, 1}, {2}); }, "cyclic storage mismatch");
}
template <int Mod, int Root> void test_multiplicative() {
    using F = Field<Mod, Root>;
    static const int primes[] = {2, 3, 5, 7, 11, 13, 17, 31, 61, 101, 127, 193, 257};
    for (int t = 0; t < 80; ++t) {
        const int p = primes[uniform(0, 12)];
        if (std::size_t(2 * (p - 1)) > F::cap + 1) continue;
        const auto a = ints(std::size_t(p)), b = ints(std::size_t(p));
        std::vector<ll> c(std::size_t(p), 0);
        for (int i = 0; i < p; ++i)
            for (int j = 0; j < p; ++j) c[std::size_t(i * j % p)] = mod(i128(c[std::size_t(i * j % p)]) + i128(mod(a[i], F::p)) * mod(b[j], F::p), F::p);
        check(widen(cp::multiplicative_convolution<Mod, Root>(a, b)) == c, "multiplicative_convolution");
    }
    expect_throw<std::invalid_argument>([] { cp::multiplicative_convolution<Mod, Root>(std::vector<int>(4, 1), std::vector<int>(4, 1)); }, "multiplicative non-prime");
}
template <int Mod, int Root> void test_relaxed() {
    using F = Field<Mod, Root>;
    for (int t = 0; t < 60; ++t) {
        const std::size_t terms = size_up_to(std::min<std::size_t>(std::max<std::size_t>(F::cap / 2, 1), 300));
        cp::RelaxedConvolution<Mod, Root> relaxed(terms);
        std::vector<int> a, b;
        for (std::size_t k = 0; k < terms; ++k) {
            a.push_back(any_int()); b.push_back(any_int());
            ll want = 0;
            for (std::size_t i = 0; i <= k; ++i) want = mod(i128(want) + i128(mod(a[i], F::p)) * mod(b[k - i], F::p), F::p);
            check(relaxed.append(a.back(), b.back()) == want, "relaxed_convolution");
        }
        expect_throw<std::length_error>([&] { relaxed.append(1, 1); }, "relaxed full");
    }
}
template <int Mod, int Root> void test_transposed() {
    using F = Field<Mod, Root>;
    for (int t = 0; t < 120; ++t) {
        const std::size_t k = 1 + size_up_to(60), n = 1 + size_up_to(60);
        if (k + n - 1 > F::cap) continue;
        const std::size_t out = size_up_to(k + n - 1);
        const auto kernel = ints(k);
        const cp::TransposedConvolutionPlan<Mod, Root> plan(kernel, n, out);
        const auto x = ints(n), w = ints(out);
        auto full = naive_mod(widen(kernel), widen(x), F::p);
        full.resize(out);
        std::vector<ll> back(n, 0);
        for (std::size_t j = 0; j < n; ++j)
            for (std::size_t i = j; i < out && i - j < k; ++i) back[j] = mod(i128(back[j]) + i128(mod(kernel[i - j], F::p)) * mod(w[i], F::p), F::p);
        check(widen(plan.apply(x)) == full && widen(plan.transpose(w)) == back, "transposed_convolution");
    }
    expect_throw<std::invalid_argument>([] { cp::TransposedConvolutionPlan<Mod, Root>({}, 1, 1); }, "transposed empty kernel");
    expect_throw<std::invalid_argument>([] { cp::TransposedConvolutionPlan<Mod, Root>({1}, 2, 1).apply({1}); }, "transposed input size");
}
template <int Mod, int Root> void test_chirp_z() {
    using F = Field<Mod, Root>;
    for (int t = 0; t < 120; ++t) {
        const auto f = ints(size_up_to(60));
        const std::size_t count = size_up_to(60);
        const int start = uniform(0, 4) ? any_int() : 0, ratio = uniform(0, 4) ? any_int() : int(uniform(-1, 1));
        if (!f.empty() && count && mod(ratio, F::p) && 2 * f.size() + count - 2 > F::cap) continue;
        std::vector<ll> want(count, 0);
        for (std::size_t k = 0; k < count; ++k) {
            const ll x = ll(i128(mod(start, F::p)) * power(ratio, ll(k), F::p) % F::p);
            for (std::size_t i = f.size(); i-- > 0;) want[k] = mod(i128(want[k]) * x + mod(f[i], F::p), F::p);
        }
        check(widen(cp::chirp_z<Mod, Root>(f, start, ratio, count)) == want, "chirp_z");
    }
}
template <int Mod, int Root> void test_ntt_variants() {
    using F = Field<Mod, Root>;
    for (std::size_t n = 1; n <= std::min<std::size_t>(F::cap, 1 << 12); n *= 2)
        for (int inverse = 0; inverse < 2; ++inverse) {
            const auto a = ints(n);
            auto want = a;
            cp::ntt<Mod, Root>(want, inverse);
            if (n <= 64) check(widen(want) == F::dft(a, inverse), "ntt vs DFT");
            for (bool force : {false, true}) {
                auto got = a;
                cp::ntt_avx2<Mod, Root>(got, inverse, force);
                check(got == want, "ntt_avx2");
            }
            // 倍化：長さ n の変換から、0 埋めした長さ 2n の変換
            if (2 * n <= F::cap && !inverse) {
                auto doubled = want, padded = a;
                padded.resize(2 * n, 0);
                cp::ntt_doubling<Mod, Root>(doubled);
                cp::ntt<Mod, Root>(padded);
                for (auto& x : padded) x = int(mod(x, F::p));
                check(widen(doubled) == widen(padded), "ntt_doubling");
            }
        }
    expect_throw<std::invalid_argument>([] { std::vector<int> a(3, 1); cp::ntt_avx2<Mod, Root>(a); }, "ntt_avx2 length 3");
    expect_throw<std::invalid_argument>([] { std::vector<int> a(3, 1); cp::ntt_doubling<Mod, Root>(a); }, "ntt_doubling length 3");
}
template <int Mod, int Root> void test_field() {
    test_middle_products<Mod, Root>();
    test_convolution_large<Mod, Root>();
    test_multidimensional<Mod, Root>();
    test_multiplicative<Mod, Root>();
    test_relaxed<Mod, Root>();
    test_transposed<Mod, Root>();
    test_chirp_z<Mod, Root>();
    test_ntt_variants<Mod, Root>();
}

// ---- 64 ビットの NTT（Goldilocks 素数）-------------------------------------------------------------
void test_ntt64() {
    const u64 p = 18446744069414584321ULL;
    auto mulmod = [&](u64 a, u64 b) { return u64((u128)a * b % p); };
    auto pw = [&](u64 a, u64 e) { u64 r = 1; for (a %= p; e; e >>= 1, a = mulmod(a, a)) if (e & 1) r = mulmod(r, a); return r; };
    for (std::size_t n = 1; n <= 64; n *= 2)
        for (int inverse = 0; inverse < 2; ++inverse) {
            std::vector<u64> a(n);
            for (auto& x : a) x = rng();
            u64 w = pw(7, (p - 1) / n);
            if (inverse) w = pw(w, p - 2);
            std::vector<u64> want(n, 0);
            for (std::size_t k = 0; k < n; ++k)
                for (std::size_t j = 0; j < n; ++j) want[k] = u64(((u128)want[k] + mulmod(a[j] % p, pw(w, j * k % n))) % p);
            if (inverse)
                for (auto& x : want) x = mulmod(x, pw(n, p - 2));
            auto got = a;
            cp::ntt64(got, inverse);
            check(got == want, "ntt64 vs DFT");
        }
    for (int t = 0; t < 100; ++t) {
        std::vector<u64> a(size_up_to(100)), b(size_up_to(100));
        for (auto& x : a) x = rng();
        for (auto& x : b) x = rng();
        std::vector<u64> c(a.size() && b.size() ? a.size() + b.size() - 1 : 0, 0);
        for (std::size_t i = 0; i < a.size(); ++i)
            for (std::size_t j = 0; j < b.size(); ++j) c[i + j] = u64(((u128)c[i + j] + mulmod(a[i] % p, b[j] % p)) % p);
        check(cp::convolution_ntt64(a, b) == c, "convolution_ntt64");
    }
    expect_throw<std::invalid_argument>([] { std::vector<u64> a(3, 1); cp::ntt64(a); }, "ntt64 length 3");
}

// ---- Rader・Bluestein：定義どおりの DFT（順変換は e^{+2πi jk/n}、逆変換は e^{−2πi jk/n} と 1/n）-----------
void test_dft_variants() {
    using C = std::complex<double>;
    const long double pi = 3.141592653589793238462643383279502884L;
    auto dft = [&](const std::vector<C>& a, bool inverse) {
        const std::size_t n = a.size();
        std::vector<C> out(n);
        for (std::size_t k = 0; k < n; ++k) {
            std::complex<long double> s = 0;
            for (std::size_t j = 0; j < n; ++j) {
                const long double th = (inverse ? -2 : 2) * pi * (long double)(j * k % n) / (long double)n;
                s += std::complex<long double>(a[j].real(), a[j].imag()) * std::complex<long double>(std::cos(th), std::sin(th));
            }
            if (inverse) s /= (long double)n;
            out[k] = C(double(s.real()), double(s.imag()));
        }
        return out;
    };
    auto close = [](const std::vector<C>& x, const std::vector<C>& y) {
        if (x.size() != y.size()) return false;
        for (std::size_t i = 0; i < x.size(); ++i)
            if (std::abs(x[i] - y[i]) > 1e-6 * (1 + std::abs(y[i]))) return false;
        return true;
    };
    static const std::size_t primes[] = {2, 3, 5, 7, 11, 13, 17, 31, 97, 101, 127, 193, 251};
    for (int t = 0; t < 120; ++t) {
        const bool rader = t % 2, inverse = uniform(0, 1);
        const std::size_t n = rader ? primes[uniform(0, 12)] : 1 + size_up_to(250);
        std::vector<C> a(n);
        for (auto& x : a) x = C(double(uniform(-1000, 1000)), double(uniform(-1000, 1000)));
        auto got = a;
        if (rader) cp::rader_fft(got, inverse); else cp::bluestein_fft(got, inverse);
        check(close(got, dft(a, inverse)), rader ? "rader_fft" : "bluestein_fft");
    }
    expect_throw<std::invalid_argument>([] { std::vector<std::complex<double>> a(4); cp::rader_fft(a); }, "rader_fft length 4");
}

// ---- FWHT と AND・OR・XOR の畳み込み ---------------------------------------------------------------
void test_set_transforms() {
    auto popcount = [](std::size_t x) { int c = 0; for (; x; x &= x - 1) ++c; return c; };
    for (std::size_t n = 1; n <= 512; n *= 2) {
        std::vector<ll> a(n);
        for (auto& x : a) x = uniform(-1000000, 1000000);
        std::vector<ll> h(n, 0);
        for (std::size_t k = 0; k < n; ++k)
            for (std::size_t j = 0; j < n; ++j) h[k] += (popcount(j & k) % 2 ? -1 : 1) * a[j];
        auto got = a;
        cp::fwht(got);
        check(got == h, "fwht");
        cp::fwht(got, true);
        check(got == a, "inverse fwht");
        for (int op = 0; op < 3; ++op) {
            std::vector<ll> b(n), c(n, 0);
            for (auto& x : b) x = uniform(-1000, 1000);
            std::vector<ll> x = a;
            for (auto& v : x) v /= 1000;
            for (std::size_t i = 0; i < n; ++i)
                for (std::size_t j = 0; j < n; ++j) c[op == 0 ? (i & j) : op == 1 ? (i | j) : (i ^ j)] += x[i] * b[j];
            const auto r = op == 0 ? cp::bitwise_and_convolution(x, b) : op == 1 ? cp::bitwise_or_convolution(x, b) : cp::bitwise_xor_convolution(x, b);
            check(r == c, "bitwise convolution");
        }
    }
    expect_throw<std::domain_error>([] { std::vector<ll> a{1, 0}; cp::fwht(a, true); }, "inverse fwht not divisible");
    expect_throw<std::invalid_argument>([] { std::vector<ll> a(3, 1); cp::fwht(a); }, "fwht length 3");
}

// ---- 共通の入口（GCD・LCM・Min-Plus。本体は number_theory_convolution・dp_optimization で確かめる）------------
void test_shared_entries() {
    auto gcd = [](std::size_t x, std::size_t y) { while (y) { x %= y; std::swap(x, y); } return x; };
    for (int t = 0; t < 60; ++t) {
        const std::size_t n = 1 + size_up_to(60);
        std::vector<ll> a(n), b(n);
        a[0] = b[0] = 0;
        for (std::size_t i = 1; i < n; ++i) { a[i] = uniform(-1000, 1000); b[i] = uniform(-1000, 1000); }
        std::vector<ll> g(n, 0), l(n, 0);
        for (std::size_t i = 1; i < n; ++i)
            for (std::size_t j = 1; j < n; ++j) {
                g[gcd(i, j)] += a[i] * b[j];
                const std::size_t m = i / gcd(i, j) * j;
                if (m < n) l[m] += a[i] * b[j];
            }
        check(cp::gcd_convolution(a, b) == g && cp::lcm_convolution(a, b) == l, "gcd/lcm convolution");
    }
    auto convex = [](std::size_t n) {
        std::vector<ll> d(n ? n - 1 : 0), a(n);
        for (auto& x : d) x = uniform(-1000, 1000);
        std::sort(d.begin(), d.end());
        if (n) a[0] = uniform(-1000, 1000);
        for (std::size_t i = 1; i < n; ++i) a[i] = a[i - 1] + d[i - 1];
        return a;
    };
    for (int t = 0; t < 120; ++t) {
        const auto a = convex(1 + size_up_to(80)), b = convex(1 + size_up_to(80));
        std::vector<ll> r(80);
        for (auto& x : r) x = uniform(-100000, 100000);
        r.resize(1 + size_up_to(79));
        auto naive = [](const std::vector<ll>& x, const std::vector<ll>& y) {
            std::vector<ll> c(x.size() + y.size() - 1, LLONG_MAX);
            for (std::size_t i = 0; i < x.size(); ++i)
                for (std::size_t j = 0; j < y.size(); ++j) c[i + j] = std::min(c[i + j], x[i] + y[j]);
            return c;
        };
        check(cp::min_plus_convolution_convex_convex(a, b) == naive(a, b), "min_plus convex-convex");
        check(cp::min_plus_convolution_arbitrary_convex(r, b) == naive(r, b), "min_plus arbitrary-convex");
        check(cp::min_plus_convolution_convex_arbitrary(a, r) == naive(a, r), "min_plus convex-arbitrary");
    }
}
}  // namespace

int main() {
    test_convolution_mod();
    test_convolution_u64();
    test_karatsuba();
    test_nimber();
    test_field<998244353, 3>();
    test_field<97, 5>();
    test_field<17, 3>();
    test_ntt64();
    test_dft_variants();
    test_set_transforms();
    test_shared_entries();
    std::cout << "convolution extensions: " << checks << " checks against naive oracles passed (ntt_avx2 "
              << (cp::ntt_avx2_available() ? "AVX2" : "scalar fallback") << ")\n";
}

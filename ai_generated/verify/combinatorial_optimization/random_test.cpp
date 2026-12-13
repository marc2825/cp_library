// Randomized oracle checks for combinatorial_optimization/*.hpp (issue #3 review).
// Every answer is compared with an independent brute force on small inputs:
// assignment enumeration, matching DP over vertex subsets, edge-flow enumeration,
// matroid subset search with separately written oracles, rank mod p, lattice search,
// greedy bases over all permutations and subset minima of submodular functions.
#include "combinatorial_optimization/all.hpp"
#include "graph_basic/graph.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {
using std::vector;
std::mt19937_64 rng(20261213);
long long checks = 0;
int rand_int(int lo, int hi) { return lo + int(rng() % std::uint64_t(hi - lo + 1)); }
bool chance(int percent) { return int(rng() % 100) < percent; }
void require(bool ok, const char *what, int line) {
    if (!ok) throw std::runtime_error(std::string("check failed: ") + what + " (line " + std::to_string(line) + ")");
    ++checks;
}
#define CHECK(x) require((x), #x, __LINE__)
vector<vector<int>> subsets(int n) {
    vector<vector<int>> out;
    for (int mask = 0; mask < (1 << n); ++mask) {
        vector<int> s;
        for (int i = 0; i < n; ++i) if (mask >> i & 1) s.push_back(i);
        out.push_back(s);
    }
    return out;
}
template <class F> bool throws_kind(F f, const char *kind) {
    try { f(); } catch (const std::domain_error &) { return std::string(kind) == "domain"; }
    catch (const std::invalid_argument &) { return std::string(kind) == "invalid"; }
    catch (const std::out_of_range &) { return std::string(kind) == "range"; }
    catch (...) { return false; }
    return false;
}

// ---- assignment ------------------------------------------------------------------------------------
using Cell = std::optional<long long>;
std::optional<long long> best_assignment(const vector<vector<Cell>> &a, int m, bool maximize) {
    const int n = int(a.size());
    std::optional<long long> best;
    vector<bool> used(m);
    std::function<void(int, long long)> go = [&](int i, long long sum) {
        if (i == n) { if (!best || (maximize ? sum > *best : sum < *best)) best = sum; return; }
        for (int j = 0; j < m; ++j) if (!used[j] && a[i][j]) { used[j] = true; go(i + 1, sum + *a[i][j]); used[j] = false; }
    };
    go(0, 0);
    return best;
}
void check_assignment_result(const vector<vector<Cell>> &a, int m, const std::optional<cp::AssignmentResult> &r, bool maximize, bool problem) {
    const int n = int(a.size());
    const auto want = best_assignment(a, m, maximize);
    CHECK(bool(r) == bool(want));
    if (!r) return;
    CHECK(r->cost == *want);
    CHECK(int(r->row_to_column.size()) == n && int(r->column_to_row.size()) == m);
    long long sum = 0;
    for (int i = 0; i < n; ++i) {
        const int j = r->row_to_column[i];
        CHECK(j >= 0 && j < m && a[i][j] && r->column_to_row[j] == i);
        sum += *a[i][j];
    }
    CHECK(sum == r->cost);
    CHECK(int(std::count(r->column_to_row.begin(), r->column_to_row.end(), -1)) == m - n);
    // Dual certificate: u + v <= cost (>= weight when maximizing) on usable cells, equality on chosen cells.
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < m; ++j) {
            if (!a[i][j]) continue;
            const auto uv = r->row_potential[i] + r->column_potential[j];
            const auto c = cp::OptimizationWide(*a[i][j]);
            CHECK(maximize ? uv >= c : uv <= c);
            if (r->row_to_column[i] == j) CHECK(uv == c);
        }
    if (problem) {
        // AssignmentProblem also fixes the sign of v and v = 0 on unused columns, so sum(u) + sum(v) = cost.
        cp::OptimizationWide total = 0;
        for (auto u : r->row_potential) total += u;
        for (int j = 0; j < m; ++j) {
            const auto v = r->column_potential[j];
            CHECK(maximize ? v >= 0 : v <= 0);
            if (r->column_to_row[j] < 0) CHECK(v == 0);
            total += v;
        }
        CHECK(total == cp::OptimizationWide(r->cost));
    }
}
void assignments() {
    for (int trial = 0; trial < 3000; ++trial) {
        const int n = rand_int(0, 4), m = n ? rand_int(std::max(0, n - 1), 5) : rand_int(0, 2);
        vector<vector<Cell>> a(n, vector<Cell>(m));
        for (auto &row : a) for (auto &x : row) if (!chance(20)) x = rand_int(-6, 9);
        // hungarian reads the column count from the rows, so a matrix with no rows is 0 x 0 (AssignmentProblem keeps m).
        check_assignment_result(a, n ? m : 0, cp::hungarian(a), false, false);
        cp::AssignmentProblem problem(n, m);
        for (int i = 0; i < n; ++i) for (int j = 0; j < m; ++j) { if (a[i][j]) problem.set_cost(i, j, *a[i][j]); else problem.forbid(i, j); }
        check_assignment_result(a, m, problem.solve(cp::AssignmentObjective::minimize), false, true);
        check_assignment_result(a, m, problem.solve(cp::AssignmentObjective::maximize), true, true);
    }
}

// ---- general matching --------------------------------------------------------------------------------
void matchings() {
    for (int trial = 0; trial < 2500; ++trial) {
        const int n = rand_int(0, 11);
        cp::GeneralMatching g(n);
        vector<int> adj(n);
        const int edges = n ? rand_int(0, 22) : 0;
        for (int k = 0; k < edges; ++k) {
            const int u = rand_int(0, n - 1), v = chance(8) ? u : rand_int(0, n - 1);
            g.add_edge(u, v);
            if (u != v) { adj[u] |= 1 << v; adj[v] |= 1 << u; }
        }
        vector<int> memo(1 << n, -1);
        std::function<int(int)> best = [&](int mask) {
            if (!mask) return 0;
            int &r = memo[mask];
            if (r >= 0) return r;
            const int v = __builtin_ctz(unsigned(mask)), rest = mask & ~(1 << v);
            r = best(rest);
            for (int w = 0; w < n; ++w) if ((rest >> w & 1) && (adj[v] >> w & 1)) r = std::max(r, 1 + best(rest & ~(1 << w)));
            return r;
        };
        const auto r = g.maximum_matching();
        CHECK(r.cardinality == best((1 << n) - 1));
        int matched = 0;
        for (int v = 0; v < n; ++v)
            if (r.mate[v] >= 0) { CHECK(r.mate[r.mate[v]] == v && r.mate[v] != v && (adj[v] >> r.mate[v] & 1)); ++matched; }
        CHECK(matched == 2 * r.cardinality);
    }
}

// ---- min-cost flow -----------------------------------------------------------------------------------
void flows() {
    struct E { int u, v, cap, cost; };
    for (int trial = 0; trial < 3000; ++trial) {
        const int n = rand_int(2, 4), m = rand_int(0, 5);
        vector<E> edges(m);
        for (auto &e : edges) e = {rand_int(0, n - 1), rand_int(0, n - 1), rand_int(0, 2), rand_int(-2, 4)};
        const int s = rand_int(0, n - 1), t = (s + rand_int(1, n - 1)) % n;
        // Minimum cost of every feasible flow value, by enumerating all integer edge flows.
        std::map<int, long long> min_cost;
        vector<int> x(m);
        std::function<void(int)> go = [&](int i) {
            if (i == m) {
                vector<int> net(n);
                long long cost = 0;
                for (int k = 0; k < m; ++k) { net[edges[k].u] -= x[k]; net[edges[k].v] += x[k]; cost += 1LL * edges[k].cost * x[k]; }
                for (int v = 0; v < n; ++v) if (v != s && v != t && net[v]) return;
                if (net[s] > 0) return;
                const int f = -net[s];
                if (!min_cost.count(f) || cost < min_cost[f]) min_cost[f] = cost;
                return;
            }
            for (x[i] = 0; x[i] <= edges[i].cap; ++x[i]) go(i + 1);
        };
        go(0);
        const int maximum = min_cost.rbegin()->first;
        const int choice = rand_int(0, 5);
        const long long limit = choice == 5 ? std::numeric_limits<long long>::max() : choice;
        auto build = [&] { cp::MinCostFlow<> g(n); for (auto &e : edges) g.add_edge(e.u, e.v, e.cap, e.cost); return g; };
        auto g = build();
        if (limit == 0) {
            // Nothing is sent and the negative-cycle check is not reached.
            const auto r = g.flow(s, t, 0);
            CHECK(r.flow == 0 && r.cost == 0);
            continue;
        }
        if (min_cost[0] < 0) {
            // A negative cycle with residual capacity anywhere (also outside the s-t component) is rejected.
            CHECK(throws_kind([&] { g.flow(s, t, limit); }, "domain"));
            continue;
        }
        const long long want = std::min<long long>(limit, maximum);
        const auto r = g.flow(s, t, limit);
        CHECK(r.flow == want && r.cost == min_cost[int(want)]);
        long long cost = 0;
        vector<long long> net(n);
        for (const auto &e : g.edges()) { CHECK(0 <= e.flow && e.flow <= e.capacity); cost += e.cost * e.flow; net[e.from] -= e.flow; net[e.to] += e.flow; }
        CHECK(cost == r.cost && net[t] == r.flow);
        // A second call sends only the extra amount on the kept residual network.
        const auto more = g.flow(s, t);
        CHECK(r.flow + more.flow == maximum && r.cost + more.cost == min_cost[maximum]);
        // slope: breakpoints lie on the minimum-cost curve, which is linear between them.
        auto h = build();
        const auto points = h.slope(s, t, limit);
        CHECK(!points.empty() && points.front().flow == 0 && points.front().cost == 0 && points.back().flow == want);
        for (std::size_t k = 1; k < points.size(); ++k) {
            const auto &a = points[k - 1], &b = points[k];
            CHECK(a.flow < b.flow);
            for (long long f = a.flow; f <= b.flow; ++f)
                CHECK((min_cost[int(f)] - a.cost) * (b.flow - a.flow) == (b.cost - a.cost) * (f - a.flow));
            if (k >= 2) {
                const auto &z = points[k - 2];
                // Strictly increasing unit cost between consecutive segments (equal slopes are merged).
                CHECK((a.cost - z.cost) * (b.flow - a.flow) < (b.cost - a.cost) * (a.flow - z.flow));
            }
        }
    }
}

// ---- matroids --------------------------------------------------------------------------------------
struct Spec {
    int kind = 0, k = 0, vertices = 1;
    vector<int> group, capacity;
    vector<std::pair<int, int>> edges;
};
Spec random_spec(int n) {
    Spec s;
    s.kind = rand_int(0, 2);
    if (s.kind == 0) s.k = rand_int(0, 4);
    else if (s.kind == 1) {
        s.capacity.resize(rand_int(1, 3));
        for (auto &c : s.capacity) c = rand_int(0, 2);
        for (int i = 0; i < n; ++i) s.group.push_back(rand_int(0, int(s.capacity.size()) - 1));
    } else {
        s.vertices = rand_int(1, 4);
        for (int i = 0; i < n; ++i) s.edges.push_back({rand_int(0, s.vertices - 1), rand_int(0, s.vertices - 1)});
    }
    return s;
}
// Written separately from the library classes: count per group, or look for a cycle by repeated contraction.
bool brute_independent(const Spec &s, const vector<int> &set) {
    if (std::set<int>(set.begin(), set.end()).size() != set.size()) return false;
    if (s.kind == 0) return int(set.size()) <= s.k;
    if (s.kind == 1) {
        vector<int> count(s.capacity.size());
        for (int e : set) ++count[s.group[e]];
        for (std::size_t g = 0; g < count.size(); ++g) if (count[g] > s.capacity[g]) return false;
        return true;
    }
    vector<int> label(s.vertices);
    for (int v = 0; v < s.vertices; ++v) label[v] = v;
    for (int e : set) {
        const int a = label[s.edges[e].first], b = label[s.edges[e].second];
        if (a == b) return false;
        for (auto &x : label) if (x == b) x = a;
    }
    return true;
}
cp::MatroidOracle library_oracle(const Spec &s) {
    if (s.kind == 0) { const int k = s.k; return [k](const vector<int> &set) { return int(set.size()) <= k; }; }
    if (s.kind == 1) { cp::PartitionMatroid m(s.group, s.capacity); return [m](const vector<int> &set) { return m.independent(set); }; }
    cp::GraphicMatroid m(s.vertices, s.edges);
    return [m](const vector<int> &set) { return m.independent(set); };
}
long long weight_of(const vector<long long> &w, const vector<int> &set) { long long x = 0; for (int e : set) x += w[e]; return x; }
void matroids() {
    for (int trial = 0; trial < 1500; ++trial) {
        const int n = rand_int(0, 7);
        const Spec a = random_spec(n), b = random_spec(n);
        const auto all = subsets(n);
        vector<long long> w(n);
        for (auto &x : w) x = rand_int(-3, 9);
        // The library classes agree with the separate oracles on every subset, and on lists with a repeated element.
        for (const Spec *s : {&a, &b}) {
            if (s->kind == 0) continue;
            const auto oracle = library_oracle(*s);
            for (const auto &set : all) CHECK(oracle(set) == brute_independent(*s, set));
            if (n) { vector<int> twice = {rand_int(0, n - 1)}; twice.push_back(twice[0]); CHECK(!oracle(twice)); }
        }
        // matroid_intersection: maximum size of a common independent set.
        std::size_t best = 0;
        vector<long long> by_size;
        for (const auto &set : all)
            if (brute_independent(a, set) && brute_independent(b, set)) {
                best = std::max(best, set.size());
                if (by_size.size() <= set.size()) by_size.resize(set.size() + 1, std::numeric_limits<long long>::min());
                by_size[set.size()] = std::max(by_size[set.size()], weight_of(w, set));
            }
        const auto r = cp::matroid_intersection(n, library_oracle(a), library_oracle(b));
        CHECK(r.selected.size() == best && brute_independent(a, r.selected) && brute_independent(b, r.selected));
        // weighted_matroid_intersection: the best weight of every size, and the best overall.
        const auto wr = cp::weighted_matroid_intersection(w, library_oracle(a), library_oracle(b));
        CHECK(wr.by_size.size() == by_size.size());
        for (std::size_t k = 0; k < by_size.size(); ++k) {
            const auto &set = wr.by_size[k];
            CHECK(set.selected.size() == k && set.weight == cp::OptimizationWide(by_size[k]) && weight_of(w, set.selected) == by_size[k]);
            CHECK(brute_independent(a, set.selected) && brute_independent(b, set.selected));
        }
        CHECK(wr.weight == cp::OptimizationWide(*std::max_element(by_size.begin(), by_size.end())));
        CHECK(cp::OptimizationWide(weight_of(w, wr.selected)) == wr.weight && brute_independent(a, wr.selected) && brute_independent(b, wr.selected));
        // maximum_weight_matroid_independent_set: the greedy answer is the best independent set.
        long long best_weight = 0;
        for (const auto &set : all) if (brute_independent(a, set)) best_weight = std::max(best_weight, weight_of(w, set));
        const auto mw = cp::maximum_weight_matroid_independent_set(w, library_oracle(a));
        CHECK(mw.weight == cp::OptimizationWide(best_weight) && weight_of(w, mw.selected) == best_weight && brute_independent(a, mw.selected));
        // matroid_union: try every way to give each element to one matroid or to none.
        const int k = rand_int(1, 3);
        vector<Spec> specs;
        vector<cp::MatroidOracle> oracles;
        for (int j = 0; j < k; ++j) { specs.push_back(random_spec(n)); oracles.push_back(library_oracle(specs.back())); }
        int best_union = 0;
        long long codes = 1;
        for (int e = 0; e < n; ++e) codes *= k + 1;
        for (long long code = 0; code < codes; ++code) {
            vector<vector<int>> parts(k);
            long long c = code;
            for (int e = 0; e < n; ++e) { const int j = int(c % (k + 1)); c /= k + 1; if (j < k) parts[j].push_back(e); }
            bool ok = true;
            int size = 0;
            for (int j = 0; j < k && ok; ++j) { ok = brute_independent(specs[j], parts[j]); size += int(parts[j].size()); }
            if (ok) best_union = std::max(best_union, size);
        }
        const auto u = cp::matroid_union(n, oracles);
        CHECK(int(u.cardinality) == best_union && u.complete == (best_union == n) && int(u.assignment.size()) == n);
        for (int j = 0; j < k; ++j) {
            vector<int> part;
            for (int e = 0; e < n; ++e) if (u.assignment[e] == j) part.push_back(e);
            CHECK(brute_independent(specs[j], part));
        }
        CHECK(int(std::count(u.assignment.begin(), u.assignment.end(), -1)) == n - best_union);
        CHECK(cp::matroid_partition(n, oracles).cardinality == u.cardinality);
    }
}

// ---- maximum-weight independent set in a graph ---------------------------------------------------------
void graph_independent_sets() {
    for (int trial = 0; trial < 1500; ++trial) {
        const int n = rand_int(0, 12);
        cp::Graph<long long> g(n);
        vector<long long> w(n);
        for (auto &x : w) x = rand_int(-3, 9);
        vector<std::pair<int, int>> edges;
        const int m = n ? rand_int(0, 20) : 0;
        for (int k = 0; k < m; ++k) { const int u = rand_int(0, n - 1), v = chance(5) ? u : rand_int(0, n - 1); g.add_edge(u, v); edges.push_back({u, v}); }
        long long best = 0;
        for (int mask = 0; mask < (1 << n); ++mask) {
            bool ok = true;
            for (auto [u, v] : edges) if ((mask >> u & 1) && (mask >> v & 1)) { ok = false; break; }
            if (!ok) continue;
            long long x = 0;
            for (int v = 0; v < n; ++v) if (mask >> v & 1) x += w[v];
            best = std::max(best, x);
        }
        const auto r = cp::maximum_weight_independent_set(g, w);
        CHECK(r.weight == cp::OptimizationWide(best) && weight_of(w, r.selected) == best);
        std::set<int> chosen(r.selected.begin(), r.selected.end());
        for (auto [u, v] : edges) CHECK(!(chosen.count(u) && chosen.count(v)));
    }
}

// ---- linear matroid parity -----------------------------------------------------------------------------
template <int Mod> int rank_mod(vector<vector<long long>> a, int d) {
    int r = 0;
    for (auto &row : a) for (auto &x : row) x = ((x % Mod) + Mod) % Mod;
    auto power = [](long long b, long long e) { long long x = 1; for (b %= Mod; e; e >>= 1, b = b * b % Mod) if (e & 1) x = x * b % Mod; return x; };
    for (int c = 0; c < d && r < int(a.size()); ++c) {
        int k = r;
        while (k < int(a.size()) && !a[k][c]) ++k;
        if (k == int(a.size())) continue;
        std::swap(a[r], a[k]);
        const long long inv = power(a[r][c], Mod - 2);
        for (int i = 0; i < int(a.size()); ++i)
            if (i != r && a[i][c]) { const long long f = a[i][c] * inv % Mod; for (int j = 0; j < d; ++j) a[i][j] = ((a[i][j] - f * a[r][j]) % Mod + Mod) % Mod; }
        ++r;
    }
    return r;
}
template <int Mod> void parity_case() {
    const int d = rand_int(1, 4), m = rand_int(0, 6);
    cp::LinearMatroidPairs pairs(m);
    vector<vector<long long>> u(m), v(m);
    for (int i = 0; i < m; ++i) {
        for (int j = 0; j < d; ++j) { u[i].push_back(rand_int(-3, 3)); v[i].push_back(rand_int(-3, 3)); }
        pairs[i] = {vector<int>(u[i].begin(), u[i].end()), vector<int>(v[i].begin(), v[i].end())};
    }
    auto independent = [&](const vector<int> &set) {
        vector<vector<long long>> rows;
        for (int i : set) { rows.push_back(u[i]); rows.push_back(v[i]); }
        return rank_mod<Mod>(rows, d) == int(rows.size());
    };
    std::size_t best = 0;
    for (const auto &set : subsets(m)) if (independent(set)) best = std::max(best, set.size());
    const auto exact = cp::linear_matroid_parity_exact<Mod>(pairs);
    CHECK(exact.size() == best && independent(exact));
    const auto randomized = cp::linear_matroid_parity<Mod>(pairs, rand_int(1, 4), rng());
    CHECK(randomized.size() <= best && independent(randomized));
}
void parities() {
    for (int trial = 0; trial < 500; ++trial) { parity_case<2>(); parity_case<3>(); parity_case<5>(); parity_case<7>(); parity_case<998244353>(); }
}

// ---- submodular functions --------------------------------------------------------------------------------
using cp::BigRational;
struct SetFunction {
    int n = 0;
    vector<BigRational> modular;
    vector<std::tuple<int, int, BigRational>> cut;
    vector<vector<int>> cover;
    BigRational operator()(const vector<int> &s) const {
        vector<bool> in(n);
        BigRational x = 0;
        for (int e : s) { in[e] = true; if (!modular.empty()) x += modular[e]; }
        for (const auto &[a, b, c] : cut) if (in[a] != in[b]) x += c;
        if (!cover.empty()) { std::set<int> seen; for (int e : s) seen.insert(cover[e].begin(), cover[e].end()); x += BigRational(static_cast<long long>(seen.size())); }
        return x;
    }
};
long double to_ld(const BigRational &x) {
    const auto text = x.to_string();
    const auto slash = text.find('/');
    return slash == std::string::npos ? std::stold(text) : std::stold(text.substr(0, slash)) / std::stold(text.substr(slash + 1));
}
SetFunction random_function(int n, bool monotone) {
    SetFunction f;
    f.n = n;
    if (chance(60)) for (int i = 0; i < n; ++i) f.modular.push_back(BigRational(monotone ? rand_int(0, 3) : rand_int(-3, 3)));
    if (!monotone && n) for (int k = rand_int(0, 3); k > 0; --k) f.cut.emplace_back(rand_int(0, n - 1), rand_int(0, n - 1), BigRational(rand_int(0, 3)));
    if (monotone || chance(60)) for (int i = 0; i < n; ++i) { f.cover.emplace_back(); for (int x = 0; x < 4; ++x) if (chance(40)) f.cover.back().push_back(x); }
    return f;
}
void submodular() {
    for (int trial = 0; trial < 600; ++trial) {
        const int n = rand_int(0, 5);
        const auto f = random_function(n, false);
        const auto all = subsets(n);
        // base_polyhedron_greedy: x(V) = F(V), x(S) <= F(S), and no permutation's greedy base (every vertex) is better.
        vector<BigRational> w(n);
        for (auto &x : w) x = chance(30) ? BigRational(rand_int(-5, 5)) / BigRational(rand_int(1, 3)) : BigRational(rand_int(-3, 5));
        const bool maximize = chance(50);
        const auto b = cp::base_polyhedron_greedy(w, f, maximize);
        vector<int> everything(n);
        for (int i = 0; i < n; ++i) everything[i] = i;
        BigRational total = 0, value = 0;
        for (int i = 0; i < n; ++i) { total += b.base[i]; value += w[i] * b.base[i]; }
        CHECK(total == f(everything) && value == b.value);
        for (const auto &set : all) { BigRational x = 0; for (int e : set) x += b.base[e]; CHECK(x <= f(set)); }
        vector<int> order = everything;
        do {
            BigRational y = 0, previous = f({});
            vector<int> prefix;
            for (int e : order) { prefix.push_back(e); const auto cur = f(prefix); y += w[e] * (cur - previous); previous = cur; }
            CHECK(maximize ? y <= b.value : y >= b.value);
        } while (std::next_permutation(order.begin(), order.end()));
        for (std::size_t k = 0; k < b.chain_values.size(); ++k) CHECK(b.chain_values[k] == f(vector<int>(b.order.begin(), b.order.begin() + k)));
        if (maximize) CHECK(cp::lovasz_extension(w, f) == b.value + b.offset);
        // submodular_minimize: the minimum over all subsets; an iteration limit still brackets it.
        BigRational minimum = f({});
        for (const auto &set : all) if (f(set) < minimum) minimum = f(set);
        cp::SubmodularOptions options;
        options.max_iterations = chance(15) ? std::size_t(rand_int(0, 2)) : 256;
        const auto r = cp::submodular_minimize(n, f, options);
        CHECK(f(r.selected) == r.value);
        if (r.status == cp::SubmodularStatus::optimal) CHECK(r.value == minimum && r.lower_bound == minimum);
        else CHECK(r.status == cp::SubmodularStatus::iteration_limit && r.lower_bound <= minimum && minimum <= r.value);
        // submodular_greedy_cardinality on a monotone function: at least (1 - 1/e) of the best set of size <= k.
        const auto g = random_function(n, true);
        const int k = rand_int(0, n);
        const auto greedy = cp::submodular_greedy_cardinality(n, k, g);
        long double best = 0;
        for (const auto &set : all) if (int(set.size()) <= k) best = std::max(best, to_ld(g(set)));
        CHECK(int(greedy.selected.size()) <= k && g(greedy.selected) == greedy.value);
        CHECK(to_ld(greedy.value) >= (1 - std::exp(-1.0L)) * best - 1e-12L);
    }
}

// ---- integer programs and low-dimensional LPs ------------------------------------------------------------
void integer_programs() {
    for (int trial = 0; trial < 1200; ++trial) {
        const int m = rand_int(1, 3), n = rand_int(1, 3);
        vector<vector<BigRational>> a(m, vector<BigRational>(n));
        vector<BigRational> b(m), c(n);
        for (auto &row : a) for (auto &x : row) x = rand_int(-3, 4);
        for (auto &x : b) x = BigRational(rand_int(-2, 14)) / BigRational(rand_int(1, 3));
        for (auto &x : c) x = rand_int(-3, 4);
        vector<long long> lo(n), hi(n);
        vector<cp::BigInt> lower, upper;
        for (int j = 0; j < n; ++j) { lo[j] = rand_int(-2, 1); hi[j] = lo[j] + rand_int(0, 3); lower.push_back(cp::BigInt(lo[j])); upper.push_back(cp::BigInt(hi[j])); }
        std::optional<BigRational> best;
        vector<long long> x(n);
        std::function<void(int)> go = [&](int j) {
            if (j == n) {
                for (int i = 0; i < m; ++i) { BigRational s = 0; for (int k = 0; k < n; ++k) s += a[i][k] * BigRational(x[k]); if (s > b[i]) return; }
                BigRational v = 0;
                for (int k = 0; k < n; ++k) v += c[k] * BigRational(x[k]);
                if (!best || v > *best) best = v;
                return;
            }
            for (x[j] = lo[j]; x[j] <= hi[j]; ++x[j]) go(j + 1);
        };
        go(0);
        const auto r = cp::bounded_integer_program(a, b, c, lower, upper);
        if (!best) { CHECK(r.status == cp::IntegerProgramStatus::infeasible && !r.has_solution); continue; }
        CHECK(r.status == cp::IntegerProgramStatus::optimal && r.has_solution && r.value == *best);
        BigRational v = 0;
        for (int k = 0; k < n; ++k) { CHECK(lower[k] <= r.solution[k] && r.solution[k] <= upper[k]); v += c[k] * BigRational(r.solution[k]); }
        CHECK(v == *best);
        if (r.upper_bound) CHECK(*r.upper_bound >= *best);
    }
}
template <std::size_t D> void low_dimensional_case() {
    const int m = rand_int(0, 4);
    vector<std::array<BigRational, D>> a(m);
    vector<vector<BigRational>> rows(m, vector<BigRational>(D));
    vector<BigRational> b(m), cv(D);
    std::array<BigRational, D> c;
    for (int i = 0; i < m; ++i) for (std::size_t j = 0; j < D; ++j) rows[i][j] = a[i][j] = rand_int(-3, 3);
    for (auto &x : b) x = chance(30) ? BigRational(rand_int(-5, 6)) / BigRational(rand_int(1, 3)) : BigRational(rand_int(-2, 6));
    for (std::size_t j = 0; j < D; ++j) cv[j] = c[j] = rand_int(-3, 3);
    const auto low = cp::low_dimensional_lp<D>(a, b, c);
    const auto ref = cp::free_linear_program(rows, b, cv);
    CHECK(low.status == ref.status);
    auto dot = [&](const auto &row, const auto &x) { BigRational s = 0; for (std::size_t j = 0; j < D; ++j) s += row[j] * x[j]; return s; };
    if (low.status == cp::LPStatus::optimal) CHECK(low.value == ref.value);
    if (low.status != cp::LPStatus::infeasible) for (int i = 0; i < m; ++i) CHECK(dot(a[i], low.primal) <= b[i]);
    if (low.status == cp::LPStatus::unbounded) {
        for (int i = 0; i < m; ++i) CHECK(dot(a[i], low.ray) <= 0);
        CHECK(dot(c, low.ray) > 0);
    }
}
void low_dimensional() {
    for (int trial = 0; trial < 400; ++trial) { low_dimensional_case<1>(); low_dimensional_case<2>(); low_dimensional_case<3>(); }
}

// ---- fractional programming --------------------------------------------------------------------------
void fractional() {
    for (int trial = 0; trial < 1500; ++trial) {
        vector<cp::FractionalPoint> points(rand_int(1, 5));
        long double best = -std::numeric_limits<long double>::infinity();
        for (auto &p : points) { p.numerator = rand_int(-4, 9); p.denominator = std::array<int, 3>{1, 2, 4}[rand_int(0, 2)]; best = std::max(best, p.numerator / p.denominator); }
        auto oracle = [&](long double lambda) -> std::optional<cp::FractionalPoint> {
            auto top = points[0];
            for (const auto &p : points) if (p.numerator - lambda * p.denominator > top.numerator - lambda * top.denominator) top = p;
            return top;
        };
        cp::FractionalOptions options;
        const auto d = cp::fractional_dinkelbach(oracle, rand_int(-2, 3), options);
        CHECK(d.status == cp::FractionalStatus::converged && d.has_solution && d.ratio == best);
        const auto s = cp::fractional_bisection(oracle, -5, 10, options);
        CHECK(s.status == cp::FractionalStatus::converged && std::fabs(s.ratio - best) <= 1e-9L * std::max<long double>(1, std::fabs(best)));
    }
}
} // namespace

int main() {
    assignments();
    matchings();
    flows();
    matroids();
    graph_independent_sets();
    parities();
    submodular();
    integer_programs();
    low_dimensional();
    fractional();
    std::cout << checks << " random oracle checks passed\n";
}

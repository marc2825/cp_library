// Randomized oracle checks for game_theory/*.hpp (issue #3 review).
// unit_test.cpp already covers Nim, Misère Nim, Grundy values and DAG sums exhaustively on
// small inputs; this file adds the exact move choices documented for them and independent
// oracles for the other six headers:
// - graph_game: fixed point of the win/lose rules and the remoteness equations on random
//   digraphs with cycles, self-loops and parallel edges;
// - partizan_game: outcomes by playing the game tree, and comparisons by playing G - H
//   built in a separate (structural) game store;
// - periodic_grundy: the subtraction recurrence extended directly, every period start/length
//   pair searched by brute force;
// - nim_product / nimber: products of powers of two from the Fermat-power rules
//   (2^(2^k) * x is the ordinary product for x < 2^(2^k), and 2^(2^k) * 2^(2^k) = 3/2 * 2^(2^k)),
//   field identities, the multiplicative group order 2^64 - 1 and Frobenius square roots;
// - omega_rational: values compared through cross-multiplied raw numerators and denominators
//   (no gcd), signs from leading coefficients and degrees.
#include "game_theory/all.hpp"
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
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
using u64 = std::uint64_t;
std::mt19937_64 rng(20261213);
long long checks = 0;
int rand_int(int lo, int hi) { return lo + int(rng() % u64(hi - lo + 1)); }
bool chance(int percent) { return int(rng() % 100) < percent; }
void require(bool ok, const char *what, int line) {
    if (!ok) throw std::runtime_error(std::string("check failed: ") + what + " (line " + std::to_string(line) + ")");
    ++checks;
}
#define CHECK(x) require((x), #x, __LINE__)
template <class E, class F> void expect_throw(F f, int line) {
    bool thrown = false;
    try { f(); } catch (const E &) { thrown = true; }
    require(thrown, "expected exception", line);
}
#define THROWS(E, body) expect_throw<E>([&] { body; }, __LINE__)
u64 random_u64() {
    switch (rand_int(0, 4)) {
    case 0: return u64(rand_int(0, 20));
    case 1: return std::numeric_limits<u64>::max() - u64(rand_int(0, 3));
    case 2: return u64(1) << rand_int(0, 63);
    default: return rng();
    }
}

// ---- Nim / Misère Nim: the documented move choice -------------------------------------------
// Normal play: the first pile whose size drops when XORed with the nim sum.
// Misère: with two or more piles of size >= 2 the normal move; with one, that pile becomes
// 0 or 1 (leaving an odd number of 1-piles); with none, the last 1-pile is taken.
template <class Int> void nim_choice(const vector<Int> &piles) {
    u64 sum = 0;
    for (Int x : piles) sum ^= u64(x);
    std::optional<std::size_t> first;
    for (std::size_t i = 0; i < piles.size() && !first; ++i) if ((u64(piles[i]) ^ sum) < u64(piles[i])) first = i;
    const auto normal = cp::nim_winning_move(piles);
    CHECK(cp::nim_sum(piles) == sum && cp::nim_winning(piles) == (sum != 0));
    CHECK(bool(normal) == (sum != 0));
    if (normal) CHECK(first && normal->pile == *first && normal->remaining == (u64(piles[*first]) ^ sum) &&
                      normal->removed == u64(piles[*first]) - normal->remaining);
    std::size_t ones = 0, large = 0, last_one = 0, last_large = 0;
    for (std::size_t i = 0; i < piles.size(); ++i) {
        if (u64(piles[i]) == 1) ++ones, last_one = i;
        if (u64(piles[i]) > 1) ++large, last_large = i;
    }
    const bool misere_win = large ? sum != 0 : ones % 2 == 0;
    const auto misere = cp::misere_nim_winning_move(piles);
    CHECK(cp::misere_nim_winning(piles) == misere_win);
    if (large >= 2) {
        CHECK(bool(misere) == bool(normal));
        if (misere) CHECK(misere->pile == normal->pile && misere->remaining == normal->remaining);
    } else if (large == 1) {
        const u64 target = ones % 2 ? 0 : 1;
        CHECK(misere && misere->pile == last_large && misere->remaining == target &&
              misere->removed == u64(piles[last_large]) - target);
    } else if (ones % 2 == 0 && ones > 0) {
        CHECK(misere && misere->pile == last_one && misere->remaining == 0 && misere->removed == 1);
    } else {
        CHECK(!misere);
    }
}
void nims() {
    for (int trial = 0; trial < 6000; ++trial) {
        const int n = rand_int(0, 7);
        vector<int> small(n);
        for (auto &x : small) x = chance(30) ? rand_int(0, 1) : rand_int(0, 9);
        nim_choice(small);
        vector<u64> wide(n);
        for (auto &x : wide) x = chance(20) ? u64(rand_int(0, 2)) : random_u64();
        nim_choice(wide);
        vector<long long> signed_piles(n);
        for (auto &x : signed_piles) x = chance(20) ? rand_int(0, 2) : (long long)(rng() >> 1);
        nim_choice(signed_piles);
        if (n) {
            signed_piles[rand_int(0, n - 1)] = -rand_int(1, 5);
            THROWS(std::invalid_argument, cp::nim_winning_move(signed_piles));
            THROWS(std::invalid_argument, cp::misere_nim_winning_move(signed_piles));
        }
    }
}

// ---- DAG game: the first component that can reach the target, then its first successor ------
void dag_choices() {
    for (int trial = 0; trial < 1500; ++trial) {
        const int n = rand_int(1, 10);
        vector<int> order(n);
        for (int i = 0; i < n; ++i) order[i] = i;
        std::shuffle(order.begin(), order.end(), rng);
        vector<vector<int>> moves(n);
        for (int i = 0; i < n; ++i)
            for (int j = i + 1; j < n; ++j)
                if (chance(35)) moves[order[i]].push_back(order[j]);
        for (auto &row : moves) std::shuffle(row.begin(), row.end(), rng);
        cp::DAGGame game(moves);
        vector<int> tokens(rand_int(0, 4));
        for (auto &v : tokens) v = rand_int(0, n - 1);
        int sum = 0;
        for (int v : tokens) sum ^= game.grundy(v);
        const auto move = game.winning_move(tokens);
        CHECK(bool(move) == (sum != 0));
        if (!move) continue;
        std::size_t i = 0;
        while ((sum ^ game.grundy(tokens[i])) >= game.grundy(tokens[i])) ++i;
        const int from = tokens[i], target = sum ^ game.grundy(from);
        int to = -1;
        for (int u : moves[from]) if (game.grundy(u) == target) { to = u; break; }
        CHECK(move->component == i && move->from == from && move->to == to);
    }
}

// ---- graph_game ----------------------------------------------------------------------------
void graph_games() {
    for (int trial = 0; trial < 4000; ++trial) {
        const int n = rand_int(0, 12), density = rand_int(5, 45);
        vector<vector<int>> moves(n);
        for (int u = 0; u < n; ++u) {
            for (int v = 0; v < n; ++v) if (chance(density)) moves[u].push_back(v);
            if (!moves[u].empty() && chance(10)) moves[u].push_back(moves[u][rand_int(0, int(moves[u].size()) - 1)]);
            std::shuffle(moves[u].begin(), moves[u].end(), rng);
        }
        // Status: least fixed point of "win if some move reaches a loss, lose if every move reaches a win".
        enum { draw, win, lose };
        vector<int> status(n, draw);
        for (bool changed = true; changed;) {
            changed = false;
            for (int u = 0; u < n; ++u) if (status[u] == draw) {
                bool any_lose = false, all_win = true;
                for (int v : moves[u]) any_lose |= status[v] == lose, all_win &= status[v] == win;
                if (any_lose) status[u] = win, changed = true;
                else if (all_win) status[u] = lose, changed = true;
            }
        }
        // Remoteness: the winner shortens (1 + min over losing moves), the loser lengthens
        // (1 + max over all moves). Iterate down from "infinity" to the fixed point.
        const int inf = 1 << 20;
        vector<int> rem(n, inf);
        for (bool changed = true; changed;) {
            changed = false;
            for (int u = 0; u < n; ++u) if (status[u] != draw) {
                int value;
                if (moves[u].empty()) value = 0;
                else if (status[u] == win) {
                    value = inf;
                    for (int v : moves[u]) if (status[v] == lose) value = std::min(value, rem[v] + 1);
                } else {
                    value = 0;
                    for (int v : moves[u]) value = std::max(value, rem[v] + 1);
                }
                value = std::min(value, inf);
                if (value < rem[u]) rem[u] = value, changed = true;
            }
        }
        const auto original = moves;
        const auto result = cp::graph_game(moves);
        CHECK(moves == original && int(result.status.size()) == n && int(result.move.size()) == n && int(result.remoteness.size()) == n);
        for (int u = 0; u < n; ++u) {
            const auto s = result.status[u];
            CHECK((status[u] == win) == (s == cp::GraphGameStatus::win) && (status[u] == lose) == (s == cp::GraphGameStatus::lose));
            const int m = result.move[u];
            if (status[u] == draw) {
                int first = -1;
                for (int v : moves[u]) if (status[v] == draw) { first = v; break; }
                CHECK(result.remoteness[u] == -1 && m == first && first >= 0);
            } else {
                CHECK(result.remoteness[u] == rem[u] && rem[u] < inf);
                if (status[u] == lose) CHECK(m == -1);
                else CHECK(m >= 0 && std::find(moves[u].begin(), moves[u].end(), m) != moves[u].end() &&
                           status[m] == lose && rem[m] + 1 == rem[u]);
            }
        }
    }
    THROWS(std::out_of_range, cp::graph_game({{0, 2}, {}}));
    THROWS(std::out_of_range, cp::graph_game({{-1}}));
}

// ---- partizan_game -------------------------------------------------------------------------
// A separate game store: games are (left options, right options) of store indices, interned
// structurally. Sums and negatives are built from the definitions; outcomes come from play.
struct Store {
    vector<std::pair<vector<int>, vector<int>>> games{{{}, {}}};
    std::map<std::pair<vector<int>, vector<int>>, int> ids{{{{}, {}}, 0}};
    std::map<std::pair<int, int>, int> sums;
    std::map<int, int> negatives;
    std::map<std::pair<int, bool>, bool> wins;
    int make(vector<int> l, vector<int> r) {
        std::sort(l.begin(), l.end()); l.erase(std::unique(l.begin(), l.end()), l.end());
        std::sort(r.begin(), r.end()); r.erase(std::unique(r.begin(), r.end()), r.end());
        auto key = std::make_pair(l, r);
        auto it = ids.find(key);
        if (it != ids.end()) return it->second;
        games.push_back(key);
        return ids[key] = int(games.size()) - 1;
    }
    int neg(int g) {
        auto it = negatives.find(g);
        if (it != negatives.end()) return it->second;
        const auto [l, r] = games[g];
        vector<int> nl, nr;
        for (int x : r) nl.push_back(neg(x));
        for (int x : l) nr.push_back(neg(x));
        return negatives[g] = make(nl, nr);
    }
    int sum(int a, int b) {
        auto it = sums.find({a, b});
        if (it != sums.end()) return it->second;
        const auto ga = games[a], gb = games[b];
        vector<int> l, r;
        for (int x : ga.first) l.push_back(sum(x, b));
        for (int y : gb.first) l.push_back(sum(a, y));
        for (int x : ga.second) r.push_back(sum(x, b));
        for (int y : gb.second) r.push_back(sum(a, y));
        return sums[{a, b}] = make(l, r);
    }
    // Does the player to move win (normal play)? left = true when Left moves.
    bool mover_wins(int g, bool left) {
        auto it = wins.find({g, left});
        if (it != wins.end()) return it->second;
        bool result = false;
        for (int x : left ? games[g].first : games[g].second) if (!mover_wins(x, !left)) { result = true; break; }
        return wins[{g, left}] = result;
    }
    cp::PartizanOutcome outcome(int g) {
        const bool l = mover_wins(g, true), r = mover_wins(g, false);
        return l ? (r ? cp::PartizanOutcome::next_wins : cp::PartizanOutcome::left_wins)
                 : (r ? cp::PartizanOutcome::right_wins : cp::PartizanOutcome::previous_wins);
    }
};
void partizans() {
    for (int trial = 0; trial < 300; ++trial) {
        const int budget = rand_int(1, 3) == 1 ? rand_int(2, 40) : 5000, max_birthday = rand_int(1, 6);
        cp::PartizanGameArena arena(std::size_t(budget), max_birthday);
        Store store;
        vector<int> mirror{0};  // arena ID -> store index
        auto sync = [&](int id) {  // record a (possibly new) arena node in the store
            while (int(mirror.size()) <= id) {
                const int k = int(mirror.size());
                const auto &node = arena.node(k);
                vector<int> l, r;
                for (int x : node.left) l.push_back(mirror[x]);
                for (int x : node.right) r.push_back(mirror[x]);
                mirror.push_back(store.make(l, r));
            }
        };
        for (int step = 0; step < 14; ++step) {
            const int size = int(arena.size());
            const auto before = arena.size();
            try {
                const int kind = rand_int(0, 4);
                int id;
                if (kind == 0) {
                    vector<int> l(rand_int(0, 2)), r(rand_int(0, 2));
                    for (auto &x : l) x = rand_int(0, size - 1);
                    for (auto &x : r) x = rand_int(0, size - 1);
                    int birthday = 0;
                    for (int x : l) birthday = std::max(birthday, arena.node(x).birthday + 1);
                    for (int x : r) birthday = std::max(birthday, arena.node(x).birthday + 1);
                    id = arena.make(l, r);
                    CHECK(birthday <= max_birthday && arena.node(id).birthday == birthday);
                    sync(id);
                    vector<int> sl, sr;
                    for (int x : l) sl.push_back(mirror[x]);
                    for (int x : r) sr.push_back(mirror[x]);
                    CHECK(mirror[id] == store.make(sl, sr));
                } else if (kind == 1) {
                    const int v = rand_int(-3, 3);
                    id = arena.integer(v);
                    CHECK(std::abs(v) <= max_birthday && arena.node(id).birthday == std::abs(v));
                    int want = 0;  // n = {n-1 | }, -n = { | -(n-1)}
                    for (int i = 0; i < std::abs(v); ++i) want = v > 0 ? store.make({want}, {}) : store.make({}, {want});
                    sync(id);
                    CHECK(mirror[id] == want);
                } else {
                    // Sums and negatives must be the structural ones from the definitions, built
                    // in the store from the operands (not copied from the arena's result).
                    const int a = rand_int(0, size - 1), b = rand_int(0, size - 1);
                    id = kind == 2 ? arena.negate(a) : kind == 3 ? arena.add(a, b) : arena.subtract(a, b);
                    sync(id);
                    const int want = kind == 2 ? store.neg(mirror[a])
                                   : kind == 3 ? store.sum(mirror[a], mirror[b])
                                               : store.sum(mirror[a], store.neg(mirror[b]));
                    CHECK(mirror[id] == want);
                }
                CHECK(id >= 0 && std::size_t(id) < arena.size() && arena.size() <= std::size_t(budget));
            } catch (const std::length_error &) {
                CHECK(arena.size() <= std::size_t(budget));  // budget errors: nothing invalid is left behind
            }
            CHECK(arena.size() >= before);
            sync(int(arena.size()) - 1);
        }
        const int n = int(arena.size());
        for (int id = 0; id < n; ++id) {
            const auto &node = arena.node(id);
            int birthday = 0;
            for (const auto *options : {&node.left, &node.right}) {
                CHECK(std::is_sorted(options->begin(), options->end()) &&
                      std::adjacent_find(options->begin(), options->end()) == options->end());
                for (int x : *options) CHECK(x >= 0 && x < id), birthday = std::max(birthday, arena.node(x).birthday + 1);
            }
            CHECK(node.birthday == birthday);
            CHECK(arena.outcome(id) == store.outcome(mirror[id]));
        }
        // Comparisons: G <= H iff Right, moving first in G - H, ... loses, i.e. Left moving first loses.
        for (int t = 0; t < 40; ++t) {
            const int a = rand_int(0, n - 1), b = rand_int(0, n - 1);
            const int difference = store.sum(mirror[a], store.neg(mirror[b]));
            const bool le = !store.mover_wins(difference, true), ge = !store.mover_wins(difference, false);
            const auto want = le ? (ge ? cp::PartizanOrder::equal : cp::PartizanOrder::less)
                                 : (ge ? cp::PartizanOrder::greater : cp::PartizanOrder::fuzzy);
            CHECK(arena.compare(a, b) == want && arena.less_equal(a, b) == le);
        }
    }
    // Budgets and IDs.
    THROWS(std::invalid_argument, cp::PartizanGameArena(0, 1));
    THROWS(std::invalid_argument, cp::PartizanGameArena(10, -1));
    THROWS(std::invalid_argument, cp::PartizanGameArena(10, 257));
    THROWS(std::invalid_argument, cp::PartizanGameArena(std::size_t(std::numeric_limits<int>::max()) + 1, 1));
    cp::PartizanGameArena arena(3, 2);
    THROWS(std::out_of_range, arena.make({1}, {}));
    THROWS(std::out_of_range, arena.node(-1));
    THROWS(std::length_error, arena.integer(3));
    const int one = arena.make({0}, {}), star = arena.make({0}, {0});
    CHECK(arena.make({0, 0}, {}) == one && arena.size() == 3);
    THROWS(std::length_error, arena.make({}, {0}));          // node budget: 3 nodes already
    THROWS(std::length_error, arena.make({star}, {star}));   // birthday 2 fits, but no room
    CHECK(arena.integer(1) == one && arena.size() == 3);
    cp::PartizanGameArena shallow(100, 1);
    THROWS(std::length_error, shallow.make({shallow.make({0}, {})}, {}));
}

// ---- periodic_grundy -----------------------------------------------------------------------
vector<int> direct_subtraction(const vector<int> &moves, std::size_t count) {
    vector<int> g(count, 0);
    for (std::size_t n = 0; n < count; ++n) {
        std::set<int> seen;
        for (int m : moves) if (std::size_t(m) <= n) seen.insert(g[n - m]);
        int v = 0;
        while (seen.count(v)) ++v;
        g[n] = v;
    }
    return g;
}
void periodic() {
    for (int trial = 0; trial < 3000; ++trial) {
        vector<int> moves(rand_int(0, 5));
        const int largest = rand_int(1, 14);
        for (auto &m : moves) m = rand_int(1, largest);
        const std::size_t terms = std::size_t(rand_int(1, 160));
        const auto result = cp::subtraction_grundy(moves, terms);
        vector<int> sorted = moves;
        std::sort(sorted.begin(), sorted.end());
        sorted.erase(std::unique(sorted.begin(), sorted.end()), sorted.end());
        const auto direct = direct_subtraction(sorted, 3 * terms + 40);
        CHECK(result.values == vector<int>(direct.begin(), direct.begin() + long(terms)));
        // Certified period: a window of max(moves) consecutive equal values at distance p
        // inside the computed prefix; the smallest start wins, then the shortest p.
        std::optional<std::pair<std::size_t, std::size_t>> want;
        if (sorted.empty()) want = std::make_pair(std::size_t(0), std::size_t(1));
        else for (std::size_t p = 1; p < terms; ++p) {
            std::size_t start = terms - p;
            while (start > 0 && direct[start - 1] == direct[start - 1 + p]) --start;
            if (terms - p - start >= std::size_t(sorted.back()) && (!want || start < want->first)) want = std::make_pair(start, p);
        }
        CHECK(bool(result.period) == bool(want));
        if (want) {
            CHECK(result.period->preperiod == want->first && result.period->period == want->second);
            for (std::size_t i = 0; i < direct.size(); ++i) CHECK(result.value(i) == direct[i]);
            const u64 huge = rng();
            const auto p = result.period->preperiod, q = result.period->period;
            CHECK(result.value(huge) == (huge < terms ? direct[huge] : direct[p + (huge - p) % q]));
        } else {
            for (std::size_t i = 0; i < terms; ++i) CHECK(result.value(i) == direct[i]);
            THROWS(std::out_of_range, result.value(terms));
        }
    }
    THROWS(std::invalid_argument, cp::subtraction_grundy({1}, 0));
    THROWS(std::invalid_argument, cp::subtraction_grundy({0, 2}, 10));
    THROWS(std::invalid_argument, cp::subtraction_grundy({-3}, 0));
    for (int trial = 0; trial < 4000; ++trial) {
        // Observed sequences: a random prefix, then a random block repeated, then a partial block.
        vector<int> values(rand_int(0, 6));
        for (auto &x : values) x = rand_int(0, 3);
        vector<int> block(rand_int(1, 5));
        for (auto &x : block) x = rand_int(0, 3);
        const int repeats = rand_int(0, 6), extra = rand_int(0, int(block.size()));
        for (int r = 0; r < repeats; ++r) values.insert(values.end(), block.begin(), block.end());
        values.insert(values.end(), block.begin(), block.begin() + extra);
        if (chance(15) && !values.empty()) values[rand_int(0, int(values.size()) - 1)] = rand_int(0, 3);
        const std::size_t rep = std::size_t(rand_int(2, 4));
        const std::size_t max_period = chance(30) ? std::size_t(rand_int(1, 4)) : std::numeric_limits<std::size_t>::max();
        const std::size_t n = values.size();
        std::optional<std::pair<std::size_t, std::size_t>> want;  // every (start, period) pair
        for (std::size_t s = 0; s <= n && !want; ++s)
            for (std::size_t p = 1; p <= n && !want; ++p) {
                if (p > max_period || p > n / rep || (n - s) / p < rep) continue;
                bool periodic_tail = true;
                for (std::size_t i = s; i + p < n; ++i) periodic_tail &= values[i] == values[i + p];
                if (periodic_tail) want = std::make_pair(s, p);
            }
        const auto got = cp::detect_grundy_period(values, rep, max_period);
        CHECK(bool(got) == bool(want));
        if (got) CHECK(got->preperiod == want->first && got->period == want->second);
    }
    THROWS(std::invalid_argument, cp::detect_grundy_period({0, 1, 0, 1}, 1));
    THROWS(std::invalid_argument, cp::detect_grundy_period({0, -1}, 2));
}

// ---- nim_product / nimber ------------------------------------------------------------------
// P[a][b] = 2^a (*) 2^b from the Fermat-power rules, by recursion on the largest Fermat power.
std::array<std::array<u64, 64>, 64> power_table;
std::array<std::array<bool, 64>, 64> power_known;
u64 power_product(int a, int b);
u64 slow_product(u64 x, u64 y) {
    u64 r = 0;
    for (int i = 0; i < 64; ++i) if (x >> i & 1)
        for (int j = 0; j < 64; ++j) if (y >> j & 1) r ^= power_product(i, j);
    return r;
}
u64 power_product(int a, int b) {
    if (!a || !b) return u64(1) << (a | b);
    if (power_known[a][b]) return power_table[a][b];
    int h = 1;
    while (h * 2 <= std::max(a, b)) h *= 2;  // F = 2^h is a Fermat 2-power with h = 2^k
    u64 r;
    if (a >= h && b >= h) {
        // F * F = F + F/2, and Y = 2^(a-h) * 2^(b-h) < F.
        const u64 y = power_product(a - h, b - h);
        r = (y << h) ^ slow_product(u64(1) << (h - 1), y);
    } else if (a >= h) {
        r = power_product(a - h, b) << h;  // F times a smaller nimber is the ordinary product
    } else {
        r = power_product(a, b - h) << h;
    }
    power_known[a][b] = true;
    return power_table[a][b] = r;
}
void nimbers() {
    for (int a = 0; a < 64; ++a)
        for (int b = 0; b < 64; ++b) CHECK(cp::nim_product(u64(1) << a, u64(1) << b) == power_product(a, b));
    for (int trial = 0; trial < 20000; ++trial) {
        const u64 x = random_u64(), y = random_u64(), z = random_u64();
        const u64 xy = cp::nim_product(x, y);
        CHECK(xy == slow_product(x, y) && xy == cp::nim_product(y, x));
        if (trial % 4 == 0) {
            CHECK(cp::nim_product(xy, z) == cp::nim_product(x, cp::nim_product(y, z)));
            CHECK(cp::nim_product(x, y ^ z) == (xy ^ cp::nim_product(x, z)));
        }
        CHECK(cp::nim_product(x, 1) == x && cp::nim_product(x, 0) == 0);
        if (x) {
            const u64 inv = cp::nimber_inverse(x);
            CHECK(cp::nim_product(x, inv) == 1);
            CHECK((cp::Nimber(y) / cp::Nimber(x)).value() == cp::nim_product(y, inv));
            if (trial % 8 == 0) CHECK(cp::nimber_power(x, std::numeric_limits<u64>::max()) == 1);
        }
        const u64 root = cp::nimber_sqrt(x);
        CHECK(cp::nim_product(root, root) == x && cp::nimber_sqrt(cp::nim_product(x, x)) == x);
        const u64 e = trial % 3 ? u64(rand_int(0, 40)) : rng();
        if (e <= 40) {
            u64 want = 1;
            for (u64 i = 0; i < e; ++i) want = cp::nim_product(want, x);
            CHECK(cp::nimber_power(x, e) == want);
        } else {
            // x^e = x^(e mod (2^64 - 1)) for x != 0 (multiplicative group of order 2^64 - 1).
            const u64 order = std::numeric_limits<u64>::max();
            if (x) CHECK(cp::nimber_power(x, e) == cp::nimber_power(x, e % order));
            else CHECK(cp::nimber_power(x, e) == 0);
        }
        cp::Nimber a(x), b(y);
        CHECK((a + b).value() == (x ^ y) && (a - b) == (a + b) && (a * b).value() == xy && a.power(e) == cp::Nimber(cp::nimber_power(x, e)));
        a *= b; CHECK(a.value() == xy);
    }
    THROWS(std::domain_error, cp::nimber_inverse(0));
    THROWS(std::domain_error, cp::Nimber(5) / cp::Nimber(0));
    THROWS(std::domain_error, cp::Nimber(0).inverse());
    CHECK(cp::nimber_power(0, 0) == 1 && cp::nimber_sqrt(0) == 0);
}

// ---- omega_rational ------------------------------------------------------------------------
using cp::BigRational;
using Poly = vector<BigRational>;
Poly trim(Poly p) { while (!p.empty() && !p.back()) p.pop_back(); return p; }
Poly mul(const Poly &a, const Poly &b) {
    if (a.empty() || b.empty()) return {};
    Poly c(a.size() + b.size() - 1);
    for (std::size_t i = 0; i < a.size(); ++i) for (std::size_t j = 0; j < b.size(); ++j) c[i + j] += a[i] * b[j];
    return trim(c);
}
Poly sub(Poly a, const Poly &b) {
    a.resize(std::max(a.size(), b.size()));
    for (std::size_t i = 0; i < b.size(); ++i) a[i] -= b[i];
    return trim(a);
}
Poly add(Poly a, const Poly &b) {
    a.resize(std::max(a.size(), b.size()));
    for (std::size_t i = 0; i < b.size(); ++i) a[i] += b[i];
    return trim(a);
}
struct Raw { Poly num, den; };  // unreduced value num/den, den != 0
Raw raw_of(const cp::OmegaRational &x) { return {x.numerator(), x.denominator()}; }
bool same_value(const Raw &a, const Raw &b) { return sub(mul(a.num, b.den), mul(b.num, a.den)).empty(); }
int raw_sign(const Raw &a) { return a.num.empty() ? 0 : a.num.back().sign() * a.den.back().sign(); }
Poly random_poly(int max_degree, bool nonzero) {
    for (;;) {
        Poly p(std::size_t(rand_int(0, max_degree + 1)));
        for (auto &c : p) c = chance(70) ? BigRational(rand_int(-4, 4)) : BigRational(rand_int(-9, 9), rand_int(1, 6));
        p = trim(p);
        if (!nonzero || !p.empty()) return p;
    }
}
void check_canonical(const cp::OmegaRational &x, const Raw &want) {
    const Raw got = raw_of(x);
    CHECK(same_value(got, want));
    CHECK(!got.den.empty() && got.den.back() == BigRational(1));
    CHECK(got.num.empty() || got.num.back());
    if (got.num.empty()) CHECK(got.den.size() == 1);
    const int dn = int(want.num.size()) - int(want.den.size());  // degree difference survives reduction
    CHECK(x.sign() == raw_sign(want) && bool(x) == (x.sign() != 0));
    CHECK(x.is_finite() == (want.num.empty() || dn <= 0) && x.is_infinitesimal() == (want.num.empty() || dn < 0));
    const auto part = x.standard_part();
    CHECK(bool(part) == x.is_finite());
    if (part) CHECK(*part == (!want.num.empty() && dn == 0 ? want.num.back() / want.den.back() : BigRational(0)));
    const auto outcome = x.outcome();
    CHECK(outcome == (x.sign() > 0 ? cp::PartizanOutcome::left_wins : x.sign() < 0 ? cp::PartizanOutcome::right_wins
                                                                                  : cp::PartizanOutcome::previous_wins));
}
void omegas() {
    for (int trial = 0; trial < 2500; ++trial) {
        const Raw ra{random_poly(3, false), random_poly(2, true)}, rb{random_poly(3, false), random_poly(2, true)};
        const cp::OmegaRational a(ra.num, ra.den), b(rb.num, rb.den);
        check_canonical(a, ra);
        check_canonical(b, rb);
        CHECK((a == b) == same_value(ra, rb) && (a != b) == !same_value(ra, rb));
        const Raw diff{sub(mul(ra.num, rb.den), mul(rb.num, ra.den)), mul(ra.den, rb.den)};
        CHECK((a < b) == (raw_sign(diff) < 0) && (a > b) == (raw_sign(diff) > 0) && (a <= b) == (raw_sign(diff) <= 0) &&
              (a >= b) == (raw_sign(diff) >= 0));
        check_canonical(a + b, {add(mul(ra.num, rb.den), mul(rb.num, ra.den)), mul(ra.den, rb.den)});
        check_canonical(a - b, diff);
        check_canonical(a * b, {mul(ra.num, rb.num), mul(ra.den, rb.den)});
        Poly negated = ra.num;
        for (auto &c : negated) c = -c;
        check_canonical(-a, {negated, ra.den});
        if (!rb.num.empty()) {
            check_canonical(a / b, {mul(ra.num, rb.den), mul(ra.den, rb.num)});
            CHECK((a * b) / b == a);
        } else {
            THROWS(std::domain_error, a / b);
        }
        CHECK((a + b) - b == a);
        cp::OmegaRational c = a;
        c += b; c -= b; CHECK(c == a);
    }
    THROWS(std::domain_error, cp::OmegaRational(Poly{BigRational(1)}, Poly{}));
    THROWS(std::domain_error, cp::OmegaRational(Poly{BigRational(1)}, Poly{BigRational(0), BigRational(0)}));
    const auto w = cp::OmegaRational::omega(), e = cp::OmegaRational::infinitesimal();
    CHECK(w.to_string() == "((1/1)*w^1)/((1/1))" && e.to_string() == "((1/1))/((1/1)*w^1)" && cp::OmegaRational().to_string() == "(0)/((1/1))");
    CHECK(w * e == cp::OmegaRational(1) && w > cp::OmegaRational(1000000) && e > cp::OmegaRational(0) && e < cp::OmegaRational(BigRational(1, 1000000)));
}
} // namespace

int main() {
    nims();
    dag_choices();
    graph_games();
    partizans();
    periodic();
    nimbers();
    omegas();
    std::cout << checks << " random oracle checks passed\n";
}

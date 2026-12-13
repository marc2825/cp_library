/* 新しい UI のページ（分野ごと）へ移した図解の一覧。作業単位でまとめた旧ページは、ここにあるモードを
 * 選択肢から外し、古い URL（旧ページ#モード）で開かれたら新しいページへ転送する。分野を移すたびに足す。
 * ブラウザでは window.MovedVisualizations、Node では module.exports（ブラウザテストが使う）。
 */
(function (root) {
  "use strict";
  // 新しいページ → {旧ページ: [モード]}
  const MOVED = {
    range_query: {
      b_1_6: ["sparse_dynamic_segtree", "rollback_segtree", "persistent_lazy_segtree", "sortable_segtree", "range_tree", "segtree_fractional_cascading", "dual_segtree_2d"],
      a_priority: ["dynamic_segtree", "dynamic_lazy_segtree", "range_actions", "fenwick_tree_2d", "segtree_2d"],
      advanced: ["beats"],
      data_structure_extensions: ["point_set_range_frequency", "dynamic_segtree_merge_split", "segment_tree_cover"],
      foundation_structures: ["monoid_catalog", "polynomial_add_sum"],
      data_structure_advanced: ["kinetic_segtree", "division_segment_tree_beats", "dynamic_wavelet_matrix", "dynamic_nearest_neighbor", "fenwick_tree_nd"],
    },
    union_find: {
      b_1_6: ["offline_dynamic_connectivity", "parallel_disjoint_set_union", "dynamic_disjoint_set_union", "additive_disjoint_set_union", "incremental_bridge_connectivity"],
      a_priority: ["partially_persistent_disjoint_set_union", "persistent_disjoint_set_union", "aggregate_disjoint_set_union", "bipartite_disjoint_set_union", "interval_disjoint_set_union", "merge_tree"],
      // advanced#connectivity は offline_query/offline_dynamic_connectivity.hpp の図解で、union_find の同じ図解へ転送する
      advanced: ["rollback", "connectivity"],
      data_structure_extensions: ["rollback_disjoint_set_union_with_data"],
      data_structure_advanced: ["group_potentialized_disjoint_set_union", "fully_dynamic_connectivity"],
      // b_7_11#merge_tree は a_priority#merge_tree と同じ tree/merge_tree.hpp（併合の木）の図解
      b_7_11: ["merge_tree"],
    },
    static_query: {
      b_1_6: ["weighted_wavelet_matrix", "wavelet_tree", "persistent_binary_trie", "priority_sum", "dynamic_bitset", "succinct_bit_vector", "linear_rmq", "sqrt_tree"],
      a_priority: ["disjoint_sparse_table", "binary_trie", "fast_set"],
      advanced: ["wavelet"],
      data_structure_extensions: ["static_range_mex", "range_majority"],
      data_structure_advanced: ["static_range_mode", "static_range_lis"],
    },
    ordered_structure: {
      b_1_6: ["splay_tree", "red_black_tree", "weight_balanced_tree", "lazy_balanced_bst", "persistent_balanced_bst", "skew_heap", "leftist_heap", "radix_heap", "erasable_priority_queue"],
      a_priority: ["treap", "rbst", "ordered_set", "lazy_reversible_treap", "persistent_stack", "persistent_queue"],
      advanced: ["persistent", "persistent-kth", "treap"],
      data_structure_extensions: ["double_ended_priority_queue", "persistent_leftist_heap"],
      data_structure_advanced: ["rbst_segment_tree", "dynamic_bit_vector", "finger_tree", "partially_retroactive_priority_queue", "persistent_lazy_rbst"],
    },
    offline_query: {
      b_1_6: ["rectangle_add_rectangle_sum", "rectangle_add_point_get", "kd_tree", "hilbert_order_mo", "static_range_count_distinct", "dynamic_rectangle_affine_sum"],
      a_priority: ["compressed_fenwick_tree_2d", "range_set", "offline_rmq", "rollback_mo", "mo_on_tree"],
      advanced: ["mo"],
      data_structure_extensions: ["segment_tree_over_time"],
      data_structure_advanced: ["static_range_inversions", "orthogonal_range_query"],
    },
    graph_basic: {
      graph_a: ["radix_heap_dijkstra", "dial_shortest_path", "dag_shortest_path", "johnson", "k_shortest_paths", "k_shortest_walks", "complement_bfs", "functional_graph"],
      graph_extensions: ["segment_tree_graph", "minimum_mean_cycle", "boruvka", "incremental_msf", "difference_constraints", "negative_cycle"],
      graph_advanced: ["few_weight_shortest_path", "shortest_nonzero_path", "minimum_diameter_spanning_tree"],
      b_7_11: ["directed_mst", "manhattan_mst", "shortest_directed_cycle", "shortest_undirected_cycle", "mst_sensitivity", "second_best_mst"],
      foundation_structures: ["csr_graph"],
      // b_21_25#manhattan_mst は計算幾何からの共通入口で、graph_basic#manhattan_mst と同じ関数（computational_geometry/manhattan_mst.hpp）
      b_21_25: ["manhattan_mst"],
    },
    graph_connectivity: {
      graph_a: ["block_cut_tree", "two_sat", "eulerian_trail"],
      graph_extensions: ["st_numbering", "unicyclic_decomposition"],
      graph_advanced: ["spqr_tree", "tree_decomposition", "cograph_canonical_form"],
      b_7_11: ["dominator_tree", "three_edge_connected_components", "cactus_decomposition", "chordal_graph", "tree_decomposition_width_2", "incremental_scc", "dag_reachability"],
    },
    graph_flow: {
      graph_a: ["lower_bound_flow", "project_selection"],
      graph_extensions: ["gomory_hu_tree", "bipartite_vertex_cover"],
      graph_advanced: ["rank_maximal_matching", "cost_scaling_b_flow", "dynamic_unit_flow", "general_weighted_matching"],
      b_7_11: ["push_relabel", "stoer_wagner", "dulmage_mendelsohn", "bipartite_edge_coloring", "maximum_weight_bipartite_matching", "min_cost_b_flow", "min_cost_circulation"],
    },
    graph_combinatorics: {
      graph_extensions: ["minimum_edge_cover", "degree_sequence", "dag_maximum_antichain", "vizing_edge_coloring", "min_cost_disjoint_paths"],
      graph_advanced: ["connected_graph_count", "strongly_connected_graph_count", "euler_circuit_count", "graph_isomorphism", "series_parallel_decomposition"],
      b_7_11: ["chromatic_polynomial", "count_four_cycles", "maximal_clique_enumeration", "steiner_tree", "dag_minimum_path_cover", "disjoint_paths", "graph_isomorphism_filter"],
      b_16_20: ["matrix_tree"],
    },
    tree: {
      graph_a: ["tree_hash"],
      tree_extensions: ["tree_center", "prufer_code", "rerooted_subtree", "dynamic_top_tree", "lazy_top_tree", "dynamic_subtree_aggregate", "fully_dynamic_tree_dp"],
      advanced: ["virtual", "sack", "lct"],
      b_7_11: ["static_top_tree", "link_cut_tree", "euler_tour_tree", "dynamic_rerooting", "tree_isomorphism", "tree_distance_distribution", "contour_query", "dynamic_tree_diameter"],
    },
    dp_optimization: {
      dp_extensions: ["frontier_dp", "bit_parallel_lcs", "myers_edit_distance", "exact_cover", "a_star", "ida_star", "bidirectional_search", "sat_solver",
        "knapsack_reconstruction", "optimal_solution_count", "monge_matrix_product", "weighted_slope_trick", "dynamic_finite_state_dp", "small_weight_knapsack"],
      b_12_15: ["min_plus_convolution", "monge_shortest_path", "monge_shortest_path_k_edges", "larsch", "online_offline_dp", "branch_bound_knapsack", "four_russians"],
      math_a: ["divide_conquer_dp", "knuth_optimization", "convex_hull_trick_dp", "li_chao_dp", "slope_trick", "aliens_trick"],
      advanced: ["lichao", "monotone", "smawk", "minplus"],
    },
    number_theory_basic: {
      number_theory_extensions: ["segmented_sieve", "multiplicative_order", "min_mod_linear", "floor_sum_polynomial", "batch_inversion", "discrete_log_table",
        "mod_kth_root", "gaussian_integer", "continued_fraction", "pell_equation", "sum_two_squares", "mod_sum_polynomial"],
      b_12_15: ["discrete_log", "mod_sqrt", "integer_kth_root", "mod_tetration", "quotient_enumeration", "linear_congruence", "lucas", "prime_count"],
      math_a: ["euler_phi", "mobius", "crt", "garner", "floor_sum", "primitive_root"],
      // 基本ユーティリティの整数 k 乗根と商の列挙は、同じヘッダ（basic_utility/）の図解が基本数論にある
      a_priority: ["quotient_enumeration"],
      b_1_6: ["integer_kth_root"],
    },
    number_theory_convolution: {
      number_theory_extensions: ["dirichlet_prefix_product", "dirichlet_inverse", "prime_sum", "min25_sieve", "multiplicative_summatory"],
      b_12_15: ["divisor_count_sum", "summatory_totient", "mertens", "prime_counting", "multiplicative_function_sum", "square_free_counting"],
      advanced: ["primality", "rho"],
    },
    combinatorics: {
      combinatorics_extensions: ["q_binomial", "bounded_monotone", "stirling_small_prime", "unlabeled_trees", "rsk", "young_tableaux", "hook_length", "combinatorial_transforms"],
      number_theory_extensions: ["prime_power_binomial", "large_factorial"],
      b_12_15: ["eulerian_numbers", "bernoulli_numbers", "narayana", "lagrange_inversion", "stirling_transform", "binomial_transform", "factorial_basis",
        "shift_sample_points", "binomial_prefix_sum"],
      math_a: ["stirling", "bell", "partition_numbers", "derangements", "burnside", "polya"],
    },
    convolution: {
      polynomial_extensions: ["wrap_convolution", "nimber_convolution", "transpose", "doubling", "rader", "bluestein", "ntt64", "avx2",
        "cyclic_tensor", "multiplicative", "middle"],
      b_16_20: ["relaxed_convolution", "gcd_lcm_convolution", "min_plus_convolution", "multidimensional_convolution", "convolution_large",
        "middle_product", "chirp_z"],
      transform_a: ["karatsuba", "fwht", "bitwise"],
      advanced: ["crt"],
    },
    fps: {
      polynomial_extensions: ["extended_gcd", "resultant", "factorization", "subset_sum", "prefix_sum", "projection", "roots", "composition",
        "fractional", "multivariate", "ode", "polynomial_matrix", "composed"],
      b_16_20: ["composition", "compositional_inverse", "sparse_fps", "online_fps", "polynomial_gcd", "polynomial_mod_pow", "subproduct_tree",
        "partial_fraction"],
    },
    linear_recurrence: {
      b_16_20: ["infer_nth", "p_recursive", "egf", "coefficient_extraction", "rational_generating_function", "polynomial_geometric_sum"],
      polynomial_extensions: ["holonomic", "reeds_sloane", "labelled", "recurrence_slice"],
    },
    set_function: {
      b_16_20: ["set_power_series", "sps_composition", "set_partition", "fast_subset_convolution"],
      polynomial_extensions: ["sps_projection", "online_subset", "intersection"],
      transform_a: ["ranked"],
      advanced: ["subset"],
    },
    linear_algebra: {
      linear_algebra_extensions: ["det_mod", "det_integer", "semiring", "pfaffian", "permanent", "smith", "hermite", "gf2", "extension", "frobenius",
        "hafnian", "charpoly"],
      transform_a: ["inverse", "gf2", "intersection", "charpoly"],
      b_16_20: ["sparse_matrix", "black_box", "wiedemann", "minimal_polynomial", "low_rank_update"],
    },
    string_algorithm: {
      string_extensions: ["subsequence", "lz77", "bwt", "fm_index", "semi_local", "borders", "sam_utilities", "deque_eertree", "online_z", "generalized_sam", "period_queries"],
      b_21_25: ["runs_enumeration", "suffix_tree", "wildcard_pattern_matching", "dynamic_rolling_hash", "minimum_rotation", "multi_string_compare", "palindrome_partition"],
      final_a: ["suffix_automaton", "lyndon", "common_substring", "hash_2d"],
      advanced: ["aho", "eertree"],
    },
    parsing: {
      search_parsing_extensions: ["expression_parser", "automata", "regex_nfa"],
    },
    computational_geometry: {
      geometry_extensions: ["rectangle_area", "rectangle_perimeter", "circle_tangents", "triangle_centers", "polygon_centroid", "circle_polygon_area",
        "circle_intersection_area", "circle_union_area", "planar_embedding", "rational_lattice", "origin_rectangle_union", "segment_arrangement",
        "convex_polygon_intersection", "robust_predicates", "triangle_point_count", "convex_farthest_neighbors", "polygon_union_area", "delaunay",
        "voronoi", "dynamic_convex_hull", "polygon_triangulation", "geometry3d"],
      b_21_25: ["minimum_enclosing_circle", "circle_intersection", "convex_layers", "minkowski_sum", "farthest_pair", "pick", "half_plane_intersection"],
    },
    combinatorial_optimization: {
      optimization_extensions: ["linear_program", "low_dimensional_lp", "matroid_union", "fractional_programming", "weighted_matroid_intersection",
        "base_polyhedron", "submodular_optimization", "integer_program"],
      b_21_25: ["matroid_intersection", "graphic_matroid", "partition_matroid", "maximum_weight_independent_set", "linear_matroid_parity"],
    },
    game_theory: {
      b_21_25: ["nimber", "graph_game", "partizan_game"],
      final_a: ["nim_product", "periodic_grundy"],
      optimization_extensions: ["omega_rational"],
    },
    heuristic_search: {
      search_parsing_extensions: ["undo_manager", "index_set", "tsp_neighborhood", "fast_annealing_acceptance", "delta_beam_search", "chokudai_search",
        "parallel_search", "distribution_sampling"],
      final_a: ["zobrist", "tabu", "beam_unique", "incremental"],
      b_21_25: ["multi_start_sa", "temperature_control", "parameter_tuning", "multi_armed_bandit", "neighborhood_manager"],
    },
    basic_utility: {
      foundation: ["static_modint", "dynamic_modint", "barrett_reduction", "montgomery_modint", "modint61", "fast_io", "safe_integer"],
      foundation_structures: ["seeded_hash", "hash_map"],
      foundation_tools: ["big_rational", "arena", "bit_operations", "grid", "rollback_array", "radix_sort"],
      // big_integer の 4 つのモードは、どれも basic_utility#big_integer の 1 つの図解にまとめた
      big_integer: ["parse", "arithmetic", "division", "gcd"],
      a_priority: ["cyclic_sequence", "interval_operations", "multiple_enumeration", "gray_code", "subset_pairs", "permutation_rank"],
      b_1_6: ["fractional_cascading", "stern_brocot_tree", "fraction_binary_search", "sqrt_decomposition", "nonmonotone_search", "range_set"],
      utility_search: ["two_pointers", "maximum_subarray", "dynamic_mex", "meet_in_the_middle", "permutation", "unimodal_search", "collection_hash",
        "permutation_tree", "parentheses", "integer_partitions", "set_partitions", "partial_persistent_search", "retroactive_operations", "special_integer_enumeration"],
    },
    development: {
      // 開発・検証ツールの 4 件（ci・stress・random・bundle）は同じフォルダの新しいページにしたので、移すのは実行・観察の 3 件だけ
      development_runtime: ["debug", "interactive", "benchmark"],
    },
  };
  // 移した先で名前を変えたモード（旧ページ → {旧モード: 新モード}）。同じ名前が別の構造を指していたものなど
  const RENAMED = {
    advanced: {persistent: "persistent_segment_tree", "persistent-kth": "persistent_order_statistics", treap: "implicit_treap",
      mo: "mo_with_updates", connectivity: "offline_dynamic_connectivity", virtual: "virtual_tree", sack: "dsu_on_tree", lct: "link_cut_tree",
      lichao: "li_chao_tree", monotone: "monotone_minima", minplus: "min_plus_convolution", crt: "convolution_mod",
      subset: "subset_convolution", aho: "aho_corasick"},
    // graph_extensions#boruvka の例は値の xor を重みにした完全グラフ（xor_minimum_spanning_tree）だった
    graph_extensions: {boruvka: "xor_minimum_spanning_tree"},
    // polynomial_extensions#middle は convolution/fast_middle_product.hpp（NTT の中間積）の図解
    polynomial_extensions: {wrap_convolution: "convolution_u64", nimber_convolution: "convolution_nimber", transpose: "transposed_convolution",
      doubling: "ntt_doubling", rader: "rader_fft", bluestein: "bluestein_fft", avx2: "ntt_avx2", cyclic_tensor: "multidimensional_cyclic_convolution",
      multiplicative: "multiplicative_convolution", middle: "fast_middle_product",
      // ここから fps。polynomial_extensions#composition は fps/fast_composition.hpp（b_16_20#composition は fps/composition.hpp で名前はそのまま）
      extended_gcd: "polynomial_extended_gcd", resultant: "polynomial_resultant", factorization: "polynomial_factorization",
      subset_sum: "sharp_p_subset_sum", prefix_sum: "polynomial_prefix_sum", projection: "power_projection", roots: "polynomial_roots",
      composition: "fast_composition", fractional: "fractional_linear_transform", multivariate: "multivariate_fps", ode: "differential_equation",
      composed: "composed_polynomial",
      // ここから linear_recurrence。polynomial_extensions#labelled は linear_recurrence/combinatorial_composition.hpp の図解
      labelled: "combinatorial_composition",
      // ここから set_function。図解の名前をヘッダの名前にそろえる
      sps_projection: "sps_power_projection", online_subset: "online_subset_convolution", intersection: "intersection_convolution"},
    // transform_a の gf2 / charpoly は linear_algebra_extensions の同じ名前とは別のヘッダ（gf2_gauss / characteristic_polynomial）
    transform_a: {bitwise: "bitwise_convolution", ranked: "ranked_zeta_transform",
      gf2: "gf2_gauss", intersection: "space_intersection", charpoly: "characteristic_polynomial"},
    // linear_algebra_extensions#charpoly は linear_algebra/characteristic_polynomial_fast.hpp の図解
    linear_algebra_extensions: {det_mod: "determinant_any_mod", det_integer: "determinant_integer", semiring: "semiring_matrix",
      smith: "smith_normal_form", hermite: "hermite_normal_form", gf2: "gf2_polynomial", extension: "finite_extension_field",
      frobenius: "frobenius_normal_form", charpoly: "characteristic_polynomial_fast"},
    // b_16_20#matrix_tree は graph_combinatorics/matrix_tree.hpp（linear_algebra/matrix_tree.hpp はその転送）の図解
    b_16_20: {matrix_tree: "trees"},
    // 図解の名前をヘッダの名前にそろえる（string_extensions の S-01〜S-23、final_a の 3 件）
    string_extensions: {subsequence: "subsequence_automaton", lz77: "lempel_ziv", bwt: "burrows_wheeler", semi_local: "semi_local_lcs", borders: "border_tree",
      sam_utilities: "suffix_automaton_utilities", deque_eertree: "double_ended_eertree", generalized_sam: "generalized_suffix_automaton", period_queries: "substring_period"},
    // final_a の探索の 4 件もヘッダの名前にそろえる
    big_integer: {parse: "big_integer", arithmetic: "big_integer", division: "big_integer", gcd: "big_integer"},
    final_a: {lyndon: "lyndon_factorization", common_substring: "longest_common_substring", hash_2d: "rolling_hash_2d",
      zobrist: "zobrist_hash", tabu: "tabu_search", beam_unique: "beam_search_unique", incremental: "incremental_score"},
  };
  // 移した先のページの名前（旧ページがすべて移ったときの案内に使う）
  const NAMES = {range_query: "区間クエリ", union_find: "Union-Find", static_query: "静的クエリ・順序統計・集合管理",
    ordered_structure: "平衡二分探索木・永続データ構造", offline_query: "オフラインクエリ・二次元データ構造",
    graph_basic: "グラフの探索・最短路・全域木", graph_connectivity: "グラフの連結性・分解", graph_flow: "フロー・マッチング",
    graph_combinatorics: "グラフの組合せ構造・数え上げ", tree: "木", dp_optimization: "動的計画法・DP最適化",
    number_theory_basic: "基本数論", number_theory_convolution: "高度な数論", combinatorics: "組合せ論", convolution: "畳み込み",
    fps: "多項式・形式的冪級数", linear_recurrence: "線形漸化式・母関数", set_function: "集合関数",
    linear_algebra: "線形代数", string_algorithm: "文字列アルゴリズム", parsing: "構文解析",
    computational_geometry: "計算幾何", combinatorial_optimization: "組合せ最適化", game_theory: "ゲーム理論",
    heuristic_search: "探索・ヒューリスティック", basic_utility: "基本ユーティリティ",
    development: "開発補助・テスト・検証"};
  const table = {};
  for (const [target, pages] of Object.entries(MOVED)) {
    for (const [page, modes] of Object.entries(pages)) for (const mode of modes) (table[page] = table[page] || {})[mode] = target;
  }
  const api = {
    MOVED, RENAMED, NAMES,
    /** 旧ページ page のモード mode を移した先のページ。移していなければ null。 */
    target(page, mode) { return (table[page] && table[page][mode]) || null; },
    /** 移した先でのモード名（名前を変えていなければ同じ）。 */
    renamed(page, mode) { return (RENAMED[page] && RENAMED[page][mode]) || mode; },
    /** 旧ページに残すモードかどうか。 */
    kept(page, mode) { return !api.target(page, mode); },
    /** いまの URL が移したモードなら新しいページへ転送して true を返す。 */
    redirect(page) {
      if (typeof root.location === "undefined") return false;
      let mode = root.location.hash.slice(1);
      try { mode = decodeURIComponent(mode); } catch { /* そのまま使う */ }
      const target = api.target(page, mode);
      if (!target) return false;
      root.location.replace(`../${target}/index.html#${encodeURIComponent(api.renamed(page, mode))}`);
      return true;
    },
  };
  if (typeof module === "object" && module.exports) module.exports = api;
  else root.MovedVisualizations = api;
})(typeof globalThis !== "undefined" ? globalThis : this);

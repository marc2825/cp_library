"use strict";
// 基本ユーティリティ（basic_utility）のページの 43 件を確かめる。
// ・作業中に C++（basic_utility/*.hpp を読み込むドライバ 5 本）で出した値（下の CPP）と比べる。作業中は同じ比較を乱択入力で
//   約 3 万件（例外・境界値・HashMap のスロットの順・strtod の丸めを含む）行い、すべて一致した。C++ の出力で「*」の所は
//   C++ でも決まらない値（未規定の順など）で、比べない。
// ・素朴な別実装と乱択で比べる：BigInt での剰余・多倍長整数・有理数、Gray 符号・部分集合の組・倍数・分割の総当たり、
//   順列の番号、最大部分配列・半分全列挙・しゃくとり法の総当たり、区間の集合・動的 MEX・循環列・平方分割・基数ソートの素朴な実装、
//   HashMap と std::map の比較、集合のハッシュの一致と多重集合の一致、Arena の値と容量、グリッドの回転、整数の読み取り。
// ・ページの例をすべて動かし、入力の誤り、手順の形（文字・図の状態・表の幅）、同じ入力なら同じ手順になることを確かめる。
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const V = "../../visualizations/";
const DIR = V + "basic_utility/";
global.NTModular = require(V + "number_theory_basic/modular_model.js");
global.LongDouble = require(V + "numerical_analysis/long_double.js");
for (const [name, file] of [["BUModint", "modint"], ["BUEnumeration", "enumeration"], ["BUSearch", "search"], ["BUStructure", "structure"], ["BUMemory", "memory"]])
  global[name] = require(DIR + file + "_model.js");
global.Figures = {};
let page;
global.Viewer = {start: p => { page = p; }};
global.location = {hash: ""};
global.history = {replaceState() {}};
require(DIR + "app.js");

// ---- ページの形 ------------------------------------------------------------------------------------------------------
const GROUPS = {"剰余と多倍長": 9, "ビット・列挙": 10, "探索": 8, "区間・列・データ構造": 10, "ハッシュ・メモリ・入出力": 6};
assert.equal(page.modes.length, 43);
assert.equal(new Set(page.modes.map(m => m.id)).size, 43);
assert.equal(page.folder, "basic_utility");
assert.equal(page.defaultMode, "static_modint");
for (const [g, n] of Object.entries(GROUPS)) assert.equal(page.modes.filter(m => m.menuGroup === g).length, n, g);
const byId = Object.fromEntries(page.modes.map(m => [m.id, m]));
const pageDir = path.join(__dirname, DIR);
const entries = JSON.parse(fs.readFileSync(path.join(__dirname, V, "entries.json"), "utf8")).entries;
const listed = entries.filter(e => e.page === "basic_utility");
assert.deepEqual(listed.map(e => e.mode).sort(), page.modes.map(m => m.id).sort(), "entries.json lists every mode once");
for (const m of page.modes) {
  assert.ok(m.title && m.keywords && m.points && m.points.length, `${m.id}: title, keywords, points`);
  for (const link of [m.doc, m.source]) assert.ok(fs.existsSync(path.join(pageDir, link)), `${m.id}: ${link}`);
  assert.ok(m.examples.length >= 2, `${m.id}: examples`);
  for (const ex of m.examples) for (const k of Object.keys(ex.input)) assert.ok(m.fields.some(f => f.key === k), `${m.id} ${ex.name}: field ${k}`);
  for (const f of m.fields) assert.ok(f.type === "string" || f.type === "choice", `${m.id}: field type ${f.type}`);
}

// ---- 手順の形 --------------------------------------------------------------------------------------------------------
const STRIP_STATES = new Set(["", "now", "changed", "later", "pending", "outside"]);
const GEO_STATES = new Set(["", undefined, "now", "changed", "mark", "dashed", "muted"]);
let runs = 0, steps = 0;
function checkSteps(id, out) {
  assert.ok(out.steps.length >= 1, `${id}: steps`);
  for (const step of out.steps) {
    assert.ok(step.title && step.detail, `${id}: title and detail (${step.title})`);
    // 「∞・NaN・範囲外」のように NaN を説明する文はよい
    assert.ok(!/undefined|(^|[^・])NaN|\[object/.test(step.title + step.detail + JSON.stringify(step.state || {})), `${id}: text ${step.title} ${step.detail}`);
    assert.ok((step.panels || []).length, `${id}: a figure (${step.title})`);
    for (const panel of step.panels || []) {
      assert.ok(panel.title, `${id}: panel title (${step.title})`);
      if (panel.columns) for (const row of panel.rows) assert.equal(row.length, panel.columns.length, `${id}: table row width (${panel.title})`);
      if (panel.columns && panel.hot) for (const r of panel.hot) assert.ok(Number.isInteger(r) && r >= 0 && r < panel.rows.length, `${id}: table hot ${r} (${panel.title})`);
      if (panel.strip) {
        if (panel.hot) for (const i of panel.hot) assert.ok(i >= 0 && i < panel.strip.length, `${id}: strip hot ${i} (${panel.title})`);
        if (panel.labels) assert.equal(panel.labels.length, panel.strip.length, `${id}: strip labels (${panel.title})`);
        if (panel.states) for (const st of panel.states) assert.ok(STRIP_STATES.has(st || ""), `${id}: strip state ${st} (${panel.title})`);
      }
      if (panel.grid) {
        assert.ok(panel.grid.every(r => r.length === panel.grid[0].length), `${id}: grid width (${panel.title})`);
        if (panel.hot) for (const [r, c] of panel.hot) assert.ok(r >= 0 && r < panel.grid.length && c >= 0 && c < panel.grid[0].length, `${id}: grid hot (${panel.title})`);
      }
      if (panel.geo) {
        for (const p of panel.geo.points || []) { assert.ok([p.x, p.y].every(Number.isFinite), `${id}: point (${panel.title})`); assert.ok(GEO_STATES.has(p.state), `${id}: geo state ${p.state}`); }
        for (const g of panel.geo.segments || []) { assert.ok([g.x1, g.y1, g.x2, g.y2].every(Number.isFinite), `${id}: segment (${panel.title})`); assert.ok(GEO_STATES.has(g.state), `${id}: geo state ${g.state}`); }
      }
    }
    steps++;
  }
  runs++;
  return out;
}
// 欄の値は文字列。trim = true でページと同じく前後の空白を落とす（C++ との比較は前後の空白も意味のある文字列のまま渡す）
const fieldValues = (id, input, trim = true) => Object.fromEntries(byId[id].fields.map(f => { const v = String(input[f.key] === undefined ? "" : input[f.key]); return [f.key, trim ? v.trim() : v]; }));
const trimmed = (id, input) => fieldValues(id, input);
const run = (id, input, trim = true) => checkSteps(id, byId[id].run(fieldValues(id, input, trim)));
const kindOf = e => { if (e.kind) return e.kind; const m = /C\+\+ は (\w+) を投げます/.exec(e.message); if (!m) throw e; return m[1]; };
const raw = (id, input, trim = true) => { try { return run(id, input, trim).raw; } catch (e) { return `throw ${kindOf(e)}`; } };

// ---- C++ の出力（ドライバで記録）。[モード, 入力, C++ の出力] --------------------------------------------------------
const CPP = [
  ["barrett_reduction",{"mod":"0","values":"8183760344554183695 100650 0 10261656667623974913","a":"2420435635","b":"3708686331"},"throw invalid_argument"],
  ["barrett_reduction",{"mod":"0","values":"0 162511 694801268068 0","a":"3113928461","b":"94747438"},"throw invalid_argument"],
  ["barrett_reduction",{"mod":"0","values":"10731","a":"1058479915","b":"2197174286"},"throw invalid_argument"],
  ["montgomery_modint",{"mod":"2","a":"12050098198408535456","b":"7323451449270643312","base":"18446744073709551615","exponent":"97"},"throw invalid_argument"],
  ["montgomery_modint",{"mod":"2","a":"-20","b":"-8631619321663655090","base":"-10","exponent":"20"},"throw invalid_argument"],
  ["big_integer",{"a":"-","base":"16","b":"-356"},"throw invalid_argument"],
  ["big_integer",{"a":"+","base":"10","b":"573"},"throw invalid_argument"],
  ["big_rational",{"a":"/3","b":"344505160188071405186526"},"throw invalid_argument"],
  ["big_rational",{"a":"-3023439028718428698/0","b":"-9/-4"},"throw domain_error"],
  ["big_rational",{"a":"6/-28","b":"12/0"},"throw domain_error"],
  ["static_modint",{"mod":"3","a":"-14","b":"9223372036854775807","exponent":"71"},"1 1 2 0 1 1 1 1"],
  ["static_modint",{"mod":"3","a":"-8562958292718222370","b":"-7009157838490419105","exponent":"51"},"2 0 2 2 0 2 none domain_error"],
  ["static_modint",{"mod":"30","a":"-1125697147463886580","b":"-3","exponent":"-9"},"20 27 17 23 0 invalid_argument none domain_error"],
  ["static_modint",{"mod":"65536","a":"4294967295","b":"1","exponent":"96"},"65535 1 0 65534 65535 1 1 65535"],
  ["static_modint",{"mod":"1","a":"4346348227414863633","b":"12576413213512882878","exponent":"10999703512802663029"},"0 0 0 0 0 0 0 0"],
  ["static_modint",{"mod":"4294967291","a":"-6847399266602356581","b":"17","exponent":"63"},"2344825290 17 2344825307 2344825273 1207324311 45418375 3284386752 1653801708"],
  ["static_modint",{"mod":"30","a":"5569841192844967522","b":"-6491909148239367710","exponent":"-8"},"22 10 2 12 10 invalid_argument none domain_error"],
  ["static_modint",{"mod":"2147483647","a":"6232385585792622807","b":"0","exponent":"91"},"493544495 0 493544495 493544495 0 1856756452 none domain_error"],
  ["static_modint",{"mod":"1","a":"14","b":"15861206582810946154","exponent":"94"},"0 0 0 0 0 0 0 0"],
  ["dynamic_modint",{"modA":"506","modB":"1036378030","next":"506","value":"-7706499867494944153","exponent":"7"},"341 429 341483573 ok logic_error 341"],
  ["dynamic_modint",{"modA":"205","modB":"3762481973","next":"912","value":"-735334566295278327","exponent":"2"},"133 59 3220531937 ok logic_error 393"],
  ["dynamic_modint",{"modA":"3853645566","modB":"405","next":"157","value":"5","exponent":"96"},"5 1070935921 100 ok logic_error 5"],
  ["dynamic_modint",{"modA":"2352144125","modB":"439","next":"2352144125","value":"4313953316971884269","exponent":"-8"},"2132382519 invalid_argument invalid_argument ok logic_error 2132382519"],
  ["dynamic_modint",{"modA":"664118664","modB":"341","next":"564","value":"-15","exponent":"90"},"664118649 253875513 1 ok logic_error 549"],
  ["dynamic_modint",{"modA":"282","modB":"595","next":"0","value":"0","exponent":"35"},"0 0 0 invalid_argument 0 0"],
  ["dynamic_modint",{"modA":"36","modB":"902502409","next":"975","value":"-3","exponent":"13"},"33 9 900908086 ok logic_error 972"],
  ["dynamic_modint",{"modA":"3573989680","modB":"1795115840","next":"0","value":"11798747230780187971","exponent":"-3"},"274787091 invalid_argument invalid_argument invalid_argument 274787091 274787091"],
  ["dynamic_modint",{"modA":"562","modB":"878543057","next":"562","value":"1","exponent":"32"},"1 1 1 ok logic_error 1"],
  ["barrett_reduction",{"mod":"2147483648","values":"664648527562 1309965025280","a":"2597061136","b":"2990857300"},"* 1076080330 0 1224109376"],
  ["barrett_reduction",{"mod":"1","values":"18446744073709551615 18446744073709551615 101483497","a":"4181985496","b":"2112799901"},"* 0 0 0 0"],
  ["barrett_reduction",{"mod":"4273968967","values":"3172635949460654897","a":"2114034100","b":"1050109771"},"* 4273968966 3947888067"],
  ["barrett_reduction",{"mod":"35","values":"25410 365413562982121 17781071774545280650","a":"3566830717","b":"2862494108"},"* 0 31 15 31"],
  ["barrett_reduction",{"mod":"1","values":"16302192972985898008 79125780","a":"961061572","b":"325149208"},"* 0 0 0"],
  ["barrett_reduction",{"mod":"1","values":"139417 976 2","a":"3280189523","b":"456279836"},"* 0 0 0 0"],
  ["montgomery_modint",{"mod":"459744810240451923","a":"-8466683341693670189","b":"321","base":"-11","exponent":"-7"},"* 56951664091474696 425081236686720826 281844590325877132 351436573985752419 * * 362130687477982464 205965457883638107 *"],
  ["montgomery_modint",{"mod":"4611686018427387905","a":"-18","b":"11797166562714032459","base":"4294967295","exponent":"10483249271563970930"},"* 4611686018427387901 16 72 3539879951845137119 2573794525859256631 2037891492568131238 845765124770962528 4400244737234647273 413505143602355385"],
  ["montgomery_modint",{"mod":"998244353","a":"12353933057375341154","b":"14","base":"-6542033576211742238","exponent":"10"},"* 932051910 299560064 768945966 71550151 338326324 338326296 782799994 743590928 970964698"],
  ["montgomery_modint",{"mod":"50841","a":"-4","b":"-1","base":"-1335786931949124432","exponent":"50"},"* 1402 33646 45233 49439 * * 5608 4 *"],
  ["montgomery_modint",{"mod":"5","a":"12","b":"-10","base":"129105321419851453","exponent":"57"},"* 1 1 2 0 * * 0 0 *"],
  ["montgomery_modint",{"mod":"4611686018427387905","a":"-4060066307847773756","b":"-5766639878716249674","base":"8","exponent":"6"},"* 4611686018427387901 16 2405207176108931309 8129422728059171 4008351868718140285 1706573570868475918 107357856614095859 3431925049667016964 262144"],
  ["montgomery_modint",{"mod":"2850601638237507937","a":"365143360300774934","b":"639518604","base":"1731260488","exponent":"99"},"* 1343134244284503994 2523818648190487315 614529471755704606 2368471804328779066 * * 418073156117523872 2207059268663134641 *"],
  ["modint61",{"text":"~ba","base":"-6435842385764571944","ranges":"1 3 2 3","a":"9223372036854775807","b":"-6"},"1570117361500602069 98 0 2305843009213693933"],
  ["modint61",{"text":"bb aa~","base":"14575092958044051565","ranges":"2 6 5 5","a":"2305843009213693952","b":"5"},"360445573594297128 0 0 5"],
  ["modint61",{"text":"acabcc~a","base":"-9223372036854775808","ranges":"1 3 4 5","a":"6089366416145379357","b":"7"},"2305843009213693649 100 0 1120390747171164381"],
  ["modint61",{"text":"~c","base":"-4877139699914766547","ranges":"0 0 1 1","a":"79","b":"2305843009213693952"},"0 0 1 79"],
  ["modint61",{"text":"","base":"2305843009213693951","ranges":"0 0 0 0","a":"-6182163257899970184","b":"8941718224486534022"},"0 0 1 679455051881436880"],
  ["modint61",{"text":"a~c  ","base":"4294967296","ranges":"4 4 5 5","a":"359945","b":"11"},"0 0 1 3959395"],
  ["modint61",{"text":"a","base":"-9223372036854775808","ranges":"1 1 1 1","a":"9","b":"3"},"0 0 1 27"],
  ["modint61",{"text":"aaaaa~bca","base":"-1568964880513611086","ranges":"1 7 0 6","a":"-7","b":"0"},"1889574157650176062 1272695508271018564 0 0"],
  ["modint61",{"text":"aaa~ ","base":"-7103819027774636003","ranges":"4 5 5 5","a":"152006","b":"401"},"33 0 0 60954406"],
  ["safe_integer",{"type":"int8","a":"-6","b":"-17","limit":"5","infinity":"9"},"-23 11 102 -23 11 102 0 1 invalid_argument invalid_argument invalid_argument"],
  ["safe_integer",{"type":"int8","a":"-1","b":"101","limit":"4","infinity":"0"},"100 -102 -101 100 -102 -101 -1 0 invalid_argument invalid_argument invalid_argument"],
  ["safe_integer",{"type":"int32","a":"-5","b":"-1791162928","limit":"258623063","infinity":"1073741824"},"-1791162933 1791162923 nullopt -1791162933 1791162923 2147483647 0 1 invalid_argument invalid_argument invalid_argument"],
  ["safe_integer",{"type":"int128","a":"6","b":"170141183460469231731687303715884105726","limit":"-2","infinity":"-3"},"nullopt -170141183460469231731687303715884105720 nullopt 170141183460469231731687303715884105727 -170141183460469231731687303715884105720 170141183460469231731687303715884105727 0 1 invalid_argument invalid_argument invalid_argument"],
  ["safe_integer",{"type":"int8","a":"-4","b":"9","limit":"-2","infinity":"126"},"5 -13 -36 5 -13 -36 -1 0 invalid_argument invalid_argument invalid_argument"],
  ["safe_integer",{"type":"int16","a":"11","b":"0","limit":"-13736","infinity":"-32768"},"11 11 0 11 11 0 invalid_argument invalid_argument invalid_argument invalid_argument invalid_argument"],
  ["safe_integer",{"type":"int8","a":"9","b":"63","limit":"10","infinity":"-5"},"72 -54 nullopt 72 -54 127 0 1 0 0 invalid_argument"],
  ["safe_integer",{"type":"uint8","a":"10","b":"58","limit":"2","infinity":"128"},"68 nullopt nullopt 68 0 255 0 1 0 0 68"],
  ["safe_integer",{"type":"uint16","a":"0","b":"0","limit":"11","infinity":"10"},"0 0 0 0 0 0 invalid_argument invalid_argument 1 1 0"],
  ["big_integer",{"a":"2863703865844094823223323994643017224159","base":"10","b":"25"},"2863703865844094823223323994643017224159 86a694d7e509fbe2f36baadfd08a7cfdf 25 2863703865844094823223323994643017224184 2863703865844094823223323994643017224134 71592596646102370580583099866075430603975 114548154633763792928932959785720688966 9 1 71592596646102370580583099866075430603975"],
  ["big_integer",{"a":"4311061131972046255517903030","base":"10","b":"0"},"4311061131972046255517903030 dee06b4400642a240b0a8b6 0 4311061131972046255517903030 4311061131972046255517903030 0 domain_error domain_error 4311061131972046255517903030 0"],
  ["big_integer",{"a":"-0xb6dBC7a25aC","base":"16","b":"694"},"-12565941462444 -b6dbc7a25ac 694 -12565941461750 -12565941463138 -8720763374936136 -18106543894 -8 2 4360381687468068"],
  ["big_integer",{"a":"079376299639910898769919834041648","base":"10","b":"591"},"79376299639910898769919834041648 3e9dea8288896866448305bad30 591 79376299639910898769919834042239 79376299639910898769919834041057 46911393087187341173022621918613968 134308459627598813485481952693 85 1 46911393087187341173022621918613968"],
  ["big_integer",{"a":"8743319321386","base":"10","b":"-08052726778600310204520069"},"8743319321386 7f3b6713b2a -8052726778600310204520069 -8052726778591566885198683 8052726778609053523841455 -70407561633178534084313500558897895634 0 8743319321386 1 70407561633178534084313500558897895634"],
  ["big_integer",{"a":"984","base":"10","b":"7222228"},"984 3d8 7222228 7223212 -7221244 7106672352 0 984 4 1776668088"],
  ["big_integer",{"a":"fFBe57aD2C3BeEADc0e6aDcCD1ADE","base":"16","b":"586"},"82993518949724753829798575204014814 ffbe57ad2c3beeadc0e6adccd1ade 586 82993518949724753829798575204015400 82993518949724753829798575204014228 48634202104538705744261965069552681004 141627165443216303463820094204803 256 2 24317101052269352872130982534776340502"],
  ["big_rational",{"a":"-25/10","b":"10/-254642310399353223"},"-5/2 -10/254642310399353223 -1273211551996766135/509284620798706446 -1273211551996766095/509284620798706446 25/254642310399353223 254642310399353223/4 1 0"],
  ["big_rational",{"a":"-37064399774531895/2128930","b":"-4/-24"},"-7412879954906379/425786 1/6 -11119319932253122/638679 -11119319932466015/638679 -2470959984968793/851572 -22238639864719137/212893 1 0"],
  ["big_rational",{"a":"-24/3","b":"91713998727373093696/25"},"-8/1 91713998727373093696/25 91713998727373093496/25 -91713998727373093896/25 -733711989818984749568/25 -25/11464249840921636712 1 0"],
  ["big_rational",{"a":"107753/-6","b":"577207589242252894517038/-11"},"-107753/6 -577207589242252894517038/11 -3463245535453517368287511/66 3463245535453517365916945/66 31097924681810238071447197807/33 1185283/3463245535453517367102228 0 0"],
  ["big_rational",{"a":"30/14","b":"9/-20"},"15/7 -9/20 237/140 363/140 -27/28 -100/21 0 0"],
  ["big_rational",{"a":"-23/-826276559","b":"-23/1858919"},"23/826276559 -23/1858919 -18961605720/1535981194779721 19047115994/1535981194779721 -529/1535981194779721 -1858919/826276559 0 0"],
  ["binary_rational",{"x":"0.382187803329190913","r":"86/61"},"14100241192213648231/36893488147419103232 13003442543762470811p-63 14100241192213648224p-65"],
  ["binary_rational",{"x":"0.748247092663208911","r":"7/45"},"6901361311127725349/9223372036854775808 11477974090308165450p-66 13802722622255450696p-64"],
  ["binary_rational",{"x":"nan","r":"-21420921825278749456573673268561928424910270044828494107036802506613938406054693518714360362408862040044690/114094387724970636589193332334679985707029940481072"},"invalid_argument -17655678318354370386p123 invalid_argument"],
  ["binary_rational",{"x":"-0","r":"5/92"},"0/1 16040647020617001405p-68 0"],
  ["binary_rational",{"x":"7","r":"52/120649626305873265159680281525007389538370454730052820266733457382657601970797498017877207577801177811738976931451027026"},"7/1 10024561818050264086p-453 16140901064495857664p-61"],
  ["binary_rational",{"x":"5460518318126456595","r":"53/84"},"5460518318126456595/1 11639017094126264710p-64 10921036636252913184p-1"],
  ["binary_rational",{"x":"7887253241533299440","r":"9580775050989326498630523096931254457153953460821203783493336742350933197260973770657038595474581891546666028324158528671/46"},"7887253241533299440/1 11902940306513690618p333 15774506483066598880p-1"],
  ["binary_rational",{"x":"nan","r":"40/6"},"invalid_argument 15372286728091293013p-61 invalid_argument"],
  ["binary_rational",{"x":"3.593e226","r":"79/50"},"35930000000000000001073566625894899976786476952065180159153493120626033337269541354353157901541522838688037700554268428995905749843168453875633972766256276072371148128797723734768388911236260630125880795707584180347560454520832/1 14572927818230545777p-63 13989113851286546936p689"],
  ["bit_operations",{"value":"1048568","n":"-1","k":"0"},"throw invalid_argument"],
  ["bit_operations",{"value":"4","n":"5","k":"-1"},"throw invalid_argument"],
  ["bit_operations",{"value":"18446744073709551552","n":"65","k":"1"},"throw invalid_argument"],
  ["special_integer_enumeration",{"function":"products","first":"0","last":"18446744073709551615","factors":"1 8","limit":"174"},"throw invalid_argument"],
  ["special_integer_enumeration",{"function":"palindromes","first":"474747034878077","last":"0","limit":"103"},"throw invalid_argument"],
  ["special_integer_enumeration",{"function":"products","first":"0","last":"18446744073709551615","factors":"0 4 1","limit":"33"},"throw invalid_argument"],
  ["permutation",{"p":"2 0","q":"1 0","exponent":"3300309030407772960"},"throw invalid_argument"],
  ["permutation",{"p":"2 1","q":"0 1","exponent":"-7439284143808974976"},"throw invalid_argument"],
  ["permutation",{"p":"0 1 0","q":"0 1 2","exponent":"-6224361964863496436"},"throw invalid_argument"],
  ["bit_operations",{"value":"1","n":"3","k":"1"},"0 0 1 2 1 2 4"],
  ["bit_operations",{"value":"9223372036854775808","n":"34","k":"3"},"63 63 1 nullopt 7 11 13 14 19 21 22 25 26 28 35 37 38 41 42 44 49 50 52 56 67 69 70 73 74 76 81 82 84 88 97 98 100 104 112 131 133 134 137 138 140 145 146 148 152 161 162 164 168 176 193 194 196 200 208 224 259 261 262 265 266 268 273 274 more"],
  ["bit_operations",{"value":"9223372036854775808","n":"58","k":"2"},"63 63 1 nullopt 3 5 6 9 10 12 17 18 20 24 33 34 36 40 48 65 66 68 72 80 96 129 130 132 136 144 160 192 257 258 260 264 272 288 320 384 513 514 516 520 528 544 576 640 768 1025 1026 1028 1032 1040 1056 1088 1152 1280 1536 2049 2050 2052 2056 2064 2080 2112 2176 2304 more"],
  ["bit_operations",{"value":"1","n":"35","k":"4"},"0 0 1 2 15 23 27 29 30 39 43 45 46 51 53 54 57 58 60 71 75 77 78 83 85 86 89 90 92 99 101 102 105 106 108 113 114 116 120 135 139 141 142 147 149 150 153 154 156 163 165 166 169 170 172 177 178 180 184 195 197 198 201 202 204 209 210 212 more"],
  ["bit_operations",{"value":"10742335514608570363","n":"24","k":"2"},"63 0 34 10742335514608570365 3 5 6 9 10 12 17 18 20 24 33 34 36 40 48 65 66 68 72 80 96 129 130 132 136 144 160 192 257 258 260 264 272 288 320 384 513 514 516 520 528 544 576 640 768 1025 1026 1028 1032 1040 1056 1088 1152 1280 1536 2049 2050 2052 2056 2064 2080 2112 2176 2304 more"],
  ["bit_operations",{"value":"1","n":"27","k":"1"},"0 0 1 2 1 2 4 8 16 32 64 128 256 512 1024 2048 4096 8192 16384 32768 65536 131072 262144 524288 1048576 2097152 4194304 8388608 16777216 33554432 67108864"],
  ["gray_code",{"bits":"1","x":"15343148874796004093"},"0 1 | 13734633963915660163 11004157664354345814"],
  ["gray_code",{"bits":"1","x":"272"},"0 1 | 408 480"],
  ["gray_code",{"bits":"6","x":"9223372036854775808"},"0 1 3 2 6 7 5 4 12 13 15 14 10 11 9 8 24 25 27 26 30 31 29 28 20 21 23 22 18 19 17 16 48 49 51 50 54 55 53 52 60 61 63 62 58 59 57 56 40 41 43 42 46 47 45 44 36 37 39 38 34 35 33 32 | 13835058055282163712 18446744073709551615"],
  ["gray_code",{"bits":"5","x":"85"},"0 1 3 2 6 7 5 4 12 13 15 14 10 11 9 8 24 25 27 26 30 31 29 28 20 21 23 22 18 19 17 16 | 127 102"],
  ["gray_code",{"bits":"4","x":"9919082254918742725"},"0 1 3 2 6 7 5 4 12 13 15 14 10 11 9 8 | 14804594906834144167 17382433854353398918"],
  ["gray_code",{"bits":"0","x":"9223372036854775808"},"0 | 13835058055282163712 18446744073709551615"],
  ["gray_code",{"bits":"3","x":"9223372036854775808"},"0 1 3 2 6 7 5 4 | 13835058055282163712 18446744073709551615"],
  ["gray_code",{"bits":"3","x":"298"},"0 1 3 2 6 7 5 4 | 447 460"],
  ["gray_code",{"bits":"0","x":"9223372036854775808"},"0 | 13835058055282163712 18446744073709551615"],
  ["subset_pairs",{"n":"1"},"3 0:0 1:1 1:0"],
  ["subset_pairs",{"n":"3"},"27 0:0 1:1 1:0 2:2 2:0 3:3 3:2 3:1 3:0 4:4 4:0 5:5 5:4 5:1 5:0 6:6 6:4 6:2 6:0 7:7 7:6 7:5 7:4 7:3 7:2 7:1 7:0"],
  ["subset_pairs",{"n":"2"},"9 0:0 1:1 1:0 2:2 2:0 3:3 3:2 3:1 3:0"],
  ["subset_pairs",{"n":"1"},"3 0:0 1:1 1:0"],
  ["subset_pairs",{"n":"0"},"1 0:0"],
  ["subset_pairs",{"n":"3"},"27 0:0 1:1 1:0 2:2 2:0 3:3 3:2 3:1 3:0 4:4 4:0 5:5 5:4 5:1 5:0 6:6 6:4 6:2 6:0 7:7 7:6 7:5 7:4 7:3 7:2 7:1 7:0"],
  ["subset_pairs",{"n":"2"},"9 0:0 1:1 1:0 2:2 2:0 3:3 3:2 3:1 3:0"],
  ["subset_pairs",{"n":"3"},"27 0:0 1:1 1:0 2:2 2:0 3:3 3:2 3:1 3:0 4:4 4:0 5:5 5:4 5:1 5:0 6:6 6:4 6:2 6:0 7:7 7:6 7:5 7:4 7:3 7:2 7:1 7:0"],
  ["subset_pairs",{"n":"2"},"9 0:0 1:1 1:0 2:2 2:0 3:3 3:2 3:1 3:0"],
  ["multiple_enumeration",{"l":"18446744073709524397","r":"18446744073709527332","step":"65075573020"},"0"],
  ["multiple_enumeration",{"l":"7829914742138622539","r":"7829914742138622544","step":"4"},"1 7829914742138622540"],
  ["multiple_enumeration",{"l":"18446744073709368732","r":"18446744073709369640","step":"12033869483889"},"0"],
  ["multiple_enumeration",{"l":"1387703072098618178","r":"1387703072098618203","step":"9"},"3 1387703072098618182 1387703072098618191 1387703072098618200"],
  ["multiple_enumeration",{"l":"10600261013779210253","r":"10600261013779210262","step":"7"},"1 10600261013779210256"],
  ["multiple_enumeration",{"l":"8780636984069224505","r":"11622154038402352984","step":"15847759639771555641"},"0"],
  ["multiple_enumeration",{"l":"18446744073708853852","r":"18446744073709551615","step":"148614"},"5 18446744073708944868 18446744073709093482 18446744073709242096 18446744073709390710 18446744073709539324"],
  ["multiple_enumeration",{"l":"18446744073709543315","r":"18446744073709551615","step":"2290"},"3 18446744073709545160 18446744073709547450 18446744073709549740"],
  ["multiple_enumeration",{"l":"73","r":"78","step":"17"},"0"],
  ["integer_partitions",{"n":"10","limit":"8"},"42 0 10 9+1 8+2 8+1+1 7+3 7+2+1 7+1+1+1 6+4"],
  ["integer_partitions",{"n":"4","limit":"47"},"5 1 4 3+1 2+2 2+1+1 1+1+1+1"],
  ["integer_partitions",{"n":"8","limit":"34"},"22 1 8 7+1 6+2 6+1+1 5+3 5+2+1 5+1+1+1 4+4 4+3+1 4+2+2 4+2+1+1 4+1+1+1+1 3+3+2 3+3+1+1 3+2+2+1 3+2+1+1+1 3+1+1+1+1+1 2+2+2+2 2+2+2+1+1 2+2+1+1+1+1 2+1+1+1+1+1+1 1+1+1+1+1+1+1+1"],
  ["integer_partitions",{"n":"10","limit":"6"},"42 0 10 9+1 8+2 8+1+1 7+3 7+2+1"],
  ["integer_partitions",{"n":"4","limit":"41"},"5 1 4 3+1 2+2 2+1+1 1+1+1+1"],
  ["integer_partitions",{"n":"2","limit":"24"},"2 1 2 1+1"],
  ["integer_partitions",{"n":"4","limit":"20"},"5 1 4 3+1 2+2 2+1+1 1+1+1+1"],
  ["integer_partitions",{"n":"6","limit":"25"},"11 1 6 5+1 4+2 4+1+1 3+3 3+2+1 3+1+1+1 2+2+2 2+2+1+1 2+1+1+1+1 1+1+1+1+1+1"],
  ["integer_partitions",{"n":"12","limit":"13"},"77 0 12 11+1 10+2 10+1+1 9+3 9+2+1 9+1+1+1 8+4 8+3+1 8+2+2 8+2+1+1 8+1+1+1+1 7+5"],
  ["set_partitions",{"n":"7","limit":"29","rgs":"0 1 1 2 0 4 1"},"877 0 0000000 0000001 0000010 0000011 0000012 0000100 0000101 0000102 0000110 0000111 0000112 0000120 0000121 0000122 0000123 0001000 0001001 0001002 0001010 0001011 0001012 0001020 0001021 0001022 0001023 0001100 0001101 0001102 0001110 invalid_argument"],
  ["set_partitions",{"n":"3","limit":"41","rgs":"0 0 2 4 0"},"5 1 000 001 010 011 012 invalid_argument"],
  ["set_partitions",{"n":"1","limit":"2","rgs":""},"1 1 0 {}"],
  ["set_partitions",{"n":"1","limit":"59","rgs":"0 1 0 0"},"1 1 0 {0,2,3}{1}"],
  ["set_partitions",{"n":"8","limit":"12","rgs":"0 2 0 2"},"4140 0 00000000 00000001 00000010 00000011 00000012 00000100 00000101 00000102 00000110 00000111 00000112 00000120 invalid_argument"],
  ["set_partitions",{"n":"3","limit":"9","rgs":"0 0 0 2 2 2 2"},"5 1 000 001 010 011 012 invalid_argument"],
  ["set_partitions",{"n":"3","limit":"9","rgs":"0 1 2 3 2"},"5 1 000 001 010 011 012 {0}{1}{2,4}{3}"],
  ["set_partitions",{"n":"0","limit":"29","rgs":"0 0 0 -1 1 1 0 0"},"1 1 - invalid_argument"],
  ["set_partitions",{"n":"0","limit":"8","rgs":"0"},"1 1 - {0}"],
  ["special_integer_enumeration",{"function":"products","first":"0","last":"1973","factors":"6 2 8","limit":"185"},"1 1 2 4 6 8 12 16 24 32 36 48 64 72 96 128 144 192 216 256 288 384 432 512 576 768 864 1024 1152 1296 1536 1728"],
  ["special_integer_enumeration",{"function":"products","first":"0","last":"63","factors":"9 4","limit":"11"},"1 1 4 9 16 36"],
  ["special_integer_enumeration",{"function":"palindromes","first":"161","last":"952","limit":"123"},"1 161 171 181 191 202 212 222 232 242 252 262 272 282 292 303 313 323 333 343 353 363 373 383 393 404 414 424 434 444 454 464 474 484 494 505 515 525 535 545 555 565 575 585 595 606 616 626 636 646 656 666 676 686 696 707 717 727 737 747 757 767 777 787 797 808 818 828 838 848 858 868 878 888 898 909 919 929 939 949"],
  ["special_integer_enumeration",{"function":"digits","first":"1373652326","last":"252113410980069625","digits":"","limit":"80"},"1"],
  ["special_integer_enumeration",{"function":"digits","first":"18446744073709551547","last":"18446744073709551615","digits":"2 4","limit":"40"},"1"],
  ["special_integer_enumeration",{"function":"palindromes","first":"0","last":"0","limit":"168"},"1"],
  ["permutation",{"p":"1 0","q":"1 0","exponent":"4508487825468773928"},"-1 [1 0] [0 1] [0 1] 0,1"],
  ["permutation",{"p":"1 7 0 2 6 4 3 5","q":"5 3 6 1 7 0 2 4","exponent":"9223372036854775807"},"-1 [2 0 3 6 5 7 4 1] [4 2 3 7 5 1 0 6] [2 0 3 6 5 7 4 1] 0,1,7,5,4,6,3,2"],
  ["permutation",{"p":"0","q":"0","exponent":"2272748899515894934"},"1 [0] [0] [0] 0"],
  ["permutation",{"p":"4 1 5 7 0 8 6 2 3","q":"7 4 2 5 6 3 8 1 0","exponent":"-14"},"-1 [4 1 7 8 0 2 6 3 5] [2 0 5 8 6 7 3 1 4] [0 1 5 7 4 8 6 2 3] 0,4|1|2,5,8,3,7|6"],
  ["permutation",{"p":"2 4 3 0 7 6 1 5 8","q":"9 7 4 3 1 2 5 8 0","exponent":"-829927786276588843"},"1 [3 6 0 2 1 7 5 4 8] [invalid_argument] [3 7 0 2 5 1 4 6 8] 0,2,3|1,4,7,5,6|8"],
  ["permutation",{"p":"7 2 4 6 0 3 5 1","q":"1 4 3 5 7 2 6 0","exponent":"-6730476092208259947"},"1 [4 7 1 5 2 6 3 0] [2 0 6 3 1 4 5 7] [2 0 7 3 1 5 6 4] 0,7,1,2,4|3,6,5"],
  ["permutation_rank",{"n":"15","rank":"1198105334245","p":"11 7 0 8 9 10 6 4 12 3 2 5 1"},"[13 10 5 3 0 11 2 1 7 8 12 9 4 14 6] 5550888711"],
  ["permutation_rank",{"n":"9","rank":"362881","p":"0 6 1 8 2 5 4 3 7 9"},"[out_of_range] 205254"],
  ["permutation_rank",{"n":"9","rank":"362880","p":""},"[out_of_range] -"],
  ["permutation_rank",{"n":"18","rank":"1494871534829810","p":"4 2 1 3 0"},"[4 3 9 2 7 0 17 13 15 8 12 16 6 10 1 11 5 14] 111"],
  ["permutation_rank",{"n":"20","rank":"1628309704750993592","p":""},"[13 7 5 18 14 1 8 4 15 10 6 16 11 19 2 3 9 12 0 17] 1628309704750993592"],
  ["permutation_rank",{"n":"20","rank":"1264442771224515262","p":""},"[10 7 9 18 15 1 5 17 19 14 16 6 12 3 8 0 13 11 2 4] 1264442771224515262"],
  ["permutation_rank",{"n":"11","rank":"31220820","p":"8 5 6 10 13 9 4 11 7 0 3 2 1 12"},"[8 6 0 3 7 2 5 9 1 4 10] 52439692094"],
  ["permutation_rank",{"n":"15","rank":"1036252562416","p":""},"[11 13 5 4 3 7 2 8 1 0 6 12 14 9 10] 1036252562416"],
  ["permutation_rank",{"n":"3","rank":"5","p":""},"[2 1 0] 5"],
  ["parentheses",{"pairs":"10","rank":"5437","text":""},"16796 ((()())()()(())())() 5437 11 ((()())()()(())())()"],
  ["parentheses",{"pairs":"6","rank":"81","text":""},"132 (())(()()()) 81 7 (())(()()())"],
  ["parentheses",{"pairs":"3","rank":"3","text":"x))))("},"5 ()(()) invalid_argument invalid_argument -"],
  ["parentheses",{"pairs":"12","rank":"112763","text":""},"208012 (()(())(()))()()((()))() 112763 13 (()(())(()))()()((()))()"],
  ["parentheses",{"pairs":"7","rank":"91","text":""},"429 ((()(()))()()) 91 8 ((()(()))()())"],
  ["parentheses",{"pairs":"5","rank":"17","text":"(((()))))("},"42 (()(()))() invalid_argument invalid_argument -"],
  ["parentheses",{"pairs":"8","rank":"-1","text":""},"1430 out_of_range - - -"],
  ["parentheses",{"pairs":"10","rank":"16801","text":""},"16796 out_of_range - - -"],
  ["parentheses",{"pairs":"1","rank":"0","text":""},"1 () 0 2 ()"],
  ["maximum_subarray",{"a":"-9223372036536583677 9223372036854774350 -9223372036847657093 9223372036854775642 -9084660521442687867 9223372036737474700 -9223372028400213964 9088759174082711826 -9223372036854775740 9223121510199437069","allow_empty":"false"},"throw overflow_error"],
  ["maximum_subarray",{"a":"9223340096747089422 -9223371915786864896 -9148955444142279012 9223291339322711606 -9223372036842070448 9223372036854775735 9201475613569492440 9223372036854775795","allow_empty":"false"},"throw overflow_error"],
  ["maximum_subarray",{"a":"-9223154561791017983 9220046278561555430 -9223372036849362453 9223369003232341835 9223372036853028797 -9223364538909683021 9223372036854205358 -9223371655958604392","allow_empty":"false"},"throw overflow_error"],
  ["two_pointers",{"condition":"range","a":"4 2 0 5 3","K":"5"},"5,5,5,5,5 0 5 15"],
  ["two_pointers",{"condition":"distinct","a":"-2 -4","K":"1"},"2,2 0 2 3"],
  ["two_pointers",{"condition":"range","a":"1 -2 1 -2 5 -5 -1 -5 4 -5 3 -2","K":"4"},"4,4,4,4,5,8,8,8,9,10,11,12 0 4 21"],
  ["two_pointers",{"condition":"distinct","a":"3 -4 -4 2 3 -4 1 -5 4 -5 4","K":"6"},"2,2,5,9,9,9,9,9,10,11,11 3 9 31"],
  ["two_pointers",{"condition":"sum","a":"6 5 6 4 4 4 0","K":"6"},"1,2,3,4,5,7,7 5 7 8"],
  ["two_pointers",{"condition":"range","a":"4 -2","K":"5"},"1,2 0 1 2"],
  ["two_pointers",{"condition":"sum","a":"5 1 4 3 5","K":"0"},"0,1,2,3,4 0 0 0"],
  ["two_pointers",{"condition":"distinct","a":"0 2 5 -2 0 -4","K":"0"},"4,6,6,6,6,6 1 6 19"],
  ["two_pointers",{"condition":"distinct","a":"-2 -4 4","K":"0"},"3,3,3 0 3 6"],
  ["maximum_subarray",{"a":"-6 4 -3 -9","allow_empty":"false"},"4 1 2"],
  ["maximum_subarray",{"a":"-1 0 5 -5 -8 -8 0 5 0","allow_empty":"false"},"5 1 3"],
  ["maximum_subarray",{"a":"3 -3","allow_empty":"true"},"3 0 1"],
  ["maximum_subarray",{"a":"-3 9 -6 -6 7 -7 -4 -8","allow_empty":"false"},"9 1 2"],
  ["maximum_subarray",{"a":"-6 7 5 -9","allow_empty":"true"},"12 1 3"],
  ["maximum_subarray",{"a":"","allow_empty":"true"},"0 0 0"],
  ["meet_in_the_middle",{"values":"10 -10 -5 -8 10 -1 3 5 -1 7 -4 4","target":"19","low":"12","high":"29"},"19 49 | 3673 72 1112"],
  ["meet_in_the_middle",{"values":"-5 5 9 9 4 -2 6 0 0 -4","target":"16","low":"10","high":"31"},"16 44 | 748 32 560"],
  ["meet_in_the_middle",{"values":"-1","target":"0","low":"1","high":"13"},"0 0 | 2 1 0"],
  ["meet_in_the_middle",{"values":"","target":"0","low":"14","high":"34"},"0 0 | 1 1 0"],
  ["meet_in_the_middle",{"values":"2 3 3 10 1 -9 6 1 -7","target":"-13","low":"-16","high":"6"},"-13 290 | 9 4 267"],
  ["meet_in_the_middle",{"values":"-7 3 -9 -9 8 -1 2 2","target":"-8502056011747987081","low":"-13","high":"-5"},"nullopt | 0 0 77"],
  ["meet_in_the_middle",{"values":"9","target":"-9","low":"-3","high":"6"},"nullopt | 0 0 1"],
  ["meet_in_the_middle",{"values":"1 1 -9 -1 -9 7 0 -9 -4","target":"4","low":"-16","high":"6"},"4 289 | 494 6 342"],
  ["meet_in_the_middle",{"values":"7 -7 3 9 4 1 1 -8","target":"-4","low":"14","high":"24"},"-4 6 | 41 8 38"],
  ["unimodal_search",{"kind":"plateau","c":"-9","w":"3","int_left":"15","int_right":"71","real_left":"-0.625","real_right":"7.375","iterations":"200"},"15 12105675798371893248p-59 9 | -11529215046068469760p-64 12393906174523604992p-61 -11529215046068469760p-64 -11529215046068469758p-64 99"],
  ["unimodal_search",{"kind":"square","c":"0","w":"2","int_left":"-45","int_right":"740","real_left":"8","real_right":"30","iterations":"3"},"0 0 14 | 9223372036854775808p-60 9223372036854775808p-57 9223372036854775808p-60 15211064688642938172p-60 7"],
  ["unimodal_search",{"kind":"plateau","c":"-1","w":"2","int_left":"-15","int_right":"397","real_left":"-4.221","real_right":"1.779","iterations":"80"},"-3 0 13 | -13835058055282163610p-62 0 -13835058055282163936p-62 -13835058055282163408p-62 84"],
  ["unimodal_search",{"kind":"square","c":"-14.518","w":"1","int_left":"-9","int_right":"12","real_left":"10.609","real_right":"24.609","iterations":"14"},"-9 17552263759418384674p-59 7 | 12231344242374039568p-60 11373681053195010033p-54 12231344242374039568p-60 12250491245668774727p-60 18"],
  ["unimodal_search",{"kind":"abs","c":"-3","w":"1","int_left":"13","int_right":"44","real_left":"-2","real_right":"-1","iterations":"200"},"13 9223372036854775808p-59 7 | -9223372036854775808p-62 9223372036854775808p-63 -9223372036854775808p-62 -18446744073709551612p-63 92"],
  ["unimodal_search",{"kind":"abs","c":"3","w":"1.48","int_left":"-4","int_right":"29","real_left":"-4e19","real_right":"-40000000000000000000","iterations":"200"},"3 0 7 | -10000000000000000000p2 10000000000000000001p2 -10000000000000000000p2 -10000000000000000000p2 1"],
  ["unimodal_search",{"kind":"plateau","c":"-7e-5","w":"0","int_left":"-25","int_right":"16","real_left":"2e-15","real_right":"9.000000000000002","iterations":"1"},"0 10578100921628005279p-77 8 | 10384593717069655257p-112 10578100921930236734p-77 10384593717069655257p-112 12825804171738602909p-61 5"],
  ["unimodal_search",{"kind":"plateau","c":"17.503","w":"2.14","int_left":"4","int_right":"59","real_left":"-4.218","real_right":"3.782","iterations":"2"},"16 0 9 | 17441396521692381053p-62 13351983944851894828p-60 13397352051678699168p-64 17441396521692381053p-62 6"],
  ["unimodal_search",{"kind":"abs","c":"-2e-11","w":"3","int_left":"1118226837256288438","int_right":"1118226837256288528","real_left":"6e-9","real_right":"14.000000006","iterations":"80"},"1118226837256288438 17891629396100615008p-4 10 | 14855280471424563299p-91 14904798072995978510p-91 14855280471424563299p-91 14855281133406929786p-91 84"],
  ["fraction_binary_search",{"predicate":"cbrt","limit":"262862177019","k":"132066","a":"2417546","b":"19"},"55436053003/1088584033 207923203735/4082936418 122"],
  ["fraction_binary_search",{"predicate":"cbrt","limit":"639758","k":"0","a":"42","b":"15016346"},"0/1 1/639758 22"],
  ["fraction_binary_search",{"predicate":"cbrt","limit":"1","k":"304406","a":"22","b":"11570787"},"1/1 1/0 2"],
  ["fraction_binary_search",{"predicate":"sqrt","limit":"1000000000000","k":"8","a":"4","b":"46"},"734592086398/259717522849 886731088897/313506783024 185"],
  ["fraction_binary_search",{"predicate":"cbrt","limit":"30823252539","k":"301691","a":"1037004","b":"40"},"27516219065/410268311 25584837121/381471302 117"],
  ["fraction_binary_search",{"predicate":"ratio","limit":"479791481457","k":"16","a":"12458962","b":"12995783"},"12458962/12995783 459966310153/479784941479 102"],
  ["fraction_binary_search",{"predicate":"cbrt","limit":"20231","k":"662657","a":"9349972","b":"24"},"10985/126 10026/115 42"],
  ["fraction_binary_search",{"predicate":"ratio","limit":"7","k":"4","a":"23","b":"12"},"7/4 2/1 12"],
  ["fraction_binary_search",{"predicate":"sqrt","limit":"1000000000000","k":"18","a":"40","b":"15113782"},"215157040700/50713000833 886731088897/209004522016 138"],
  ["stern_brocot_tree",{"p":"28","q":"0","path":""},"invalid_argument invalid_argument -"],
  ["stern_brocot_tree",{"p":"106","q":"32445069532","path":""},"L306085561,R1,L1,R1,L1,R1,L5 53/16222534766 -"],
  ["stern_brocot_tree",{"p":"28","q":"18316","path":""},"L654,R6 7/4579 -"],
  ["stern_brocot_tree",{"p":"0","q":"14970427256220484666","path":"L1078478682 X192700 L4 R10"},"invalid_argument invalid_argument invalid_argument"],
  ["stern_brocot_tree",{"p":"69","q":"0","path":"R46883161910797 R5"},"invalid_argument invalid_argument 46883161910803/1"],
  ["stern_brocot_tree",{"p":"13327014504727676152","q":"0","path":""},"invalid_argument invalid_argument -"],
  ["stern_brocot_tree",{"p":"0","q":"79","path":"L13 L7"},"invalid_argument invalid_argument 1/21"],
  ["stern_brocot_tree",{"p":"33","q":"0","path":"R9 R20 R20 R12 R3313034329421 R3"},"invalid_argument invalid_argument 3313034329486/1"],
  ["stern_brocot_tree",{"p":"42","q":"97","path":""},"L2,R3,L4,R2 42/97 -"],
  ["nonmonotone_search",{"values":"-2 0 -6 -5 -6 1 -6 8","bound":"constant","c":"-8"},"2 -6 8"],
  ["nonmonotone_search",{"values":"4","bound":"constant","c":"-8"},"0 4 1"],
  ["nonmonotone_search",{"values":"3 1 -2 5 6 5 7 5 5 3","bound":"loose","c":"-8"},"2 -2 1"],
  ["nonmonotone_search",{"values":"-4 -2 -5 8 8 -4 -3 2 -1","bound":"exact","c":"-10"},"2 -5 1"],
  ["nonmonotone_search",{"values":"-3 4 3 -8 -8 -7 7 5 -2 4 8 -4 1 8 1 -7 2 6 -7","bound":"loose","c":"-5"},"3 -8 1"],
  ["nonmonotone_search",{"values":"4 7 -1 -8 -6 8 4 0 -5 -6 8 7 6","bound":"constant","c":"-10"},"3 -8 13"],
  ["nonmonotone_search",{"values":"4 3 6 -7 3","bound":"exact","c":"-10"},"3 -7 1"],
  ["nonmonotone_search",{"values":"2 7 7","bound":"loose","c":"1"},"0 2 1"],
  ["nonmonotone_search",{"values":"-6 4 -5 0 1 2 5 -7 8 3 -8 0 -2 -6 -2 -2 -1","bound":"exact","c":"-8"},"10 -8 1"],
  ["partial_persistent_search",{"initial":"-1","sets":"0 -3 0 8 0 -3","index":"0","threshold":"0","get_time":"0","get_index":"0","dsu_n":"1","merges":"0 0 0 0 0 0 0 0 0 0 0 0","u":"0","v":"0"},"2 -1 0"],
  ["partial_persistent_search",{"initial":"2 1 -1","sets":"0 -2 1 9","index":"0","threshold":"2","get_time":"-1","get_index":"2","dsu_n":"5","merges":"0 3 1 2","u":"5","v":"4"},"nullopt out_of_range out_of_range"],
  ["partial_persistent_search",{"initial":"0 -1","sets":"1 -5","index":"1","threshold":"1","get_time":"0","get_index":"0","dsu_n":"1","merges":"0 0 0 0 0 0 0 0 0 0","u":"0","v":"0"},"nullopt 0 0"],
  ["partial_persistent_search",{"initial":"-2 -1 -1 0","sets":"3 -5 3 -1 1 8 2 8","index":"3","threshold":"1","get_time":"0","get_index":"1","dsu_n":"5","merges":"0 0","u":"1","v":"5"},"nullopt -1 out_of_range"],
  ["partial_persistent_search",{"initial":"1 -2 -1","sets":"2 7 0 6 1 4","index":"1","threshold":"7","get_time":"-1","get_index":"3","dsu_n":"5","merges":"2 3 0 1 3 4 2 0 2 3 3 4","u":"2","v":"1"},"nullopt out_of_range 4"],
  ["partial_persistent_search",{"initial":"-4","sets":"0 6 0 -2 0 4","index":"0","threshold":"5","get_time":"4","get_index":"0","dsu_n":"0","merges":"","u":"0","v":"0"},"nullopt out_of_range out_of_range"],
  ["partial_persistent_search",{"initial":"-2 3 4 -4 -2","sets":"","index":"5","threshold":"2","get_time":"0","get_index":"3","dsu_n":"5","merges":"2 0 2 1 4 4","u":"0","v":"0"},"out_of_range -4 0"],
  ["partial_persistent_search",{"initial":"0 -1 -4","sets":"2 7 1 6 1 -5 1 5 1 3 0 -4","index":"0","threshold":"4","get_time":"2","get_index":"0","dsu_n":"1","merges":"0 0","u":"0","v":"0"},"nullopt 0 0"],
  ["partial_persistent_search",{"initial":"4 0 5","sets":"0 0 1 -3 2 -5 1 9 1 7 2 9","index":"1","threshold":"2","get_time":"0","get_index":"1","dsu_n":"6","merges":"","u":"5","v":"4"},"4 0 nullopt"],
  ["permutation_tree",{"p":"10 8 6 9 0 7 1 5 3 4"},"throw invalid_argument"],
  ["permutation_tree",{"p":"7 5 6 0 1 3 2"},"throw invalid_argument"],
  ["permutation_tree",{"p":"9 1 0 3 4 6 7 8 5"},"throw invalid_argument"],
  ["range_set",{"ops":"contains 5; clear"},"0 - 0"],
  ["range_set",{"ops":"contains 10; insert 4 11; erase -1 14; containing 1; covers 4 10; insert -1 7; containing 15; insert 2 7; insert 2 7; containing 15"},"1 -1:7 0 nullopt 0 nullopt nullopt"],
  ["range_set",{"ops":"insert 3 14; clear; clear; containing 11; covers -3 12; insert -3 1; containing 3; insert -1 12; erase 4 12; covers 3 5; insert 4 14"},"1 -3:14 nullopt 0 nullopt 0"],
  ["range_set",{"ops":"covers -1 -1; insert 4 5; insert 0 7; clear; contains 5; contains 5; covers -3 15; insert 1 5; erase 9 13"},"1 1:5 1 0 0 0"],
  ["range_set",{"ops":"erase -9223372036854775808 -9223372036854775808; insert -9223372036854775808 9223372036854775806; covers 2 9223372036854775807; insert -9223372036854775808 9223372036854775806; erase -9223372036854775807 -9223372036854775807; containing -9223372036854775808"},"1 -9223372036854775808:9223372036854775806 0 [-9223372036854775808,9223372036854775806)"],
  ["range_set",{"ops":"insert 4 11; insert 9 10; contains 0; contains 10; contains -1; erase -1 15"},"0 - 0 1 0"],
  ["range_set",{"ops":"containing 1; containing -3; containing 13; covers 5 12; contains 1; insert -2 9; contains -1; containing 11; insert -3 3"},"1 -3:9 nullopt nullopt nullopt 0 0 1 nullopt"],
  ["range_set",{"ops":"covers 8 14; insert 0 11; insert 1 14; contains 4; insert 3 6; insert 3 9; insert 11 12; covers -2 -1; covers 5 14; insert -1 4"},"1 -1:14 0 1 0 1"],
  ["range_set",{"ops":"erase -2 13; erase 2 11; erase 1 15; insert -2 9; covers 0 7; insert 2 10; containing 15; containing 10; erase 3 11; erase -2 3"},"0 - 1 nullopt nullopt"],
  ["interval_operations",{"intervals":"","split_l":"-1","split_r":"3","cuts":"1"},"- -1:1,1:3"],
  ["interval_operations",{"intervals":"5 10","split_l":"5","split_r":"15","cuts":"13 20 12"},"5:10 5:12,12:13,13:15"],
  ["interval_operations",{"intervals":"-4 -1 7 7 2 7 5 7","split_l":"0","split_r":"11","cuts":"-3 16 20"},"-4:-1,2:7 0:11"],
  ["interval_operations",{"intervals":"-1 5 11 16 2 2","split_l":"0","split_r":"12","cuts":"15 3 -1"},"-1:5,11:16 0:3,3:12"],
  ["interval_operations",{"intervals":"0 4 5 5 11 13 11 12","split_l":"-5","split_r":"7","cuts":"11"},"0:4,11:13 -5:7"],
  ["interval_operations",{"intervals":"6 7","split_l":"-5","split_r":"-4","cuts":"10 17 4 7 19"},"6:7 -5:-4"],
  ["interval_operations",{"intervals":"5 6 1 4 7 7 12 13 11 12 11 17","split_l":"3","split_r":"9","cuts":"6"},"1:4,5:6,11:17 3:6,6:9"],
  ["interval_operations",{"intervals":"-5 0 2 2 3 5 2 5 4 7 4 9","split_l":"3","split_r":"3","cuts":""},"-5:0,2:9 -"],
  ["interval_operations",{"intervals":"1 4 0 2 0 4 1 2 8 12","split_l":"1","split_r":"4","cuts":"-2 0 6 -4 7 1"},"0:4,8:12 1:4"],
  ["cyclic_sequence",{"a":"-3 -3","shift":"-9223372036854775808","start":"7658296489935739035","count":"2"},"-3,-3 -3,-3"],
  ["cyclic_sequence",{"a":"-7 2 8 8 -1 1 -2 1","shift":"2","start":"0","count":"7"},"8,8,-1,1,-2,1,-7,2 8,8,-1,1,-2,1,-7"],
  ["cyclic_sequence",{"a":"-3 -9 -8","shift":"-8","start":"-12","count":"2"},"-9,-8,-3 -9,-8"],
  ["cyclic_sequence",{"a":"-9","shift":"-11","start":"15","count":"8"},"-9 -9,-9,-9,-9,-9,-9,-9,-9"],
  ["cyclic_sequence",{"a":"1 6 2 5 2 -7 -7","shift":"-5539031616517613069","start":"-9223372036854775808","count":"14"},"-7,-7,1,6,2,5,2 2,-7,-7,1,6,2,5,2,-7,-7,1,6,2,5"],
  ["cyclic_sequence",{"a":"-8 6 -7 -5 -7 -6","shift":"4932445926140783106","start":"5617483811847125167","count":"3"},"-8,6,-7,-5,-7,-6 6,-7,-5"],
  ["cyclic_sequence",{"a":"6","shift":"3026353355855247894","start":"1172616715479676770","count":"11"},"6 6,6,6,6,6,6,6,6,6,6,6"],
  ["cyclic_sequence",{"a":"9 5 7 -9 -2 -3","shift":"-9223372036854775808","start":"8652804968842251939","count":"0"},"-2,-3,9,5,7,-9 -"],
  ["cyclic_sequence",{"a":"4 8 8 -4 8","shift":"1537155169811213896","start":"5","count":"14"},"8,8,-4,8,4 8,8,-4,8,4,8,8,-4,8,4,8,8,-4,8"],
  ["fractional_cascading",{"lists":"-4 -4 7 7 8 10","queries":"-7 -5 22"},"0 0 6"],
  ["fractional_cascading",{"lists":"-1 16; -5 -2 0 1 2 9 17 19; 3 6 9 13","queries":"20 18 11 13"},"2,8,4 2,7,4 1,6,3 1,6,3"],
  ["fractional_cascading",{"lists":"-2 -2 4 6 10 16; 3 9 10 11 11 13; 3 7 10 15 18 18 18","queries":"2 18"},"2,0,0 6,6,4"],
  ["fractional_cascading",{"lists":"7 10 14; 18; ","queries":"23 6"},"3,1,0 0,0,0"],
  ["fractional_cascading",{"lists":"-1 7 18 19 20","queries":"4 -1 6"},"1 0 1"],
  ["fractional_cascading",{"lists":"","queries":"-4 1 -4 19 14"},"- - - - -"],
  ["fractional_cascading",{"lists":"15 18 19 19; ; 0 8 11 12 18 19 19; -5 -4 0 8 13 15; -2 0 12 14","queries":"19"},"2,0,5,6,4"],
  ["fractional_cascading",{"lists":"","queries":"23"},"-"],
  ["fractional_cascading",{"lists":"0 3 7 12 16 20; -3 -3 2 4 6 12 16 18; -1 3 7 15 20","queries":"12"},"3,5,3"],
  ["sqrt_decomposition",{"op":"gcd","a":"-36 -27 48 -42 -45 26 -37 14 2 -18 -19 -22 -42 5 -49 3 -29 0 36","ops":"get 7; prod 13 19; get 4; prod 6 9"},"14 1 -45 1"],
  ["sqrt_decomposition",{"op":"max","a":"4 -50 -46 15 -26 7 -27 41 -5 -44 48 35 49 -12","ops":"prod 11 14; set 6 30; get 4; get 6; get 13; set 8 -21"},"49 -26 30 -12"],
  ["sqrt_decomposition",{"op":"min","a":"17","ops":""},""],
  ["sqrt_decomposition",{"op":"sum","a":"","ops":"prod 0 0; prod 0 0; prod 0 0; prod 0 0; prod 0 0; prod 0 0; prod 0 0"},"0 0 0 0 0 0 0"],
  ["sqrt_decomposition",{"op":"min","a":"4 12 -6 30 40 7 15 20 -9 31 19 -32 15 18 23 12 -8 -20 39 -38 -46 35 -35 39 -32 34 31 -12","ops":"prod 3 22; set 22 -34; prod 6 15"},"-46 -32"],
  ["sqrt_decomposition",{"op":"gcd","a":"42 33 -23 49 -42 16 -33 -40 45 -26 -26 -46 11 -10 13 47 -30 41 -27 36 -50 -23","ops":"prod 16 17; get 5; set 9 0; prod 21 22; get 18; set 19 -33; set 20 41; prod 16 21; prod 18 19; prod 2 10"},"30 16 23 -27 1 27 1"],
  ["sqrt_decomposition",{"op":"min","a":"7 -3 19 -4 8 48 -39 -18 41 -19 5 -36 10 48 -36 -34 -7 -21 30 -7","ops":"get 18; get 2; get 6; set 17 -41; get 8"},"30 19 -39 41"],
  ["sqrt_decomposition",{"op":"sum","a":"-9 -14 33 26 30 11 7 -47 -47 28 16 27 41 -25 -34","ops":""},""],
  ["sqrt_decomposition",{"op":"sum","a":"3 -17 30 -31 49 30 -26 34 -4 30 -15","ops":"prod 6 8; prod 2 9; prod 5 7; prod 10 10; prod 3 3; prod 6 6; set 2 22; prod 10 10; set 7 48; prod 11 11"},"8 82 4 0 0 0 0 0"],
  ["permutation_tree",{"p":""},"-1 - - - 0 0"],
  ["permutation_tree",{"p":"3 11 9 5 7 4 6 0 8 1 2 10"},"14 0 12 8 15 15 L0-1:,L1-2:,L2-3:,L3-4:,L4-5:,L5-6:,L6-7:,P3-7:3.4.5.6,L7-8:,L8-9:,L9-10:,L10-11:,I9-11:10.11,L11-12:,P0-12:0.1.2.7.8.9.12.13"],
  ["permutation_tree",{"p":"1 0"},"2 0 2 2 3 3 L0-1:,L1-2:,D0-2:0.1"],
  ["permutation_tree",{"p":"0"},"0 0 1 0 1 1 L0-1:"],
  ["permutation_tree",{"p":"11 9 10 7 4 12 3 13 1 8 0 2 5 6"},"17 0 14 11 18 18 L0-1:,L1-2:,L2-3:,I1-3:1.2,D0-3:0.3,L3-4:,L4-5:,L5-6:,L6-7:,L7-8:,L8-9:,L9-10:,L10-11:,L11-12:,L12-13:,L13-14:,I12-14:14.15,P0-14:4.5.6.7.8.9.10.11.12.13.16"],
  ["permutation_tree",{"p":"0"},"0 0 1 0 1 1 L0-1:"],
  ["retroactive_operations",{"times":"21 5 29","ops":"through 33; set 25 2 -2; get 5; all; fold 4 27; all; before 9; erase 5","x":"1"},"1 out_of_range nullopt 1 1 1 1 0 | 0"],
  ["retroactive_operations",{"times":"40 15 14 0 25 -1","ops":"through 25","x":"0"},"0 | 0"],
  ["retroactive_operations",{"times":"18 12","ops":"","x":"0"},"| 0"],
  ["retroactive_operations",{"times":"16 22 28 2 35","ops":"through 12; all; set 12 1 -6; contains 16; set 1 2 -3; get 28; erase 0; set 2 0 -2","x":"0"},"0 0 out_of_range 0 out_of_range nullopt out_of_range | 1"],
  ["retroactive_operations",{"times":"37 24 28 9 9","ops":"before 24; set 11 1 -12; erase 28; erase 37; set 24 -3 16; through 20; get 37; set -4 1 4","x":"-1"},"-1 out_of_range 0 0 -1 nullopt out_of_range | 1"],
  ["retroactive_operations",{"times":"25","ops":"fold 25 24; contains 25; set 25 3 -16; before 42; through 35; fold 25 33; all; contains 25; through 25; set 25 3 9; erase 25","x":"-1"},"invalid_argument 0 -19 -19 -19 -19 1 -19 1 | 0"],
  ["retroactive_operations",{"times":"13 -3 26 18 20 24","ops":"get 13; set 24 0 15; all; all; through -3; erase 13; set -3 -1 -2; through 29; set 13 3 2; set 20 2 3; contains -3; through 2","x":"-2"},"nullopt 15 15 -2 0 15 1 0 | 4"],
  ["retroactive_operations",{"times":"","ops":"set 12 -2 3; set 26 1 -10; before -2; get 12; fold 15 45; through 33","x":"-5"},"out_of_range out_of_range -5 out_of_range -5 -5 | 0"],
  ["retroactive_operations",{"times":"33 37 30 5 38 19","ops":"before 38; set 30 -2 17; fold 33 45; set 37 3 3; through 37; fold 38 53; set 19 -1 -12; before 37; erase 19; all; fold 37 38; before 38","x":"-3"},"-3 -3 72 -3 35 1 72 -6 72 | 2"],
  ["rollback_array",{"n":"3","value":"4 -2","ops":"get 0; snapshot; rollback 0; snapshot; set 1 2 -3; set 0 -8 -7; rollback 1; snapshot"},"4:-2 | 4:-2,4:-2,4:-2 0"],
  ["rollback_array",{"n":"4","value":"-5 4","ops":"modify 1 -5 -2; get 2; clear_history"},"-5:4 | -5:4,-10:-2,-5:4,-5:4 0"],
  ["rollback_array",{"n":"5","value":"5 0","ops":"set 5 -4 4; set 1 -9 -8; clear_history; modify 0 -1 0; snapshot; modify 4 -1 -4; rollback 0; rollback 0; snapshot; rollback 1; clear_history; rollback 1; modify 3 1 5"},"out_of_range invalid_argument | 4:0,-9:-8,5:0,6:5,5:0 1"],
  ["rollback_array",{"n":"2","value":"-3 -3","ops":"snapshot; rollback 0; rollback 0; rollback 0; modify 0 3 -5; get 0; get 2"},"0:-5 out_of_range | 0:-5,-3:-3 1"],
  ["rollback_array",{"n":"2","value":"0 4","ops":"clear_history; snapshot; rollback 0; rollback 0; snapshot; snapshot; set 2 3 5; rollback 0"},"out_of_range | 0:4,0:4 0"],
  ["rollback_array",{"n":"4","value":"1 4","ops":"get 3; snapshot; rollback 0; snapshot; snapshot; rollback 0; snapshot; rollback 2; snapshot"},"1:4 | 1:4,1:4,1:4,1:4 0"],
  ["rollback_array",{"n":"2","value":"-3 1","ops":"set 0 -8 -3; snapshot; get 0; set 1 -9 6; snapshot; clear_history; rollback 1; modify 1 -4 7; snapshot; modify 1 4 -5; snapshot; clear_history"},"-8:-3 invalid_argument | -8:-3,-9:-5 0"],
  ["rollback_array",{"n":"0","value":"1 2","ops":"snapshot; rollback 0; set 0 5 9; get 0; get 0"},"out_of_range out_of_range out_of_range | - 0"],
  ["rollback_array",{"n":"5","value":"5 -5","ops":"set 1 1 9; get 0; modify 4 2 0; snapshot; get 2"},"5:-5 5:-5 | 5:-5,1:9,5:-5,5:-5,7:0 2"],
  ["dynamic_mex",{"ops":"count -2; insert 0; size; mex; mex; insert 3; mex; erase 5; count 3; erase 9223372036854775807; insert 6; size; erase 2"},"0 1 1 1 1 0 1 0 3 0 | 1 3"],
  ["dynamic_mex",{"ops":"insert 5; mex; clear; insert 1; insert 7; count -9223372036854775808; insert 7; erase 8"},"0 0 0 | 0 3"],
  ["dynamic_mex",{"ops":"erase 5; insert 7"},"0 | 0 1"],
  ["dynamic_mex",{"ops":"insert -2; erase 8; insert -9223372036854775808; size; insert 4; insert 3; count 0; count -9223372036854775808"},"0 2 0 1 | 0 4"],
  ["dynamic_mex",{"ops":"insert 5; insert -1; insert 0; erase 7; insert 1; insert 5; count -9223372036854775808; insert -2; insert 2; clear; mex; erase 9223372036854775807; insert 8; size"},"0 0 0 0 1 | 0 1"],
  ["dynamic_mex",{"ops":"mex; insert -9223372036854775808; erase 9223372036854775807; erase 8; count 2; insert 0"},"0 0 0 0 | 1 2"],
  ["dynamic_mex",{"ops":"insert -9223372036854775808; erase 4; erase 5; insert 7; insert 8; insert 3"},"0 0 | 0 4"],
  ["dynamic_mex",{"ops":"insert 7; insert 1; erase -1"},"0 | 0 2"],
  ["dynamic_mex",{"ops":"insert 4; insert 7; insert 9223372036854775807; insert 5; insert -1; size; size; erase 1; erase -1; insert 6; erase 2"},"5 5 0 1 0 | 0 5"],
  ["radix_sort",{"type":"uint8","keys":"0 0 0 207 3"},"0:a,0:b,0:c,3:e,207:d"],
  ["radix_sort",{"type":"int8","keys":"127"},"127:a"],
  ["radix_sort",{"type":"uint64","keys":"1964708488704725053 4766808177811412258 9574497400594896362 5845722174212754685 0 13167601807498985042 14656529776395736837 11837659790149396602 0 1 4004197266648794394"},"0:e,0:i,1:j,1964708488704725053:a,4004197266648794394:k,4766808177811412258:b,5845722174212754685:d,9574497400594896362:c,11837659790149396602:h,13167601807498985042:f,14656529776395736837:g"],
  ["radix_sort",{"type":"int16","keys":""},"-"],
  ["radix_sort",{"type":"int8","keys":"127 -117 3 -100"},"-117:b,-100:d,3:c,127:a"],
  ["radix_sort",{"type":"int32","keys":""},"-"],
  ["radix_sort",{"type":"int8","keys":"-1 -128 -114 2 0 82 -3 -56 -92 -65"},"-128:b,-114:c,-92:i,-65:j,-56:h,-3:g,-1:a,0:e,2:d,82:f"],
  ["radix_sort",{"type":"int8","keys":"2 2 100 -80 0 0 127 127 0 1 -46"},"-80:d,-46:k,0:e,0:f,0:i,1:j,2:a,2:b,100:c,127:g,127:h"],
  ["radix_sort",{"type":"int64","keys":"-3 -1034222701191153826 4478486295450229027 1161029724086713050 7197046457876118515"},"-1034222701191153826:b,-3:a,1161029724086713050:d,4478486295450229027:c,7197046457876118515:e"],
  ["grid",{"grid":"#f. eac cae dfeb","operation":"bfs","turns":"-7","row":"2","col":"-1","neighbors":"4"},"throw invalid_argument"],
  ["grid",{"grid":"##.. #.## ## #... .#.#","operation":"rotate","turns":"7","row":"0","col":"-1","neighbors":"4"},"throw invalid_argument"],
  ["grid",{"grid":"f ebf e af#af a","operation":"bfs","turns":"-218498409","row":"-1","col":"-1","neighbors":"4"},"throw invalid_argument"],
  ["seeded_hash",{"seed":"11667418102910528593","key":"[]","seed2":"","key2":""},"11667418102910528593 2435142533707941642 - -"],
  ["seeded_hash",{"seed":"15265440538924862268","key":"[]","seed2":"","key2":""},"15265440538924862268 14781081311537914622 - -"],
  ["seeded_hash",{"seed":"21","key":"u128(296489725116914910342675037815606173253)","seed2":"","key2":""},"21 5891434165713598356 - -"],
  ["seeded_hash",{"seed":"7734208592820579383","key":"[]","seed2":"","key2":""},"7734208592820579383 8207529737415711395 - -"],
  ["seeded_hash",{"seed":"9306399546310443237","key":"(-550, [74, 63])","seed2":"","key2":""},"9306399546310443237 14645305727083066790 - -"],
  ["seeded_hash",{"seed":"15616428800138450648","key":"(-816, [-20, 40, -49, -23])","seed2":"","key2":""},"15616428800138450648 1586917472093117623 - -"],
  ["seeded_hash",{"seed":"17415540941641826426","key":"[]","seed2":"","key2":""},"17415540941641826426 13308262108306594105 - -"],
  ["seeded_hash",{"seed":"28","key":"()","seed2":"","key2":""},"28 2551438619090146821 - -"],
  ["seeded_hash",{"seed":"4021659102877354442","key":"(696, [40, -95, 11])","seed2":"","key2":""},"4021659102877354442 5931360021075023037 - -"],
  ["hash_map",{"hash":"std","seed":"16532745419840984960","ops":""},"| | 0 0"],
  ["hash_map",{"hash":"seeded","seed":"8715931880290779180","ops":""},"| | 0 0"],
  ["hash_map",{"hash":"seeded","seed":"13596606932047670858","ops":"set 9223372036854775807 -40; insert_or_assign 9223372036854775807 83; find 9223372036854775807; try_emplace 9223372036854775807 -5; clear; at 9223372036854775807"},"83,0 83 83,0 out_of_range | | 0 8"],
  ["hash_map",{"hash":"std","seed":"5066308901279201321","ops":"insert_or_assign 1411089189086152166 29"},"29,1 | 1411089189086152166:29 | 1 8"],
  ["hash_map",{"hash":"std","seed":"8312166093408699656","ops":"rehash 18; try_emplace 8 19; erase 64; insert_or_assign 64 77; set 1 -97; at 1; rehash 63; set 1 18; clear; insert_or_assign 64 1; erase 8; try_emplace 2 89; reserve 30; erase 1"},"19,1 0 77,1 -97 1,1 0 89,1 0 | 64:1 2:89 | 2 64"],
  ["hash_map",{"hash":"seeded","seed":"11420167097580768648","ops":"reserve 19; erase -2062354429397158534; try_emplace -2062354429397158534 -93; contains 3818947395044364204; contains 3818947395044364204; reserve 2; erase 3818947395044364204; contains -2062354429397158534; set -2062354429397158534 33; clear"},"0 -93,1 0 0 0 1 | | 0 64"],
  ["hash_map",{"hash":"seeded","seed":"5862252112105886200","ops":"try_emplace -9223372036854775808 92; set -9223372036854775808 8; set -9223372036854775808 -87; rehash 8; contains -9223372036854775808; contains -9223372036854775808; at -9223372036854775808; rehash 18"},"92,1 1 1 -87 | -9223372036854775808:-87 | 1 32"],
  ["hash_map",{"hash":"seeded","seed":"5373545661664702777","ops":"at 5; try_emplace 5 25; reserve 15; set -9223372036854775808 -29; try_emplace -9223372036854775808 -84; at -9223372036854775808; set -9223372036854775808 47; set -9223372036854775808 -86"},"out_of_range 25,1 -29,0 -29 | -9223372036854775808:-86 5:25 | 2 32"],
  ["hash_map",{"hash":"std","seed":"14951022120977533225","ops":"reserve 10; contains 25; at 32; contains 0; clear; set 32 97; reserve 2; insert_or_assign 2742353050164377187 -22; rehash 18; find 2742353050164377187"},"0 out_of_range 0 -22,1 -22 | 32:97 2742353050164377187:-22 | 2 32"],
  ["collection_hash",{"kind":"multiset","seed":"4289452480454269753","ops_a":"insert -9223372036854775808; distinct_size; size; insert 12; erase -9223372036854775808; erase 12; size; erase -9223372036854775808","ops_b":""},"1 1 1 1 1 1 0 0 | | 4289452480454269753 0 0 0 | 4289452480454269753 0 0 0 | 1"],
  ["collection_hash",{"kind":"set","seed":"3924896446885427102","ops_a":"distinct_size; size; count 17; size","ops_b":"insert 17; insert 1534869566868811335; insert 17; count 17; insert 17; count 1534869566868811335; erase 17; distinct_size; count 1534869566868811335; count 17; erase 17; count 17"},"0 0 0 0 | 1 1 0 1 0 1 1 1 1 0 0 0 | 3924896446885427102 0 0 0 | 3924896446885427102 1 5977316114566080598 3868693293139047243 | 0"],
  ["collection_hash",{"kind":"multiset","seed":"6717792640572034062","ops_a":"","ops_b":"insert 4444358515003261297; size; distinct_size; erase -9223372036854775808; clear; distinct_size"},"| 1 1 1 0 0 | 6717792640572034062 0 0 0 | 6717792640572034062 0 0 0 | 1"],
  ["collection_hash",{"kind":"multiset","seed":"17392608343231742188","ops_a":"insert 9223372036854775807; insert 4411119376142374713; insert -11; count 4411119376142374713; erase -11; insert 9223372036854775807; erase 4411119376142374713; size","ops_b":"count 4411119376142374713; insert 9223372036854775807; size"},"1 1 1 1 1 1 1 2 | 0 1 1 | 17392608343231742188 2 7224404135384230616 8058405248486617852 | 17392608343231742188 1 3612202067692115308 13252574661098084734 | 0"],
  ["collection_hash",{"kind":"multiset","seed":"14230128250754392619","ops_a":"size; erase -9223372036854775808; size; size","ops_b":"distinct_size; size; distinct_size; erase -9223372036854775808; insert 9223372036854775807"},"0 0 0 0 | 0 0 0 0 1 | 14230128250754392619 0 0 0 | 14230128250754392619 1 5702028966492415061 10630777701259257086 | 0"],
  ["collection_hash",{"kind":"set","seed":"2136483204244550647","ops_a":"erase -929565490918046691; count 4589061536000545091","ops_b":""},"0 0 | | 2136483204244550647 0 0 0 | 2136483204244550647 0 0 0 | 1"],
  ["collection_hash",{"kind":"set","seed":"16587520404390473313","ops_a":"insert -213922484936578091","ops_b":"distinct_size; insert -213922484936578091; size; size; distinct_size"},"1 | 0 1 1 1 1 | 16587520404390473313 1 9227170024079288916 17892595018971106716 | 16587520404390473313 1 9227170024079288916 17892595018971106716 | 1"],
  ["collection_hash",{"kind":"multiset","seed":"8519919065167169234","ops_a":"count -13; size; distinct_size; insert -13; count -13; clear; count 9223372036854775807; count -13; count -13; count -13; erase -13","ops_b":"insert -13"},"0 0 0 1 1 0 0 0 0 0 | 1 | 8519919065167169234 0 0 0 | 8519919065167169234 1 12283195609031915475 2230707844192474638 | 0"],
  ["collection_hash",{"kind":"set","seed":"4163765185592945285","ops_a":"","ops_b":""},"| | 4163765185592945285 0 0 0 | 4163765185592945285 0 0 0 | 1"],
  ["arena",{"block":"8","ops":"size; emplace -56 -1"},"0 0 | 1 8"],
  ["arena",{"block":"1","ops":"get 0; emplace 2147483647 -1; capacity; capacity"},"out_of_range 0 1 1 | 1 1"],
  ["arena",{"block":"2","ops":"get 0; get 0; size; emplace 2147483647 -1; emplace -7 0; emplace 0 0; capacity; size; capacity; size; emplace 2147483647 -1; emplace -2147483648 3; size; size; get 4; emplace -44 1"},"out_of_range out_of_range 0 0 1 2 4 3 4 3 3 4 5 5 -2147483648 5 | 6 6"],
  ["arena",{"block":"8","ops":"size; capacity; emplace 2147483647 -1; emplace 2147483647 -1; get 0; emplace 76 -1; get 1; get 2; get 3; size; get 2; emplace -2147483648 2"},"0 0 0 1 2147483647 2 2147483647 76 out_of_range 3 76 3 | 4 8"],
  ["arena",{"block":"2","ops":"get 0; get 1; size; get 0; emplace -2147483648 -1; emplace 66 0; get 1; get 2; size; capacity; capacity; clear; size"},"out_of_range out_of_range 0 out_of_range 0 1 66 out_of_range 2 2 2 0 | 0 0"],
  ["arena",{"block":"6","ops":"emplace 40 -1; size; size; emplace -2147483648 0"},"0 1 1 1 | 2 6"],
  ["arena",{"block":"8","ops":"get 1; emplace 2147483647 -1"},"out_of_range 0 | 1 8"],
  ["arena",{"block":"2","ops":"capacity; size; get 1; size; emplace -2147483648 -1; emplace 2147483647 -1; emplace -45 1; emplace 0 0; get 4; size; emplace 2147483647 0"},"0 0 out_of_range 0 0 1 2 3 out_of_range 4 4 | 5 6"],
  ["arena",{"block":"5","ops":"get 0; get 1; get 1; emplace 95 -1; capacity; emplace 2147483647 0; get 1; emplace -69 0; size; emplace -2147483648 0; emplace -23 3; emplace 37 1; emplace 18 4; get 8; size; emplace -48 5; emplace 52 0; emplace 2147483647 1; get 4; capacity; emplace -2147483648 7; capacity"},"out_of_range out_of_range out_of_range 0 5 1 2147483647 2 3 3 4 5 6 out_of_range 7 7 8 9 -23 10 10 15 | 11 15"],
  ["grid",{"grid":"c.eb","operation":"rotate","turns":"-891836286","row":"-1","col":"3","neighbors":"4"},"out_of_range | be.c"],
  ["grid",{"grid":"....# #...#","operation":"rotate","turns":"-948955775","row":"2","col":"0","neighbors":"8"},"out_of_range | #./../../../##"],
  ["grid",{"grid":"##.","operation":"transpose","turns":"390780449","row":"0","col":"1","neighbors":"4"},"0:2 0:0 | #/#/."],
  ["grid",{"grid":"##... #.#.# #.... .##.. ###.#","operation":"transpose","turns":"4","row":"0","col":"1","neighbors":"8"},"0:2 1:2 1:1 1:0 0:0 | ###.#/#..##/.#.##/...../.#..#"],
  ["grid",{"grid":"cf#ef abbe. c#bfd","operation":"rotate","turns":"5","row":"3","col":"-1","neighbors":"4"},"out_of_range | cac/#bf/bb#/fee/d.f"],
  ["grid",{"grid":"bacd# fdabb bd.eb #ecf.","operation":"rotate","turns":"3","row":"4","col":"5","neighbors":"4"},"out_of_range | #bb./dbef/ca.c/adde/bfb#"],
  ["fast_io",{"input":"007 -1 32767  -400.52706\\n","types":"uint128 uint128 string double","fixed":"19","layout":"","buffer":"16"},"7|invalid_argument|"],
  ["fast_io",{"input":"[1a<\\n-32767 -9223372036854775807","types":"char int16 uint128","fixed":"2","layout":"","buffer":"65536"},"[|invalid_argument|"],
  ["fast_io",{"input":"\\n5{[\\n-1\\n","types":"string uint16","fixed":"","layout":"","buffer":"4"},"5{[|invalid_argument|"],
  ["fast_io",{"input":"0  65536\\n-9223372036854775808","types":"uint16 uint16 int64","fixed":"","layout":"","buffer":"4"},"0|out_of_range|"],
  ["fast_io",{"input":"\\n215  .0y` \\n 6a3\\n-  3e-210 \\n 7.794039249420167e-14\\n","types":"int64 char string uint128 double double","fixed":"","layout":"1","buffer":"8"},"215,.,0y`|invalid_argument|"],
  ["fast_io",{"input":"2\\n-1.17471e282\\n-0","types":"char string int32","fixed":"7","layout":"2 1","buffer":"4"},"2,-1.17471e282,0|true|2 -1.17471e282~0~"],
  ["fast_io",{"input":" 2147483648\\n","types":"int32","fixed":"","layout":"1","buffer":"8"},"|out_of_range|"],
  ["fast_io",{"input":"\\n2147483648 0\\t-111  -170141183460469231731687303715884105727\\t-32767\\n","types":"int32 uint16 int16 int128 int16","fixed":"6","layout":"","buffer":"8"},"|out_of_range|"],
  ["fast_io",{"input":"007\\n","types":"int64","fixed":"","layout":"1","buffer":"4"},"7|true|7~"],
];
const sameAsCpp = (js, cpp) => { const a = js.trim().split(/\s+/), b = cpp.trim().split(/\s+/); return a.length === b.length && a.every((x, k) => b[k] === "*" || b[k] === x); };
const covered = new Set();
for (const [id, input, cpp] of CPP) {
  const js = raw(id, input, false);
  assert.ok(sameAsCpp(js, cpp), `${id} ${JSON.stringify(input)}\n  js : ${js}\n  cpp: ${cpp}`);
  covered.add(id);
}
assert.equal(covered.size, 43, "every mode has C++ fixtures");

// ---- 乱数 ------------------------------------------------------------------------------------------------------------
let seed = 20261213;
const random = n => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return (seed >>> 8) % n; };
const ri = (lo, hi) => lo + random(hi - lo + 1);
const pick = a => a[random(a.length)];
const range = n => Array.from({length: n}, (_, i) => i);
const S = String;
const bigRand = bits => { let v = 0n; for (let i = 0; i < bits; i += 16) v = (v << 16n) | BigInt(random(65536)); return v & ((1n << BigInt(bits)) - 1n); };
const babs = x => (x < 0n ? -x : x);
const bgcd = (a, b) => { a = babs(a); b = babs(b); while (b) [a, b] = [b, a % b]; return a; };
const nmod = (a, m) => ((a % m) + m) % m;
let oracle = 0;

// ---- 剰余と多倍長 ----------------------------------------------------------------------------------------------------
for (let t = 0; t < 300; t++) {
  const m = pick([BigInt(ri(1, 60)), BigInt(ri(1, 60)), bigRand(32) || 1n, 4294967295n]), a = BigInt(ri(-1e6, 1e6)) * (random(4) ? 1n : bigRand(30)), b = BigInt(ri(-1e6, 1e6)), e = ri(-2, 70);
  const x = nmod(a, m), y = nmod(b, m);
  let pw = 1n % m, base = x;
  for (let k = BigInt(Math.max(e, 0)); k; k >>= 1n) { if (k & 1n) pw = pw * base % m; base = base * base % m; }
  let inv = null;
  for (let r0 = y, r1 = m, s0 = 1n, s1 = 0n; ;) { if (!r1) { if (r0 === 1n) inv = nmod(s0, m); break; } const q = r0 / r1; [r0, r1, s0, s1] = [r1, r0 - q * r1, s1, s0 - q * s1]; }
  if (m === 1n) inv = 0n;
  const want = [x, y, (x + y) % m, nmod(x - y, m), x * y % m, e < 0 ? "invalid_argument" : pw, inv === null ? "none" : inv, inv === null ? "domain_error" : x * inv % m].join(" ");
  assert.equal(raw("static_modint", {mod: S(m), a: S(a), b: S(b), exponent: S(e)}), want, `static_modint ${m} ${a} ${b} ${e}`);
  oracle++;
}
const digits = (n, hex) => (n ? S(1 + random(9)) : "") + Array.from({length: Math.max(0, n - 1)}, () => (hex ? "0123456789abcdef" : "0123456789")[random(hex ? 16 : 10)]).join("");
for (let t = 0; t < 300; t++) {
  const hex = random(3) === 0, sa = (random(3) ? "" : "-") + (digits(ri(1, 40), hex) || "0"), sb = random(8) ? (random(3) ? "" : "-") + (digits(ri(1, 20), false) || "0") : "0";
  const a = sa.startsWith("-") ? -BigInt((hex ? "0x" : "") + sa.slice(1)) : BigInt((hex ? "0x" : "") + sa), b = BigInt(sb);
  const g = bgcd(a, b), h = a < 0n ? "-" + (-a).toString(16) : a.toString(16);
  const want = [a, h, b, a + b, a - b, a * b, b ? a / b : "domain_error", b ? a % b : "domain_error", g, a && b ? babs(a / g * b) : 0n].join(" ");
  assert.equal(raw("big_integer", {a: sa, base: hex ? "16" : "10", b: sb}), want, `big_integer ${sa} ${sb}`);
  oracle++;
}
const frac = (n, d) => { if (d < 0n) { n = -n; d = -d; } const g = bgcd(n, d) || 1n; return [n / g, d / g]; };
const fstr = ([n, d]) => `${n}/${d}`;
for (let t = 0; t < 300; t++) {
  const part = () => BigInt(ri(-40, 40)) * (random(5) ? 1n : bigRand(40));
  const nd = () => { let d = part(); if (!d) d = 1n; return [part(), d]; };
  const [an, ad] = nd(), [bn, bd] = nd(), A = frac(an, ad), B = frac(bn, bd);
  const add = (p, q) => frac(p[0] * q[1] + q[0] * p[1], p[1] * q[1]);
  const want = [fstr(A), fstr(B), fstr(add(A, B)), fstr(add(A, [-B[0], B[1]])), fstr(frac(A[0] * B[0], A[1] * B[1])), B[0] ? fstr(frac(A[0] * B[1], A[1] * B[0])) : "domain_error",
    A[0] * B[1] < B[0] * A[1] ? 1 : 0, A[0] === B[0] && A[1] === B[1] ? 1 : 0].join(" ");
  assert.equal(raw("big_rational", {a: `${an}/${ad}`, b: `${bn}/${bd}`}), want, `big_rational ${an}/${ad} ${bn}/${bd}`);
  oracle++;
}

// ---- ビット・列挙 ----------------------------------------------------------------------------------------------------
for (let t = 0; t < 120; t++) {
  const bits = ri(0, 5), x = ri(0, 100000), codes = range(1 << bits).map(i => i ^ (i >> 1));
  let d = 0;
  for (let y = x; y; y >>= 1) d ^= y;
  assert.equal(raw("gray_code", {bits: S(bits), x: S(x)}), `${codes.join(" ")} | ${x ^ (x >> 1)} ${d}`);
  oracle++;
}
for (let n = 0; n <= 4; n++) {
  const pairs = [];
  for (let mask = 0; mask < 1 << n; mask++) for (let sub = mask; ; sub = (sub - 1) & mask) { pairs.push(`${mask}:${sub}`); if (!sub) break; }
  assert.equal(pairs.length, 3 ** n);
  assert.equal(raw("subset_pairs", {n: S(n)}), `${pairs.length} ${pairs.join(" ")}`);
  oracle++;
}
for (let t = 0; t < 300; t++) {
  const big = random(4) === 0, l = big ? (1n << 64n) - 1n - BigInt(ri(0, 60)) : BigInt(ri(0, 80)), r = l + BigInt(ri(0, big ? Number((1n << 64n) - 1n - l) : 80)), step = BigInt(ri(1, 25));
  const out = [];
  for (let v = l; v < r; v++) if (v % step === 0n) out.push(v);
  assert.equal(raw("multiple_enumeration", {l: S(l), r: S(r), step: S(step)}), `${out.length} ${out.join(" ")}`, `multiple ${l} ${r} ${step}`);
  oracle++;
}
const partitionsOf = (n, cap = n) => (n === 0 ? [[]] : range(Math.min(n, cap)).map(i => Math.min(n, cap) - i).flatMap(first => partitionsOf(n - first, first).map(p => [first, ...p])));
for (let n = 0; n <= 14; n++) {
  const all = partitionsOf(n), limit = ri(1, Math.min(60, all.length + 2)), seen = all.slice(0, limit).map(p => p.join("+") || "（空）");
  assert.equal(raw("integer_partitions", {n: S(n), limit: S(limit)}), `${all.length} ${all.length < limit ? 1 : 0} ${seen.join(" ")}`, `partitions ${n} ${limit}`);
  oracle++;
}
const bell = [1n];
for (let n = 1, row = [1n]; n <= 20; n++) { const next = [row[row.length - 1]]; for (const v of row) next.push(next[next.length - 1] + v); row = next; bell.push(row[0]); }
for (let n = 0; n <= 8; n++) {
  const r = raw("set_partitions", {n: S(n), limit: "1", rgs: ""});
  assert.equal(r.split(" ")[0], S(bell[n]), `Bell ${n}`);
  oracle++;
}
const fact = n => (n <= 1 ? 1n : BigInt(n) * fact(n - 1));
for (let t = 0; t < 200; t++) {
  const n = ri(1, 8), rank = BigInt(ri(0, Number(fact(n)) - 1)), rest = range(n), p = [];
  let k = rank;
  for (let i = n - 1; i >= 0; i--) { const f = fact(i), q = Number(k / f); k %= f; p.push(rest.splice(q, 1)[0]); }
  const r = raw("permutation_rank", {n: S(n), rank: S(rank), p: p.join(" ")});
  assert.equal(r, `[${p.join(" ")}] ${rank}`, `permutation_rank ${n} ${rank}`);
  oracle++;
}

// ---- 探索 ------------------------------------------------------------------------------------------------------------
for (let t = 0; t < 300; t++) {
  const n = ri(1, 9), a = range(n).map(() => ri(-9, 9)), allow = random(2) === 1;
  let best = null;
  for (let l = 0; l < n; l++) for (let r = l + 1; r <= n; r++) { const sum = a.slice(l, r).reduce((x, y) => x + y, 0); if (best === null || sum > best) best = sum; }
  if (allow && best < 0) best = 0;
  const [sum, l, r] = raw("maximum_subarray", {a: a.join(" "), allow_empty: S(allow)}).split(" ").map(Number);
  assert.equal(sum, best, `maximum_subarray ${a} ${allow}`);
  assert.equal(a.slice(l, r).reduce((x, y) => x + y, 0), sum, `maximum_subarray interval ${a}`);
  oracle++;
}
for (let t = 0; t < 300; t++) {
  const n = ri(0, 10), v = range(n).map(() => ri(-12, 12)), target = ri(-20, 30), low = ri(-25, 25), high = ri(-25, 25);
  const sums = range(1 << n).map(mask => [v.reduce((acc, x, i) => acc + (mask >> i & 1 ? x : 0), 0), mask]);
  const fit = sums.filter(([s]) => s <= target), bestSum = fit.length ? Math.max(...fit.map(([s]) => s)) : null;
  const bestMask = bestSum === null ? null : Math.min(...fit.filter(([s]) => s === bestSum).map(([, m]) => m));
  const want = `${bestSum === null ? "nullopt" : `${bestSum} ${bestMask}`} | ${fit.length} ${sums.filter(([s]) => s === target).length} ${high < low ? "invalid_argument" : sums.filter(([s]) => low <= s && s < high).length}`;
  assert.equal(raw("meet_in_the_middle", {values: v.join(" "), target: S(target), low: S(low), high: S(high)}), want, `meet_in_the_middle ${v} ${target}`);
  oracle++;
}
for (let t = 0; t < 300; t++) {
  const n = ri(0, 10), a = range(n).map(() => ri(0, 5)), K = ri(0, 12), right = [];
  let best = [0, 0], count = 0;
  for (let i = 0; i < n; i++) {
    let r = i, sum = 0;
    while (r < n && sum + a[r] <= K) sum += a[r++];
    right.push(r); count += r - i;
    if (r - i > best[1] - best[0]) best = [i, r];
  }
  assert.equal(raw("two_pointers", {condition: "sum", a: a.join(" "), K: S(K)}), `${right.join(",") || "-"} ${best[0]} ${best[1]} ${count}`, `two_pointers ${a} ${K}`);
  oracle++;
}

// ---- 区間・列・データ構造 --------------------------------------------------------------------------------------------
for (let t = 0; t < 300; t++) {
  const cell = range(24).map(() => false), ops = [], out = [];
  const runs = () => { const r = []; cell.forEach((c, i) => { if (!c) return; if (r.length && r[r.length - 1][1] === i) r[r.length - 1][1] = i + 1; else r.push([i, i + 1]); }); return r; };
  for (let k = ri(0, 20); k--;) {
    const name = pick(["insert", "insert", "erase", "contains", "covers", "containing", "clear"]), a = ri(0, 20), b = ri(a, 23), x = ri(0, 23);
    if (name === "insert" || name === "erase") { for (let i = a; i < b; i++) cell[i] = name === "insert"; ops.push(`${name} ${a} ${b}`); }
    else if (name === "covers") { out.push(range(b - a).every(i => cell[a + i]) ? "1" : "0"); ops.push(`covers ${a} ${b}`); }
    else if (name === "clear") { cell.fill(false); ops.push("clear"); }
    else { const c = runs().find(([l, r]) => l <= x && x < r); out.push(name === "contains" ? (c ? "1" : "0") : c ? `[${c[0]},${c[1]})` : "nullopt"); ops.push(`${name} ${x}`); }
  }
  const m = runs();
  assert.equal(raw("range_set", {ops: ops.join("; ")}).trim(), `${m.length} ${m.map(([l, r]) => `${l}:${r}`).join(",") || "-"} ${out.join(" ")}`.trim(), ops.join("; "));
  oracle++;
}
for (let t = 0; t < 300; t++) {
  const cnt = new Map(), ops = [], out = [];
  let size = 0;
  const mex = () => { let v = 0; while (cnt.get(v)) v++; return v; };
  for (let k = ri(0, 24); k--;) {
    const name = pick(["insert", "insert", "insert", "erase", "mex", "count", "size", "clear"]), x = ri(-2, 6);
    if (name === "insert") { cnt.set(x, (cnt.get(x) || 0) + 1); size++; ops.push(`insert ${x}`); }
    else if (name === "erase") { const c = cnt.get(x) || 0; out.push(c ? "1" : "0"); if (c) { cnt.set(x, c - 1); size--; } ops.push(`erase ${x}`); }
    else if (name === "mex") { out.push(S(mex())); ops.push("mex"); }
    else if (name === "count") { out.push(S(cnt.get(x) || 0)); ops.push(`count ${x}`); }
    else if (name === "size") { out.push(S(size)); ops.push("size"); }
    else { cnt.clear(); size = 0; ops.push("clear"); }
  }
  assert.equal(raw("dynamic_mex", {ops: ops.join("; ")}), `${out.join(" ")} | ${mex()} ${size}`, ops.join("; "));
  oracle++;
}
for (let t = 0; t < 300; t++) {
  const n = ri(0, 8), a = range(n).map(() => ri(-9, 9)), shift = ri(-30, 30), start = ri(-30, 30), count = n ? ri(0, 12) : 0;
  const k = n ? nmod(BigInt(shift), BigInt(n)) : 0n, b = a.slice(Number(k)).concat(a.slice(0, Number(k)));
  const p = n ? Number(nmod(BigInt(start), BigInt(n))) : 0, sl = range(count).map(i => b[(p + i) % n]);
  assert.equal(raw("cyclic_sequence", {a: a.join(" "), shift: S(shift), start: S(start), count: S(count)}), `${b.join(",") || "-"} ${sl.join(",") || "-"}`, `cyclic ${a} ${shift} ${start} ${count}`);
  oracle++;
}
for (let t = 0; t < 300; t++) {
  const op = pick(["sum", "min", "max", "gcd"]), n = ri(0, 30), vals = range(n).map(() => BigInt(ri(-50, 50))), a = vals.join(" "), ops = [], out = [];
  const f = {sum: (x, y) => x + y, min: (x, y) => (x < y ? x : y), max: (x, y) => (x > y ? x : y), gcd: bgcd}[op];
  const e = {sum: 0n, min: (1n << 63n) - 1n, max: -(1n << 63n), gcd: 0n}[op];
  for (let k = n ? ri(0, 16) : 0; k--;) {
    const name = pick(["set", "prod", "prod", "get"]), i = ri(0, n - 1), l = ri(0, n), r = ri(l, n);
    if (name === "set") { const v = BigInt(ri(-50, 50)); vals[i] = v; ops.push(`set ${i} ${v}`); }
    else if (name === "get") { out.push(S(vals[i])); ops.push(`get ${i}`); }
    else { out.push(S(vals.slice(l, r).reduce(f, e))); ops.push(`prod ${l} ${r}`); }
  }
  assert.equal(raw("sqrt_decomposition", {op, a, ops: ops.join("; ")}), out.join(" "), `sqrt ${op} ${a} ${ops.join("; ")}`);
  oracle++;
}
for (let t = 0; t < 300; t++) {
  const type = pick(["int32", "int64", "uint32", "uint64"]), n = ri(0, 12), signed = type.startsWith("int");
  const keys = range(n).map(() => (signed ? BigInt(ri(-20, 20)) : BigInt(ri(0, 20))) * (random(4) ? 1n : 1000003n));
  const labels = range(n).map(i => (i < 26 ? String.fromCharCode(97 + i) : `x${i}`));
  const sorted = range(n).sort((i, j) => (keys[i] < keys[j] ? -1 : keys[i] > keys[j] ? 1 : i - j)).map(i => `${keys[i]}:${labels[i]}`);
  const r = raw("radix_sort", {type, keys: keys.join(" ")});
  if (r.startsWith("throw")) continue;
  assert.equal(r, sorted.join(",") || "-", `radix_sort ${type} ${keys}`);
  oracle++;
}

// ---- ハッシュ・メモリ・入出力 ----------------------------------------------------------------------------------------
for (let t = 0; t < 300; t++) {
  const map = new Map(), ops = [], out = [], keys = range(ri(1, 6)).map(() => BigInt(ri(-50, 50)) * (random(3) ? 1n : 1n << BigInt(ri(10, 56))));
  for (let k = ri(0, 24); k--;) {
    const name = pick(["set", "set", "try_emplace", "insert_or_assign", "find", "at", "erase", "contains", "reserve", "rehash", "clear"]), key = pick(keys), v = BigInt(ri(-100, 100));
    if (name === "reserve") ops.push(`reserve ${ri(0, 32)}`);
    else if (name === "rehash") ops.push(`rehash ${ri(0, 64)}`);
    else if (name === "clear") { map.clear(); ops.push("clear"); }
    else ops.push(["set", "try_emplace", "insert_or_assign"].includes(name) ? `${name} ${key} ${v}` : `${name} ${key}`);
    if (name === "set" || name === "insert_or_assign") map.set(key, v);
    if (name === "try_emplace" && !map.has(key)) map.set(key, v);
    if (name === "erase") map.delete(key);
  }
  const [, each, tail] = raw("hash_map", {hash: pick(["seeded", "std"]), seed: S(bigRand(64)), ops: ops.join("; ")}).split(" | ");
  const got = each.trim() ? each.trim().split(" ").sort() : [], want = [...map].map(([k, v]) => `${k}:${v}`).sort();
  assert.deepEqual(got, want, ops.join("; "));
  assert.equal(tail.split(" ")[0], S(map.size));
  oracle++;
}
for (let t = 0; t < 300; t++) {
  const kind = pick(["multiset", "set"]), keys = range(ri(1, 4)).map(() => BigInt(ri(-9, 9)));
  const build = () => { const ops = [], m = new Map(); for (let k = ri(0, 10); k--;) { const name = pick(["insert", "insert", "erase"]), x = pick(keys); ops.push(`${name} ${x}`); const c = m.get(x) || 0; if (name === "insert") m.set(x, kind === "set" ? 1 : c + 1); else if (c) m.set(x, c - 1); } return {ops, m}; };
  const A = build(), B = random(3) ? build() : {ops: [...A.ops].reverse().filter(o => o.startsWith("insert")), m: null};
  if (!B.m) { B.m = new Map(); for (const o of B.ops) { const x = BigInt(o.split(" ")[1]); B.m.set(x, kind === "set" ? 1 : (B.m.get(x) || 0) + 1); } }
  const norm = m => JSON.stringify([...m].filter(([, c]) => c).map(([k, c]) => [S(k), c]).sort());
  const r = raw("collection_hash", {kind, seed: S(bigRand(64)), ops_a: A.ops.join("; "), ops_b: B.ops.join("; ")});
  assert.equal(r.split(" | ").pop(), norm(A.m) === norm(B.m) ? "1" : "0", `${kind} ${A.ops} / ${B.ops}`);
  oracle++;
}
for (let t = 0; t < 300; t++) {
  const block = ri(1, 8), ops = [], out = [], vals = [];
  let blocks = 0;
  for (let k = ri(0, 24); k--;) {
    const name = pick(["emplace", "emplace", "emplace", "get", "get", "size", "capacity", "clear"]);
    if (name === "emplace") { const v = ri(-99, 99), p = vals.length && random(2) ? ri(0, vals.length - 1) : -1; out.push(S(vals.length)); if (vals.length === blocks * block) blocks++; vals.push(v); ops.push(`emplace ${v} ${p}`); }
    else if (name === "get") { const id = ri(0, vals.length + 1); out.push(id < vals.length ? S(vals[id]) : "out_of_range"); ops.push(`get ${id}`); }
    else if (name === "size") { out.push(S(vals.length)); ops.push("size"); }
    else if (name === "capacity") { out.push(S(blocks * block)); ops.push("capacity"); }
    else { vals.length = 0; blocks = 0; ops.push("clear"); }
  }
  assert.equal(raw("arena", {block: S(block), ops: ops.join("; ")}), `${out.join(" ")} | ${vals.length} ${blocks * block}`, ops.join("; "));
  oracle++;
}
for (let t = 0; t < 300; t++) {
  const h = ri(1, 6), w = ri(1, 6), g = range(h).map(() => range(w).map(() => pick([..."abcxyz.#"])).join("")), turns = ri(-5, 5), op = pick(["rotate", "transpose"]);
  let cur = g.map(r => [...r]);
  const rot = m => range(m[0].length).map(c => range(m.length).map(r => m[m.length - 1 - r][c]));
  if (op === "transpose") cur = range(w).map(c => range(h).map(r => g[r][c]));
  else for (let k = ((turns % 4) + 4) % 4; k--;) cur = rot(cur);
  const r = raw("grid", {grid: g.join(" "), operation: op, turns: S(turns), row: "0", col: "0", neighbors: "4"});
  assert.equal(r.split(" | ")[1], cur.map(row => row.join("")).join("/"), `${op} ${turns} ${g}`);
  oracle++;
}
for (let t = 0; t < 300; t++) {
  const n = ri(1, 5), vals = range(n).map(() => (random(3) ? BigInt(ri(-1e6, 1e6)) : bigRand(63) * (random(2) ? -1n : 1n)));
  const text = vals.map(v => (random(4) ? S(v) : (v >= 0n ? "+" : "") + S(v))).join(pick([" ", "  ", "\\n", "\\t"]));
  const r = raw("fast_io", {input: text, types: range(n).map(() => "int64").join(" "), fixed: "", layout: "", buffer: S(pick([4, 8, 16, 65536]))});
  assert.equal(r.split("|").slice(0, 2).join("|"), `${vals.join(",")}|true`, text);
  oracle++;
}

// ---- 入力の誤り（C++ の例外ではなく、図の入力の誤り）---------------------------------------------------------------
const ERRORS = [
  ["static_modint", {mod: "0", a: "1", b: "1", exponent: "1"}, /法 Modは 1〜2\^32 − 1/], ["static_modint", {mod: "7", a: "x", b: "1", exponent: "1"}, /aは整数に/],
  ["dynamic_modint", {modA: "0", modB: "7", value: "1", exponent: "1", next: "1"}, /A の法は 1〜2\^32 − 1/],
  ["safe_integer", {type: "int128x", a: "1", b: "1", limit: "0", infinity: "0"}, /型を選んで/],
  ["big_integer", {a: "1".repeat(81), base: "10", b: "1"}, /80 文字まで/], ["big_integer", {a: "12", base: "8", b: "1"}, /基数は 10 か 16/],
  ["binary_rational", {x: "abc", r: "1/2"}, /10 進の数/],
  ["bit_operations", {value: "-1", n: "5", k: "2"}, /0〜2\^64 − 1/],
  ["multiple_enumeration", {l: "5", r: "3", step: "1"}, /l ≤ r かつ step > 0/], ["multiple_enumeration", {l: "0", r: "3", step: "0"}, /debug assert/],
  ["integer_partitions", {n: "61", limit: "1"}, /0〜60/],
  ["two_pointers", {condition: "sum", a: "1 -2", K: "3"}, /a を 0 以上に/],
  ["meet_in_the_middle", {values: Array(25).fill(1).join(" "), target: "1", low: "0", high: "1"}, /0〜12 個/],
  ["range_set", {ops: "insert 5 3"}, /l ≤ r にしてください（C\+\+ では debug assert/], ["range_set", {ops: "push 1"}, /「push」が分かりません/],
  ["interval_operations", {intervals: "1 4 3", split_l: "1", split_r: "2", cuts: ""}, /2 個ずつの組/],
  ["cyclic_sequence", {a: "", shift: "0", start: "0", count: "2"}, /列が空でない/],
  ["fractional_cascading", {lists: "3 1;", queries: "1"}, /昇順に/],
  ["sqrt_decomposition", {op: "sum", a: "1 2 3", ops: "prod 0 5"}, /0 ≤ l ≤ r ≤ n/],
  ["rollback_array", {n: "2", value: "0 0", ops: "rollback 3"}, /スナップショット 3 はまだ/],
  ["dynamic_mex", {ops: Array(25).fill("mex").join(";")}, /24 個まで/],
  ["radix_sort", {type: "int32", keys: "1 x"}, /「x」は整数ではありません/],
  ["seeded_hash", {seed: "1", key: "[1, \"a\"]", seed2: "", key2: ""}, /同じ型に/], ["seeded_hash", {seed: "-1", key: "1", seed2: "", key2: ""}, /0〜2\^64 − 1/],
  ["hash_map", {hash: "seeded", seed: "1", ops: "reserve 33"}, /0〜32/],
  ["collection_hash", {kind: "set", seed: "1", ops_a: "push 1", ops_b: ""}, /「push」が分かりません/],
  ["arena", {block: "9", ops: ""}, /BlockSizeは 1〜8/], ["arena", {block: "2", ops: "emplace 1 5"}, /今ある ID/],
  ["grid", {grid: "ab cd", operation: "bfs", turns: "0", row: "0", col: "0", neighbors: "8"}, /4 近傍/],
  ["fast_io", {input: "1", types: "int256", fixed: "", layout: "", buffer: "16"}, /「int256」は使えません/],
  ["fast_io", {input: "1", types: "int32", fixed: "31", layout: "", buffer: "16"}, /0〜30/], ["fast_io", {input: "1", types: "int32", fixed: "", layout: "", buffer: "5"}, /バッファの大きさ/],
];
for (const [id, input, re] of ERRORS) assert.throws(() => byId[id].run(trimmed(id, input)), e => re.test(e.message) && !e.kind && !/C\+\+ は/.test(e.message), `${id} ${JSON.stringify(input)}`);

// ---- ページの例：すべて動き、同じ入力なら同じ手順（前の実行の状態を持ち越さない）・入力を書き換えない -----------------------
let exampleCount = 0, rejected = 0;
for (const mode of page.modes) for (const ex of mode.examples) {
  const before = JSON.stringify(ex.input), input = trimmed(mode.id, ex.input);
  let a;
  try { a = JSON.stringify(run(mode.id, input)); } catch (e) {
    // C++ が最初に例外を投げる例は名前に例外の種類を、C++ では debug assert で止まる例は名前にそう書いてある
    if (e.kind) assert.ok(ex.name.includes(e.kind), `${mode.id} ${ex.name}: ${e.message}`);
    else assert.ok(/debug assert/.test(ex.name), `${mode.id} ${ex.name}: ${e.message}`);
    rejected++; exampleCount++;
    continue;
  }
  assert.ok(!/debug assert/.test(ex.name), `${mode.id} ${ex.name}: should be rejected`);
  for (const k of Object.keys(JSON.parse(a).result)) assert.ok(mode.resultLabels && mode.resultLabels[k], `${mode.id} ${ex.name}: result label ${k}`);
  assert.equal(JSON.stringify(run(mode.id, input)), a, `${mode.id} ${ex.name}: deterministic`);
  assert.equal(JSON.stringify(ex.input), before);
  exampleCount++;
}

// ---- 擬似コードの行（尺取り法・最大部分配列和・基数ソート）：手順の状態から決まる行を指し、塗らないと決めた行のほかはどの行も一度は塗られる。ほかの図解は行を持たない ----
{
  let x = 1597334677;
  const rand = n => { x ^= x << 13; x ^= x >>> 17; x ^= x << 5; return (x >>> 0) % n; };
  const list = (n, f) => Array.from({length: n}, f).join(" ");
  const inputs = {
    two_pointers: () => { const condition = ["sum", "distinct", "range"][rand(3)]; return {condition, a: list(rand(9), () => condition === "sum" ? rand(6) : rand(9) - 4), K: String(rand(8) - 1)}; },
    maximum_subarray: () => ({a: list(rand(9), () => rand(11) - 5), allow_empty: rand(2) ? "true" : "false"}),
    radix_sort: () => { const type = ["int8", "uint8", "int16", "uint16", "int32", "uint32"][rand(6)], span = type.endsWith("8") ? 256 : 65536; return {type, keys: list(rand(7), () => type[0] === "i" ? rand(span) - span / 2 : rand(span))}; },
  };
  // 手順「l = …」：r が増えたら足す行、いつも right[l] の行、l < r なら remove、そうでなければ r++（前の手順の r から次の r の始まりを求める）
  const expected = {
    two_pointers: steps => { let start = 0; return steps.map(st => {
      if (st.title === "入力") return [1];
      if (st.title === "結果") return [8];
      const {l, r} = st.state, want = [...(r > start ? [4] : []), 5, l < r ? 6 : 7]; start = l < r ? r : r + 1; return want; }); },
    // 手順「i = …」：i > 0 で left = i なら捨てて始め直した（5 行目）。best を更新したら 8 行目（同点は区間の辞書順で小さい方）
    maximum_subarray: (steps, inp) => { let best = inp.allow_empty === "true" ? {sum: 0n, left: 0, right: 0} : null; return steps.map((st, k) => {
      if (st.title === "入力") return [1, 2];
      if (st.title === "結果") return [9];
      const i = k - 1, sum = BigInt(st.state.sum), left = st.state.left;
      const better = !best || best.sum < sum || (sum === best.sum && (left < best.left || (left === best.left && i + 1 < best.right)));
      if (better) best = {sum, left, right: i + 1};
      return [...(i && left === i ? [5] : []), 6, ...(better ? [8] : [])]; }); },
    radix_sort: steps => steps.map(st => st.title === "radix_sort_by" ? [1, 2] : [4, 5, 6, 8, 9]),
  };
  // for・while の見出しと if の条件だけの行、基数ソートの最後に並べ直す行
  const unused = {two_pointers: [2, 3], maximum_subarray: [3, 4, 7], radix_sort: [3, 7, 10]};
  for (const id of Object.keys(inputs)) {
    const m = byId[id], hit = new Set();
    for (let trial = 0; trial < 200; ++trial) {
      const inp = inputs[id]();
      const {steps} = m.run(inp);
      assert.deepEqual(steps.map(st => st.line === undefined ? undefined : [].concat(st.line)), expected[id](steps, inp), `${id}: ${JSON.stringify(inp)}`);
      for (const st of steps) for (const line of [].concat(st.line ?? [])) { assert.ok(line >= 1 && line <= m.code.length); hit.add(line); }
    }
    assert.deepEqual(m.code.map((_, i) => i + 1).filter(line => !hit.has(line) && !unused[id].includes(line)), [], `${id}: lines never highlighted`);
    for (const line of m.code) assert.ok([...line].reduce((w, ch) => w + (ch.charCodeAt(0) > 0x2e7f ? 2 : 1), 0) <= 30, `${id}: "${line}" is wider than 30 columns`);
  }
  for (const m of page.modes.filter(m => !inputs[m.id])) {
    assert.equal(m.code, undefined, `${m.id}: no pseudo-code`);
    assert.ok(m.run(m.examples[0].input).steps.every(st => !("line" in st)), `${m.id}: no line`);
  }
}

console.log(`basic utility model: ${CPP.length} C++ fixtures, ${exampleCount} examples (${rejected} rejected on purpose), ${oracle} independent checks, ${ERRORS.length} input errors, ${runs} runs / ${steps} steps and pseudo-code lines passed`);

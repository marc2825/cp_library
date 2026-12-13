/* 図解ページの共通の枠（visualizations/DESIGN.md）。
 * 各ページは figures.js・adapters.js の後にこのファイルを読み、Viewer.start(page) を呼ぶ。
 *
 * page = {folder, category, categoryName, groupId, groupName, defaultMode, modes: [mode, ...]}
 * mode = {
 *   id, title, menuGroup?, keywords?, doc, source, // doc・source はページからの相対パス。keywords は検索用の別名
 *   fields: [{key, label, hint?, type, options?, empty?, rows?}],  // type: number | string | choice | numbers | strings | rows | lines | json | text（複数行をそのまま）。rows はテキスト欄の行数
 *   ops?: {name: {label, args: [[key, label, type?]], query?, hint?}}, opsKey?,  // ops が無ければ一度に処理する図解
 *   addHint?, examples: [{name, input}], points: [...], omissions: [...],
 *   legend?: [[swatchClass, text]], stageNote?, resultLabels?: {key: label}, resultNames?: [配列の結果の各要素の名前],
 *   answerHeads?: [操作の列名, 答えの列名]（既定は「問い合わせ」「答え」。query の操作の答えを表にする）,
 *   run(input) → {steps: [step], answers?: {opIndex: value}, result?},
 *   draw(element, step, previousStep, context), aux?(element, step, previousStep, context) → 見出し | null,
 *   code?: [擬似コードの行, ...]（4〜17 行。字下げは空白。用意できた図解だけが持つ）
 * }
 * step = {title, detail, op（-1 は初期状態）, state?: {名前: 値}, line?: いま実行している行（1 始まり）か行の配列, calls?: 呼び出し中の経路（再帰するもの）}
 */
(function (root) {
  "use strict";
  const doc = root.document;
  const storage = {
    get(key) { try { return root.localStorage.getItem(key); } catch { return null; } },
    set(key, value) { try { root.localStorage.setItem(key, value); } catch { /* 保存できなくても動く */ } },
  };
  const THEME_KEY = "cp-visualizations-theme", SPEED_KEY = "cp-visualizations-speed", CODE_KEY = "cp-visualizations-code";
  const SPEEDS = [["1200", "ゆっくり"], ["700", "ふつう"], ["300", "速い"]];
  const CHANGE_LIMIT = 12;

  function applyTheme(theme) {
    if (theme === "light" || theme === "dark") doc.documentElement.dataset.theme = theme;
    else delete doc.documentElement.dataset.theme;
  }
  applyTheme(storage.get(THEME_KEY));

  // ---- 小さな道具 ------------------------------------------------------------
  function h(tag, props, ...children) {
    const el = doc.createElement(tag);
    for (const [key, value] of Object.entries(props || {})) {
      if (value === undefined || value === null || value === false) continue;
      if (key === "class") el.className = value;
      else if (key === "text") el.textContent = value;
      else if (key.startsWith("on")) el.addEventListener(key.slice(2), value);
      else el.setAttribute(key, value === true ? "" : String(value));
    }
    for (const child of children.flat(Infinity)) {
      if (child === null || child === undefined || child === false) continue;
      el.append(child instanceof root.Node ? child : String(child));
    }
    return el;
  }
  function icon(path, size = 16) {
    const span = h("span", {"aria-hidden": "true", class: "icon"});
    span.innerHTML = `<svg width="${size}" height="${size}" viewBox="0 0 16 16" fill="currentColor" stroke="currentColor" stroke-width="1.6" stroke-linejoin="round" stroke-linecap="round">${path}</svg>`;
    return span;
  }
  const ICONS = {
    back: '<path d="M10 3 5 8l5 5" fill="none"/>',
    prevOp: '<path d="M3.5 3v10" fill="none"/><path d="M13 3 6.5 8l6.5 5z"/>',
    prev: '<path d="M11 3 4.5 8l6.5 5z"/>',
    play: '<path d="M4.5 2.5 13 8l-8.5 5.5z"/>',
    pause: '<path d="M4.5 3v10M11.5 3v10" fill="none" stroke-width="2.4"/>',
    next: '<path d="M5 3l6.5 5L5 13z"/>',
    nextOp: '<path d="M12.5 3v10" fill="none"/><path d="M3 3l6.5 5L3 13z"/>',
    search: '<circle cx="7" cy="7" r="4.5" fill="none"/><path d="m10.5 10.5 3 3" fill="none"/>',
    down: '<path d="m3 6 5 5 5-5" fill="none"/>',
  };
  const clone = value => (value === undefined ? undefined : JSON.parse(JSON.stringify(value)));
  const same = (a, b) => JSON.stringify(a) === JSON.stringify(b);
  const isPrimitive = value => value === null || ["string", "number", "boolean", "bigint"].includes(typeof value);
  function formatValue(value) {
    if (value === null || value === undefined) return "—";
    if (Array.isArray(value)) return `[${value.map(formatValue).join(", ")}]`;
    if (typeof value === "object") return `{${Object.entries(value).map(([k, v]) => `${k}: ${formatValue(v)}`).join(", ")}}`;
    return String(value);
  }
  // 全角・半角、大文字・小文字、ひらがな・カタカナ、区切り記号の違いを無視して比べる（一覧ページと同じ）
  const normalize = text => String(text).normalize("NFKC").toLowerCase()
    .replace(/[ぁ-ゖ]/g, c => String.fromCharCode(c.charCodeAt(0) + 0x60))
    .replace(/[\s\-–—_・/.,'’()[\]{}「」『』【】:;|]+/g, "");

  // ---- 入力の読み書き ----------------------------------------------------------
  function inferType(value) {
    if (typeof value === "number") return "number";
    if (typeof value === "string") return "string";
    if (Array.isArray(value)) {
      if (value.every(x => typeof x === "number")) return "numbers";
      if (value.every(x => typeof x === "string")) return "strings";
      if (value.every(x => Array.isArray(x) && x.every(isPrimitive))) return "rows";
    }
    return "json";
  }
  const token = text => (/^[-+]?\d+(\.\d+)?$/.test(text) ? Number(text) : text);
  function showField(type, value) {
    if (value === undefined || value === null) return "";
    if (type === "numbers" || type === "strings") return value.join(" ");
    if (type === "lines") return value.map(item => (Array.isArray(item) ? item.join(" ") : item)).join("\n");
    if (type === "rows" || type === "matrix") return value.map(row => row.join(" ")).join("\n");
    if (type === "json") return JSON.stringify(value);
    return String(value);
  }
  function readField(field, text) {
    const raw = text.trim(), name = `「${field.label}」`;
    if (field.type === "number") {
      if (!raw) throw new Error(`${name}が空です。数を入れてください。`);
      const value = Number(raw);
      if (!Number.isFinite(value)) throw new Error(`${name}の「${raw}」は数ではありません。半角の数字で入れてください。`);
      return value;
    }
    if (field.type === "string" || field.type === "choice") return raw === "" && "empty" in field ? field.empty : raw;
    // 複数行の文字列（C++ のファイルの中身など）。前後の空白だけ落とし、行と字下げはそのまま渡す
    if (field.type === "text") return raw;
    if (field.type === "lines") {
      const lines = raw ? raw.split("\n").map(line => line.trim()).filter(Boolean).map(line => line.split(/[\s,]+/)) : [];
      return lines.every(line => line.length === 1) ? lines.map(line => line[0]) : lines;
    }
    if (field.type === "numbers") {
      if (!raw) return [];
      return raw.split(/[\s,]+/).map((part, i) => {
        const value = Number(part);
        if (!Number.isFinite(value)) throw new Error(`${name}の ${i + 1} 個目「${part}」は数ではありません。空白で区切った数を入れてください。`);
        return value;
      });
    }
    if (field.type === "strings") return raw ? raw.split(/[\s,]+/) : [];
    if (field.type === "rows") return raw ? raw.split(/\n|;/).map(line => line.trim()).filter(Boolean).map(line => line.split(/[\s,]+/).map(token)) : [];
    // 行列：rows と同じく 1 行が 1 つの行。値は文字列のまま渡す（long long や多倍長の値を Number に丸めない）
    if (field.type === "matrix") return raw ? raw.split(/\n|;/).map(line => line.trim()).filter(Boolean).map(line => line.split(/[\s,]+/)) : [];
    try { return JSON.parse(raw); } catch { throw new Error(`${name}の書き方が読めません。例の形に合わせてください。`); }
  }
  const opLine = op => op.join(" ");
  function parseOp(line, defs, where = "") {
    const parts = line.trim().split(/\s+/).filter(Boolean);
    if (!parts.length) return null;
    const [name, ...args] = parts, def = defs[name];
    if (!def) throw new Error(`${where}「${name}」は使えない操作です。使える操作：${Object.keys(defs).join("、")}`);
    if (args.length !== def.args.length) {
      const form = [name, ...def.args.map(arg => arg[0])].join(" ");
      throw new Error(`${where}${name} の引数は ${def.args.length} 個です（${form}）。`);
    }
    return [name, ...args.map((text, i) => {
      if ((def.args[i][2] || "number") === "string") return text;
      const value = Number(text);
      if (!Number.isFinite(value)) throw new Error(`${where}${name} の「${def.args[i][1]}」に数ではない「${text}」があります。`);
      return value;
    })];
  }

  // ---- 状態 ------------------------------------------------------------------
  let page, mode, input, steps = [], segments = [], answers = {}, finalResult, position = 0, timer = null;
  let speed = SPEEDS.some(([value]) => value === storage.get(SPEED_KEY)) ? storage.get(SPEED_KEY) : "700";
  let textEditing = false;
  const els = {};

  function diff(before, after) {
    if (!before || !after) return [];
    const changes = [];
    for (const [name, value] of Object.entries(after)) {
      const old = Object.prototype.hasOwnProperty.call(before, name) ? before[name] : undefined;
      if (old === undefined || String(old) !== String(value)) changes.push({name, before: old, after: value});
    }
    for (const [name, value] of Object.entries(before)) if (!Object.prototype.hasOwnProperty.call(after, name)) changes.push({name, before: value, after: undefined});
    return changes;
  }

  function prepare(out) {
    const list = out.steps.map(step => ({...step, op: step.op ?? -1, title: String(step.title ?? ""), detail: String(step.detail ?? "")}));
    if (!list.length) throw new Error("手順がありません。入力を確かめてください。");
    list.forEach((step, i) => { step.changes = i ? diff(list[i - 1].state, step.state) : []; });
    const segs = [];
    list.forEach((step, i) => {
      const last = segs[segs.length - 1];
      if (last && last.op === step.op) last.end = i + 1;
      else segs.push({op: step.op, start: i, end: i + 1});
    });
    return {list, segs};
  }

  function run(nextInput, where = {}) {
    const out = mode.run(clone(nextInput));
    const {list, segs} = prepare(out);
    stop();
    input = clone(nextInput); steps = list; segments = segs; answers = out.answers || {}; finalResult = out.result;
    if (where.op !== undefined) {
      const seg = segments.find(s => s.op >= where.op);
      position = seg ? seg.start : steps.length - 1;
    } else if (where.keep !== undefined) position = Math.min(where.keep, steps.length - 1);
    else position = 0;
    syncInputs(); buildTimeline(); render(); writeHash();
    return true;
  }

  // ---- URL -------------------------------------------------------------------
  function readHash() {
    const raw = root.location.hash.slice(1), amp = raw.indexOf("&");
    let id = amp < 0 ? raw : raw.slice(0, amp);
    try { id = decodeURIComponent(id); } catch { /* そのまま使う */ }
    const params = new URLSearchParams(amp < 0 ? "" : raw.slice(amp + 1));
    return {id, input: params.get("input")};
  }
  function writeHash() {
    const base = `#${mode.id}`;
    const next = same(input, mode.examples[0].input) ? base : `${base}&input=${encodeURIComponent(JSON.stringify(input))}`;
    if (root.location.hash === next) return;
    try { root.history.replaceState(null, "", next); } catch { /* file:// で使えない環境でも図解は動く */ }
  }

  // ---- 画面の組み立て -----------------------------------------------------------
  function build() {
    const themeButton = h("button", {type: "button", class: "button", id: "theme-toggle", onclick: toggleTheme});
    const header = h("header", {class: "header"},
      h("a", {href: "../index.html", id: "back-link"}, icon(ICONS.back), "図解一覧"),
      h("nav", {class: "crumbs", "aria-label": "現在地"},
        h("a", {href: `../index.html#group-${page.groupId}`}, page.groupName), h("span", {"aria-hidden": "true"}, "/"),
        h("a", {href: `../index.html#cat-${page.category}`}, page.categoryName), h("span", {"aria-hidden": "true"}, "/")),
      h("h1", {class: "mode-title"},
        els.modeButton = h("button", {type: "button", class: "button mode-button", id: "mode-button", "aria-haspopup": "dialog",
          title: "同じ分野の図解へ切り替える", onclick: () => openSearch()}, h("span", {id: "mode-name"}), icon(ICONS.down))),
      h("div", {class: "header-tools"},
        h("button", {type: "button", class: "button search-button", id: "open-search", "aria-label": "図解を名前で開く（Ctrl K）", onclick: () => openSearch()},
          icon(ICONS.search), h("span", {class: "label"}, "図解を名前で開く"), h("kbd", {}, "Ctrl K")),
        themeButton,
        els.docLink = h("a", {id: "doc-link", href: "#"}, "解説"),
        els.codeLink = h("a", {id: "code-link", href: "#"}, "C++ 実装")));
    els.themeButton = themeButton;

    const transportButton = (id, label, iconPath, text, onclick) =>
      h("button", {type: "button", class: "button", id, "aria-label": text ? null : label, title: label, onclick},
        iconPath && icon(iconPath, 14), text);
    els.play = transportButton("play", "再生", ICONS.play, "再生", togglePlay);
    const speedSelect = h("select", {class: "select", id: "speed", onchange: event => { speed = event.target.value; storage.set(SPEED_KEY, speed); if (timer) { stop(); togglePlay(); } }},
      SPEEDS.map(([value, label]) => h("option", {value, selected: value === speed}, label)));

    const body = h("div", {class: "body"},
      h("section", {class: "panel input-panel", "aria-labelledby": "input-heading"},
        h("h2", {id: "input-heading"}, "入力"),
        els.fieldsGroup = h("div", {class: "group", id: "fields-group"},
          els.fields = h("div", {class: "group", id: "fields"}),
          els.applyFields = h("button", {type: "button", class: "button", id: "apply-fields", onclick: applyFields}),
          els.fieldsError = h("p", {class: "error", id: "fields-error", role: "alert"})),
        els.opsGroup = h("div", {class: "group", id: "ops-group"},
          h("div", {class: "group-head"}, h("h3", {}, "操作列"),
            els.textToggle = h("button", {type: "button", class: "button quiet", id: "op-text-toggle", onclick: toggleText}, "テキストで編集")),
          els.opList = h("ol", {class: "ops", id: "op-list"}),
          els.opTextArea = h("div", {class: "group", hidden: true},
            h("label", {class: "field"}, "1 行に 1 操作（例：set 3 5）",
              els.opText = h("textarea", {class: "textarea", id: "op-text", rows: 6, spellcheck: "false"})),
            h("button", {type: "button", class: "button", id: "op-text-apply", onclick: applyText}, "テキストの操作列で実行し直す")),
          els.opsError = h("p", {class: "error", id: "ops-error", role: "alert"})),
        els.addGroup = h("div", {class: "group", id: "add-group"},
          h("h3", {}, "操作を追加"),
          els.opKind = h("select", {class: "select", id: "op-kind", "aria-label": "操作の種類", onchange: buildArgs}),
          els.opArgs = h("div", {class: "arg-grid", id: "op-args"}),
          els.opHint = h("p", {class: "hint", id: "op-hint"}),
          h("button", {type: "button", class: "button primary", id: "op-add", onclick: addOp}, "操作列に追加して実行"),
          els.addError = h("p", {class: "error", id: "add-error", role: "alert"})),
        h("div", {class: "group", id: "examples-group"}, h("h3", {}, "例から始める"),
          els.examples = h("div", {class: "examples", id: "examples"}))),
      h("main", {class: "main", id: "main"},
        h("section", {class: "panel stage", "aria-labelledby": "stage-title"},
          h("div", {class: "stage-head"}, els.stageTitle = h("h2", {class: "stage-title", id: "stage-title"}),
            els.stageNote = h("span", {class: "stage-note", id: "stage-note"})),
          els.figure = h("div", {class: "figure", id: "figure"}),
          els.legend = h("ul", {class: "legend", id: "legend", "aria-label": "凡例"})),
        h("div", {class: "caption", "aria-live": "polite"},
          els.stepTitle = h("h2", {id: "step-title"}), els.stepDetail = h("p", {id: "step-detail"})),
        h("section", {class: "panel transport", "aria-label": "再生"},
          h("div", {class: "transport-row"},
            h("div", {class: "transport-buttons"},
              els.prevOp = transportButton("prev-op", "前の操作へ", ICONS.prevOp, null, () => { stop(); jumpOp(-1); }),
              els.prev = transportButton("prev", "戻る", ICONS.prev, "戻る", () => { stop(); go(position - 1); }),
              els.play,
              els.next = transportButton("next", "次へ", null, ["次へ", icon(ICONS.next, 14)], () => { stop(); go(position + 1); }),
              els.nextOp = transportButton("next-op", "次の操作へ", ICONS.nextOp, null, () => { stop(); jumpOp(1); })),
            els.position = h("span", {class: "position", id: "position", "aria-live": "off"}),
            h("label", {class: "speed"}, "速さ", speedSelect)),
          els.timeline = h("div", {class: "timeline", id: "timeline", role: "slider", tabindex: "0", "aria-label": "手順の位置",
            "aria-valuemin": "1", onclick: timelineClick}),
          h("p", {class: "keys-help"}, "← → で 1 手順、Shift + ← → で操作ごと、Space で再生と停止、Home / End で最初と最後へ。目盛りを押すとその手順へ移ります。")),
        els.details = h("section", {class: "panel details", id: "details", "aria-label": "状態の表", hidden: true})),
      h("aside", {class: "panel side", "aria-label": "状態"},
        h("section", {class: "panel-section"}, h("h2", {}, "この手順で変わった値"), els.changes = h("div", {id: "changes"})),
        els.codeSection = h("section", {class: "panel-section", id: "code-section", hidden: true},
          h("div", {class: "section-head"}, h("h2", {id: "code-title"}, "擬似コード"),
            els.codeToggle = h("button", {type: "button", class: "text-button", id: "code-toggle", "aria-controls": "code", onclick: toggleCode})),
          els.code = h("ol", {class: "code", id: "code", "aria-labelledby": "code-title"}),
          els.calls = h("p", {class: "calls", id: "code-calls", hidden: true})),
        els.resultsSection = h("section", {class: "panel-section", id: "results-section"}, h("h2", {}, "結果"), els.results = h("div", {id: "results"})),
        els.auxSection = h("section", {class: "panel-section", id: "aux-section", hidden: true},
          els.auxTitle = h("h2", {id: "aux-title"}), els.aux = h("div", {id: "aux"})),
        els.pointsSection = h("section", {class: "panel-section"}, h("h2", {}, "押さえること"), els.points = h("ul", {class: "points", id: "points"})),
        els.omissionsSection = h("section", {class: "panel-section"},
          h("details", {id: "omissions-details"}, h("summary", {}, "図で省略していること"), els.omissions = h("ul", {class: "points", id: "omissions"}))),
        h("section", {class: "panel-section"}, h("div", {class: "links"},
          els.sideDoc = h("a", {href: "#", id: "side-doc-link"}, "解説（API・計算量・使用例）"),
          els.sideCode = h("a", {href: "#", id: "side-code-link"}, "C++ の実装")))));

    els.searchInput = h("input", {class: "input", id: "search-input", type: "search", autocomplete: "off", spellcheck: "false",
      placeholder: "名前・英名・略称で探す（例：lazy、BIT、遅延）", "aria-label": "図解を名前で探す", "aria-controls": "search-results",
      oninput: () => renderSearch(), onkeydown: searchKey});
    els.searchResults = h("ul", {class: "search-results", id: "search-results", role: "listbox", "aria-label": "見つかった図解"});
    els.dialog = h("dialog", {class: "search-dialog", id: "search-dialog", "aria-label": "図解を名前で開く"},
      h("form", {method: "dialog"},
        h("div", {class: "search-top"}, els.searchInput, h("button", {class: "button", value: "close"}, "閉じる")),
        els.searchResults));
    els.dialog.addEventListener("click", event => { if (event.target === els.dialog) els.dialog.close(); });

    // data-persist の要素（GitHub Pages で入れる「制作途中」のバナー、tools/build_pages.py）は先頭に残す。
    doc.body.replaceChildren(...doc.body.querySelectorAll(":scope > [data-persist]"), header, body, els.dialog);
    updateThemeButton();
  }

  // ---- モードの読み込み ---------------------------------------------------------
  function selectMode(id, inputText) {
    stop();
    mode = page.modes.find(m => m.id === id) || page.modes.find(m => m.id === page.defaultMode) || page.modes[0];
    mode.fields = (mode.fields || Object.keys(mode.examples[0].input).filter(key => !mode.ops || key !== (mode.opsKey || "ops"))
      .map(key => ({key, label: key}))).map(field => ({...field, type: field.type || inferType(mode.examples[0].input[field.key])}));
    doc.title = `${mode.title} | ${page.categoryName}の図解 | cp_library`;
    root.document.getElementById("mode-name").textContent = mode.title;
    for (const [a, b, href] of [[els.docLink, els.sideDoc, mode.doc], [els.codeLink, els.sideCode, mode.source]]) {
      a.hidden = b.hidden = !href;
      if (href) { a.href = href; b.href = href; }
    }
    // 実装へのリンクの名前は言語に合わせる（開発ツールは Python）
    const language = /\.py$/.test(mode.source || "") ? "Python" : "C++";
    els.codeLink.textContent = `${language} 実装`;
    els.sideCode.textContent = `${language} の実装`;
    textEditing = false;
    buildFields(); buildOpKinds(); buildExamples();
    els.points.replaceChildren(...(mode.points || []).map(text => h("li", {}, text)));
    els.pointsSection.hidden = !(mode.points || []).length;
    els.omissions.replaceChildren(...(mode.omissions || []).map(text => h("li", {}, text)));
    els.omissionsSection.hidden = !(mode.omissions || []).length;
    // 字下げは余白にして、狭い欄で折り返した行も字下げの位置にそろえる
    els.code.replaceChildren(...(mode.code || []).map((text, i) => h("li", {"data-line": i + 1},
      h("span", {style: `padding-left: ${text.length - text.trimStart().length}ch`}, text.trimStart()))));
    els.codeSection.hidden = !(mode.code || []).length;
    showCode();
    els.legend.replaceChildren(...(mode.legend || []).map(([kind, text]) => h("li", {}, h("span", {class: `swatch ${kind}`}), text)));
    els.stageNote.textContent = mode.stageNote || "";
    for (const el of [els.fieldsError, els.opsError, els.addError]) el.textContent = "";
    let initial = mode.examples[0].input;
    if (inputText) {
      try { initial = JSON.parse(inputText); run(initial); return; }
      catch (error) { els.fieldsError.textContent = `URL の入力を実行できなかったため、最初の例を表示しています。\n${error.message}`; initial = mode.examples[0].input; }
    }
    run(initial);
  }

  const hasOps = () => !!(mode.ops && Object.keys(mode.ops).length);
  const opsKey = () => mode.opsKey || "ops";
  const currentOps = () => (hasOps() ? input[opsKey()] || [] : []);

  function buildFields() {
    els.fields.replaceChildren(...mode.fields.map(field => {
      if (field.type === "choice") {
        return h("label", {class: "field"}, field.label,
          h("select", {class: "select", id: `field-${field.key}`, "aria-describedby": field.hint ? `field-${field.key}-hint` : null},
            field.options.map(([value, label]) => h("option", {value}, label))),
          field.hint && h("span", {class: "hint", id: `field-${field.key}-hint`}, field.hint));
      }
      const multi = field.type === "rows" || field.type === "matrix" || field.type === "json" || field.type === "lines" || field.type === "text";
      const control = h(multi ? "textarea" : "input", {class: multi ? "textarea" : "input", id: `field-${field.key}`,
        type: multi ? null : "text", rows: multi ? field.rows || 4 : null, spellcheck: "false", autocomplete: "off",
        inputmode: field.type === "number" ? "numeric" : null, "aria-describedby": field.hint ? `field-${field.key}-hint` : null,
        onkeydown: event => { if (event.key === "Enter" && !multi) { event.preventDefault(); applyFields(); } }});
      return h("label", {class: "field"}, field.label, control, field.hint && h("span", {class: "hint", id: `field-${field.key}-hint`}, field.hint));
    }));
    els.fieldsGroup.hidden = !mode.fields.length;
    els.applyFields.textContent = hasOps() ? "この初期値で実行し直す" : "この入力で実行";
    els.applyFields.classList.toggle("primary", !hasOps());
    els.opsGroup.hidden = els.addGroup.hidden = !hasOps();
  }
  function buildOpKinds() {
    if (!hasOps()) return;
    els.opKind.replaceChildren(...Object.entries(mode.ops).map(([name, def]) =>
      h("option", {value: name}, `${def.label}  ${name}(${def.args.map(arg => arg[0]).join(", ")})`)));
    buildArgs();
  }
  function defaultArgs(name) {
    for (const example of mode.examples) for (const op of example.input[opsKey()] || []) if (op[0] === name) return op.slice(1);
    return mode.ops[name].args.map(() => 0);
  }
  function buildArgs() {
    const name = els.opKind.value, def = mode.ops[name], values = defaultArgs(name);
    els.opArgs.replaceChildren(...def.args.map(([key, label, type], i) => h("label", {class: "field"}, label,
      h("input", {class: "input", id: `op-arg-${i}`, type: "text", inputmode: (type || "number") === "number" ? "numeric" : null,
        autocomplete: "off", spellcheck: "false", value: values[i] ?? "", "data-key": key,
        onkeydown: event => { if (event.key === "Enter") { event.preventDefault(); addOp(); } }}))));
    els.opHint.textContent = def.hint || mode.addHint || "";
    els.opHint.hidden = !els.opHint.textContent;
  }
  function buildExamples() {
    els.examples.replaceChildren(...mode.examples.map((example, i) => h("button", {type: "button", class: "button", "data-example": i,
      onclick: () => { clearErrors(); textEditing = false; try { run(example.input); } catch (error) { els.fieldsError.textContent = error.message; } }}, example.name)));
  }
  function syncInputs() {
    for (const field of mode.fields) {
      const el = root.document.getElementById(`field-${field.key}`);
      if (el) { el.value = showField(field.type, input[field.key]); el.removeAttribute("aria-invalid"); }
    }
    for (const button of els.examples.children) button.setAttribute("aria-pressed", String(same(mode.examples[Number(button.dataset.example)].input, input)));
    if (hasOps()) els.opText.value = currentOps().map(opLine).join("\n");
    els.opTextArea.hidden = !textEditing;
    els.opList.hidden = textEditing;
    els.textToggle.textContent = textEditing ? "一覧に戻る" : "テキストで編集";
  }
  function clearErrors() { for (const el of [els.fieldsError, els.opsError, els.addError]) el.textContent = ""; }

  // ---- 入力の操作 --------------------------------------------------------------
  function applyFields() {
    clearErrors();
    const next = clone(input);
    for (const field of mode.fields) {
      const el = root.document.getElementById(`field-${field.key}`);
      try { next[field.key] = readField(field, el.value); el.removeAttribute("aria-invalid"); }
      catch (error) { el.setAttribute("aria-invalid", "true"); el.focus(); els.fieldsError.textContent = error.message; return; }
    }
    try { run(next); } catch (error) { els.fieldsError.textContent = `この入力では実行できません：${error.message}\n値の範囲を見直してください。`; }
  }
  function addOp() {
    clearErrors();
    const name = els.opKind.value;
    const line = [name, ...[...els.opArgs.querySelectorAll("input")].map(el => el.value.trim() || "?")].join(" ");
    let op;
    try { op = parseOp(line, mode.ops); } catch (error) { els.addError.textContent = error.message; return; }
    const next = clone(input), ops = currentOps();
    next[opsKey()] = [...ops, op];
    try { run(next, {op: ops.length}); }
    catch (error) { els.addError.textContent = `「${line}」を実行できません：${error.message}`; }
  }
  function removeOp(index) {
    clearErrors();
    const next = clone(input), ops = currentOps().slice();
    ops.splice(index, 1); next[opsKey()] = ops;
    try { run(next, {op: Math.max(0, index - 1)}); } catch (error) { els.opsError.textContent = `この操作を消すと実行できません：${error.message}`; }
  }
  function toggleText() {
    textEditing = !textEditing; clearErrors(); syncInputs();
    if (textEditing) els.opText.focus();
  }
  function applyText() {
    clearErrors();
    const ops = [];
    try {
      els.opText.value.split("\n").forEach((line, i) => { const op = parseOp(line, mode.ops, `${i + 1} 行目：`); if (op) ops.push(op); });
    } catch (error) { els.opText.setAttribute("aria-invalid", "true"); els.opsError.textContent = error.message; return; }
    els.opText.removeAttribute("aria-invalid");
    const old = currentOps();
    let first = 0;
    while (first < ops.length && first < old.length && same(ops[first], old[first])) ++first;
    const next = clone(input); next[opsKey()] = ops;
    try { textEditing = false; run(next, {op: first}); }
    catch (error) { textEditing = true; syncInputs(); els.opsError.textContent = `この操作列では実行できません：${error.message}`; }
  }

  // ---- 再生 -------------------------------------------------------------------
  function go(index) {
    position = Math.max(0, Math.min(steps.length - 1, index));
    render();
  }
  function segmentAt(index) { return segments.find(s => s.start <= index && index < s.end); }
  function jumpOp(direction) {
    const seg = segmentAt(position), i = segments.indexOf(seg);
    if (direction < 0) go(position > seg.start ? seg.start : i > 0 ? segments[i - 1].start : 0);
    else go(i + 1 < segments.length ? segments[i + 1].start : steps.length - 1);
  }
  function stop() {
    if (timer) root.clearInterval(timer);
    timer = null;
    if (els.play) { els.play.replaceChildren(icon(ICONS.play, 14), "再生"); els.play.title = "再生"; }
  }
  function togglePlay() {
    if (timer) { stop(); return; }
    if (position >= steps.length - 1) position = 0;
    els.play.replaceChildren(icon(ICONS.pause, 14), "停止"); els.play.title = "停止";
    render();
    timer = root.setInterval(() => {
      if (position < steps.length - 1) go(position + 1);
      if (position >= steps.length - 1) stop();
    }, Number(speed));
  }
  function timelineClick(event) {
    const tick = event.target.closest("[data-step]");
    if (!tick) return;
    stop(); go(Number(tick.dataset.step));
  }
  function onKey(event) {
    if (els.dialog.open) return;
    if ((event.ctrlKey || event.metaKey) && event.key.toLowerCase() === "k") { event.preventDefault(); openSearch(); return; }
    const target = event.target instanceof root.Element ? event.target : null;
    if (target && target.closest("input, textarea, select, [contenteditable]")) return;
    if (event.altKey || event.ctrlKey || event.metaKey) return;
    if (event.key === "/") { event.preventDefault(); openSearch(); return; }
    const actions = {
      ArrowLeft: () => (event.shiftKey ? jumpOp(-1) : go(position - 1)),
      ArrowRight: () => (event.shiftKey ? jumpOp(1) : go(position + 1)),
      Home: () => go(0), End: () => go(steps.length - 1),
    };
    if (event.key === " " && !(target && target.closest("button, a, summary"))) { event.preventDefault(); togglePlay(); return; }
    if (actions[event.key]) { event.preventDefault(); stop(); actions[event.key](); }
  }

  // ---- 描画 -------------------------------------------------------------------
  function opTitle(op) {
    if (op < 0) return "初期状態";
    if (!hasOps()) return "実行";
    const item = currentOps()[op], def = item && mode.ops[item[0]];
    return item ? `${op + 1}. ${def ? def.label : item[0]}（${opLine(item)}）` : "";
  }
  function buildTimeline() {
    els.timeline.replaceChildren(...segments.map(seg => h("div", {class: `tl-op${seg.end - seg.start === 1 ? " single" : ""}`, "data-op": seg.op},
      h("div", {class: "tl-ticks"}, Array.from({length: seg.end - seg.start}, (_, j) => h("span", {class: "tl-tick", "data-step": seg.start + j}))),
      h("span", {class: "tl-label", "data-step": seg.start, title: opTitle(seg.op)},
        seg.op < 0 ? "初期" : hasOps() ? opLine(currentOps()[seg.op] || []) : "実行"))));
    els.timeline.setAttribute("aria-valuemax", String(steps.length));
  }
  function renderOps() {
    if (!hasOps()) return;
    const ops = currentOps(), seg = segmentAt(position);
    if (!ops.length) { els.opList.replaceChildren(h("li", {}, h("p", {class: "ops-empty"}, "操作はまだありません。下の「操作を追加」から足せます。"))); return; }
    els.opList.replaceChildren(...ops.map((op, i) => {
      const own = segments.find(s => s.op === i);
      const status = seg.op === i ? "current" : own ? (own.end <= position ? "done" : "later") : (i < seg.op ? "done" : "later");
      const text = `${i + 1}  ${opLine(op)}`;
      return h("li", {},
        h("button", {type: "button", class: `op-jump ${status === "done" ? "done" : ""}`, "aria-current": status === "current" ? "step" : null,
          onclick: () => { stop(); const target = segments.find(s => s.op >= i); go(target ? target.start : steps.length - 1); }},
          h("span", {class: "op-text"}, text), h("span", {class: "op-status"}, status === "current" ? "表示中" : status === "done" ? "完了" : "これから")),
        h("button", {type: "button", class: "op-remove", "aria-label": `操作 ${i + 1}（${opLine(op)}）を消す`, title: "この操作を消す",
          onclick: () => removeOp(i)}, "×"));
    }));
  }
  function renderChanges(step) {
    if (position === 0) { els.changes.replaceChildren(h("p", {class: "empty"}, "最初の状態です。次へ進むと、変わった値をここに出します。")); return; }
    if (!step.state) { els.changes.replaceChildren(h("p", {class: "empty"}, "この図解では値の一覧を持っていません。図で確かめてください。")); return; }
    if (!step.changes.length) { els.changes.replaceChildren(h("p", {class: "empty"}, "この手順では値は変わっていません。")); return; }
    const shown = step.changes.slice(0, CHANGE_LIMIT);
    els.changes.replaceChildren(...[
      h("table", {class: "kv", id: "changes-table"},
        h("thead", {}, h("tr", {}, h("th", {scope: "col"}, "名前"), h("th", {scope: "col"}, "前"), h("th", {scope: "col"}, "いま"))),
        h("tbody", {}, shown.map(change => h("tr", {},
          h("th", {scope: "row"}, change.name),
          h("td", {class: change.before === undefined ? "" : "was"}, change.before === undefined ? "（なし）" : String(change.before)),
          h("td", {class: "now-value"}, change.after === undefined ? "（なし）" : String(change.after)))))),
      step.changes.length > CHANGE_LIMIT && h("p", {class: "more"}, `ほか ${step.changes.length - CHANGE_LIMIT} 件。図で確かめてください。`)].filter(Boolean));
  }
  const RESULT_LABELS = {answers: "問い合わせの答え", values: "最後の配列", result: "結果", sum: "全体の和", totals: "各版の和", grid: "最後の格子"};
  function resultRows(result) {
    if (result === undefined || result === null) return [];
    if (Array.isArray(result) && Object.keys(answers).length === result.length && result.length) return [];
    if (Array.isArray(result) && mode.resultNames && mode.resultNames.length === result.length) return result.map((value, i) => [mode.resultNames[i], value]);
    if (typeof result !== "object" || Array.isArray(result)) return [[(mode.resultLabels || {}).result || "結果", result]];
    const labels = {...RESULT_LABELS, ...(mode.resultLabels || {})};
    return Object.entries(result).filter(([key]) => !(key === "answers" && Object.keys(answers).length))
      .map(([key, value]) => [labels[key] || key, value]);
  }
  function renderResults() {
    const queries = currentOps().map((op, i) => [op, i]).filter(([op]) => mode.ops?.[op[0]]?.query);
    const finished = position === steps.length - 1;
    const finals = resultRows(finalResult);
    els.resultsSection.hidden = !queries.length && !finals.length;
    const parts = [];
    if (queries.length) {
      parts.push(h("table", {class: "kv", id: "answers"},
        h("thead", {}, h("tr", {}, (mode.answerHeads || ["問い合わせ", "答え"]).map(text => h("th", {scope: "col"}, text)))),
        h("tbody", {}, queries.map(([op, i]) => {
          const own = segments.find(s => s.op === i), after = segments.find(s => s.op > i);
          const known = own ? own.end - 1 <= position : after ? position >= after.start : finished;
          return h("tr", {class: known ? "" : "pending"}, h("th", {scope: "row"}, `${i + 1}. ${opLine(op)}`),
            h("td", {}, known ? (i in answers ? formatValue(answers[i]) : "—") : "これから"));
        }))));
    }
    if (finals.length) {
      parts.push(h("p", {class: "table-title"}, "すべての操作を終えた結果"));
      parts.push(finished
        ? h("table", {class: "kv", id: "final-result"}, h("tbody", {}, finals.map(([key, value]) => h("tr", {}, h("th", {scope: "row"}, key), h("td", {}, formatValue(value))))))
        : h("p", {class: "empty"}, "最後の手順で表示します。End キーで最後へ移れます。"));
    }
    els.results.replaceChildren(...parts);
  }
  function render() {
    const step = steps[position], prev = position ? steps[position - 1] : null, seg = segmentAt(position);
    const context = {h, mode, input, position, steps, op: step.op, opItem: currentOps()[step.op], formatValue, details: els.details};
    els.stageTitle.textContent = opTitle(step.op);
    els.figure.replaceChildren();
    els.details.replaceChildren();
    try { mode.draw(els.figure, step, prev, context); }
    catch (error) { els.figure.replaceChildren(h("p", {class: "figure-empty"}, `図を描けませんでした：${error.message}`)); }
    els.details.hidden = !els.details.childElementCount;
    els.stepTitle.textContent = step.title;
    els.stepDetail.textContent = step.detail;
    els.stepDetail.hidden = !step.detail;
    els.prev.disabled = els.prevOp.disabled = position === 0;
    els.next.disabled = els.nextOp.disabled = position === steps.length - 1;
    els.play.disabled = steps.length < 2;
    const opCount = currentOps().length, opIndex = seg.op;
    const opText = !hasOps() ? "" : opIndex < 0 ? "初期状態 ・ " : `操作 ${opIndex + 1} / ${opCount} ・ `;
    els.position.replaceChildren(opText, h("strong", {}, `手順 ${position + 1} / ${steps.length}`));
    els.timeline.setAttribute("aria-valuenow", String(position + 1));
    els.timeline.setAttribute("aria-valuetext", `${opTitle(step.op)}、手順 ${position + 1} / ${steps.length}：${step.title}`);
    for (const group of els.timeline.children) group.classList.toggle("current", Number(group.dataset.op) === seg.op);
    for (const tick of els.timeline.querySelectorAll(".tl-tick")) {
      const i = Number(tick.dataset.step);
      tick.className = `tl-tick${i < position ? " done" : ""}${steps[i].changes.length ? " changed" : ""}${i === position ? " now" : ""}`;
    }
    const current = els.timeline.querySelector(".tl-tick.now");
    if (current && current.scrollIntoView && els.timeline.scrollWidth > els.timeline.clientWidth) current.scrollIntoView({block: "nearest", inline: "nearest"});
    renderOps(); renderChanges(step); renderResults();
    let auxTitle = null;
    if (mode.aux) { els.aux.replaceChildren(); auxTitle = mode.aux(els.aux, step, prev, context); }
    els.auxSection.hidden = !auxTitle;
    els.auxTitle.textContent = auxTitle || "";
    renderCode(step);
  }
  // 擬似コードのいまの行を塗る。行の対応がない手順（初期状態など）はどの行も塗らない
  function renderCode(step) {
    if (!(mode.code || []).length) return;
    const lines = new Set([].concat(step.line ?? []));
    for (const li of els.code.children) {
      const on = lines.has(Number(li.dataset.line));
      li.classList.toggle("now", on);
      if (on) li.setAttribute("aria-current", "step"); else li.removeAttribute("aria-current");
    }
    els.calls.textContent = step.calls ? `呼び出し中：${step.calls}` : "";
    els.calls.hidden = !step.calls || els.code.hidden;
  }
  // たたんだかどうかは図解をまたいで覚える
  function showCode() {
    const closed = storage.get(CODE_KEY) === "closed";
    els.code.hidden = closed;
    els.calls.hidden = closed || !els.calls.textContent;
    els.codeToggle.textContent = closed ? "ひらく" : "たたむ";
    els.codeToggle.setAttribute("aria-expanded", String(!closed));
  }
  function toggleCode() {
    storage.set(CODE_KEY, storage.get(CODE_KEY) === "closed" ? "open" : "closed");
    showCode();
  }

  // ---- 表示切替 -----------------------------------------------------------------
  const darkNow = () => (doc.documentElement.dataset.theme ? doc.documentElement.dataset.theme === "dark" : root.matchMedia?.("(prefers-color-scheme: dark)").matches);
  function updateThemeButton() { els.themeButton.textContent = darkNow() ? "ライト表示にする" : "ダーク表示にする"; }
  function toggleTheme() {
    const next = darkNow() ? "light" : "dark";
    applyTheme(next); storage.set(THEME_KEY, next); updateThemeButton();
  }

  // ---- 図解を名前で開く -----------------------------------------------------------
  let searchItems = null, searchSelected = 0;
  function allEntries() {
    if (searchItems) return searchItems;
    const here = page.modes.map(m => ({title: m.title, page: page.folder, mode: m.id, category: page.categoryName, group: m.menuGroup || "", terms: `${m.id} ${m.menuGroup || ""} ${m.keywords || ""}`}));
    const seen = new Set(here.map(e => `${e.page}#${e.mode}`));
    const others = (root.VisualizationEntries || []).filter(e => !seen.has(`${e.page}#${e.mode}`));
    const terms = new Map((root.VisualizationEntries || []).map(e => [`${e.page}#${e.mode}`, e.terms]));
    searchItems = [...here, ...others].map(e => ({...e, key: normalize(`${e.title} ${e.mode} ${e.category} ${terms.get(`${e.page}#${e.mode}`) || ""} ${e.terms || ""}`)}));
    return searchItems;
  }
  function openSearch() {
    stop();
    els.searchInput.value = "";
    renderSearch();
    if (typeof els.dialog.showModal === "function") els.dialog.showModal(); else els.dialog.setAttribute("open", "");
    els.searchInput.focus();
  }
  function entryHref(entry) { return entry.page === page.folder ? `#${entry.mode}` : `../${entry.page}/index.html#${entry.mode}`; }
  function renderSearch() {
    const query = els.searchInput.value, terms = query.normalize("NFKC").split(/\s+/).map(normalize).filter(Boolean);
    const items = allEntries();
    const found = terms.length ? items.filter(e => terms.every(t => e.key.includes(t))).slice(0, 50) : items.filter(e => e.page === page.folder);
    searchSelected = Math.max(0, found.findIndex(e => e.page === page.folder && e.mode === mode.id));
    const rows = [];
    let lastGroup = null;
    found.forEach((entry, i) => {
      const group = terms.length ? (entry.page === page.folder ? `${page.categoryName}（このページ）` : entry.category) : entry.group;
      if (group && group !== lastGroup) rows.push(h("li", {class: "group-label", role: "presentation"}, group));
      lastGroup = group;
      const current = entry.page === page.folder && entry.mode === mode.id;
      rows.push(h("li", {role: "option", id: `search-option-${i}`, "aria-selected": String(i === searchSelected)},
        h("a", {href: entryHref(entry), class: current ? "current" : "", tabindex: "-1", onclick: () => els.dialog.close()},
          entry.title, h("small", {}, entry.page === page.folder ? page.categoryName : entry.category))));
    });
    if (!found.length) rows.push(h("li", {role: "presentation"}, h("p", {class: "search-empty"}, "一致する図解がありません。英名・略称・日本語の一部でも探せます。")));
    els.searchResults.replaceChildren(...rows);
    els.searchInput.setAttribute("aria-activedescendant", found.length ? `search-option-${searchSelected}` : "");
    els.searchResults.dataset.count = String(found.length);
    root.document.getElementById(`search-option-${searchSelected}`)?.scrollIntoView?.({block: "nearest"});
  }
  function searchKey(event) {
    const options = [...els.searchResults.querySelectorAll('[role="option"]')];
    if (event.key === "ArrowDown" || event.key === "ArrowUp") {
      event.preventDefault();
      if (!options.length) return;
      searchSelected = (searchSelected + (event.key === "ArrowDown" ? 1 : options.length - 1)) % options.length;
      options.forEach((option, i) => option.setAttribute("aria-selected", String(i === searchSelected)));
      els.searchInput.setAttribute("aria-activedescendant", options[searchSelected].id);
      options[searchSelected].scrollIntoView?.({block: "nearest"});
    } else if (event.key === "Enter") {
      event.preventDefault();
      const link = options[searchSelected]?.querySelector("a");
      if (link) { els.dialog.close(); link.click(); }
    }
  }

  // ---- 起動 -------------------------------------------------------------------
  function start(config) {
    page = config;
    build();
    doc.addEventListener("keydown", onKey);
    root.addEventListener("hashchange", () => {
      const {id, input: text} = readHash();
      if (id === mode.id && (text === null ? same(input, mode.examples[0].input) : text === JSON.stringify(input))) return;
      selectMode(id, text);
    });
    root.matchMedia?.("(prefers-color-scheme: dark)").addEventListener?.("change", updateThemeButton);
    const {id, input: text} = readHash();
    selectMode(id, text);
  }

  root.Viewer = {start, h, formatValue, normalize, parseOp, readField,
    get modes() { return page ? page.modes.map(m => ({id: m.id, title: m.title, examples: m.examples.length, ops: !!(m.ops && Object.keys(m.ops).length)})) : []; },
    get current() { return {mode: mode && mode.id, input: clone(input), position, steps: steps.length, segments: clone(segments), answers: clone(answers), result: clone(finalResult)}; }};
})(typeof window !== "undefined" ? window : globalThis);

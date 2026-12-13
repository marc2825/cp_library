// tools/build_docs_html.py が html/assets/docs.js へ複写する。編集はこのファイルで行う。
// ライトとダークの切替、コードのコピーボタン、目次で今読んでいる見出しの強調を担う。JS が無くても本文は読める。
(() => {
  "use strict";

  // 図解ページ（viewer.js）・図解一覧（index.js）と同じ保存先と文言を使う
  const THEME_KEY = "cp-visualizations-theme";
  const storage = {
    get(key) { try { return window.localStorage.getItem(key); } catch { return null; } },
    set(key, value) { try { window.localStorage.setItem(key, value); } catch { /* 保存できなくても動く */ } },
  };
  const root = document.documentElement;
  const applyTheme = theme => { if (theme === "light" || theme === "dark") root.dataset.theme = theme; else delete root.dataset.theme; };
  const darkNow = () => (root.dataset.theme ? root.dataset.theme === "dark" : window.matchMedia?.("(prefers-color-scheme: dark)").matches);
  applyTheme(storage.get(THEME_KEY));
  const themeButton = document.getElementById("theme-toggle");
  if (themeButton) {
    const label = () => { themeButton.textContent = darkNow() ? "ライト表示にする" : "ダーク表示にする"; };
    themeButton.addEventListener("click", () => { const next = darkNow() ? "light" : "dark"; applyTheme(next); storage.set(THEME_KEY, next); label(); });
    label();
    themeButton.hidden = false;
  }

  function copyText(text) {
    if (navigator.clipboard && window.isSecureContext) return navigator.clipboard.writeText(text);
    return new Promise((resolve, reject) => {
      const area = document.createElement("textarea");
      area.value = text;
      area.setAttribute("readonly", "");
      area.style.position = "fixed";
      area.style.opacity = "0";
      document.body.appendChild(area);
      area.select();
      try { document.execCommand("copy") ? resolve() : reject(new Error("copy failed")); }
      catch (error) { reject(error); }
      finally { area.remove(); }
    });
  }

  for (const pre of document.querySelectorAll(".markdown-body pre")) {
    const code = pre.querySelector("code");
    if (!code) continue;
    const button = document.createElement("button");
    button.type = "button";
    button.className = "copy-button";
    button.textContent = "コピー";
    button.setAttribute("aria-label", "コードをコピー");
    button.addEventListener("click", () => {
      copyText(code.textContent).then(
        () => { button.textContent = "コピーしました"; button.dataset.state = "done"; },
        () => { button.textContent = "コピーできません"; button.dataset.state = "error"; },
      ).finally(() => setTimeout(() => { button.textContent = "コピー"; delete button.dataset.state; }, 1600));
    });
    pre.appendChild(button);
  }

  const links = [...document.querySelectorAll(".toc a[href^='#']")];
  if (!links.length || !("IntersectionObserver" in window)) return;
  const byId = new Map(links.map(link => [decodeURIComponent(link.hash.slice(1)), link]));
  const headings = [...byId.keys()].map(id => document.getElementById(id)).filter(Boolean);
  const visible = new Set();
  const observer = new IntersectionObserver(entries => {
    for (const entry of entries) entry.isIntersecting ? visible.add(entry.target) : visible.delete(entry.target);
    const current = headings.find(heading => visible.has(heading));
    if (!current) return;
    for (const link of links) link.removeAttribute("aria-current");
    byId.get(current.id)?.setAttribute("aria-current", "true");
  }, {rootMargin: "-72px 0px -60% 0px"});
  headings.forEach(heading => observer.observe(heading));
})();

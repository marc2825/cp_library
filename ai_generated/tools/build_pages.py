#!/usr/bin/env python3
"""GitHub Pages に置くサイトを組み立てる（.github/workflows/pages.yml が使う）。

Markdown を変換した html/ と図解の visualizations/ を出力先へ複写し、各 HTML に次を加えます。

- 制作途中であることを示すバナー（body の先頭。図解ページでは viewer.js が data-persist の要素を残す）
- <meta name="cp-source-base">：図解ページが後から作るリンクを、doc-links.js が GitHub へ向け直すための基点
- サイトに置かないファイル（ヘッダ・examples・verify など）への相対リンクは、GitHub のファイル表示へ
  書き換える。.md は html/ に変換済みのページがあればそちらへ向ける

出力先の index.html は html/README.html へ移動するだけのページです。最後に、サイト内の相対リンク・
読み込むファイルが出力先にあるかを確かめ、無ければ終了コード 1 で止まります。手元の html/ と
visualizations/ は変更しません。

  python3 tools/build_pages.py                  # build/pages に出力
  python3 tools/build_pages.py --out ../_site --repo-url https://github.com/OWNER/REPO --ref main

必要なもの：Python 3.10 以上と git（標準ライブラリだけで動きます）。
"""
from __future__ import annotations

__all__ = ["main"]

import argparse
import html
import os
import posixpath
import re
import shutil
import subprocess
import sys
from pathlib import Path
from urllib.parse import quote, unquote

ROOT = Path(__file__).resolve().parents[1]
SITE_DIRS = ("html", "visualizations")
BANNER = (
    '<div class="pages-wip-banner" data-persist role="note" style="margin:0;padding:8px 16px;'
    'background:var(--changed-soft,#fdebd3);color:var(--changed-ink,#8a4104);'
    'border-bottom:1px solid var(--line,#d5dae1);font:13px/1.6 var(--sans,system-ui,sans-serif);'
    'text-align:center">このサイトは<strong>制作途中</strong>です。内容やページの場所は予告なく変わることがあります。'
    '最新のソースは<a href="{repo}" style="color:inherit">GitHub のリポジトリ</a>にあります。</div>'
)
REDIRECT = """<!doctype html>
<html lang="ja">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="refresh" content="0; url=html/README.html">
<link rel="canonical" href="html/README.html">
<title>cp_library</title>
</head>
<body>
<p><a href="html/README.html">cp_library の文書と図解の入口</a>へ移動します。</p>
</body>
</html>
"""
SCHEME = re.compile(r"^[a-zA-Z][a-zA-Z0-9+.-]*:")
ANCHOR_HREF = re.compile(r'(<a\b[^>]*?\shref=")([^"]*)(")', re.IGNORECASE)
LOCAL_REF = re.compile(r'<(?:a|link|script|img|iframe)\b[^>]*?\s(?:href|src)="([^"]*)"', re.IGNORECASE)
BODY_OPEN = re.compile(r"<body\b[^>]*>(?:\s*<a class=\"skip-link\"[^>]*>.*?</a>)?", re.IGNORECASE | re.DOTALL)


def git(*args: str) -> str:
    return subprocess.run(["git", *args], cwd=ROOT, check=True, capture_output=True, text=True).stdout


def default_repo_url() -> str:
    server, repository = os.environ.get("GITHUB_SERVER_URL"), os.environ.get("GITHUB_REPOSITORY")
    if server and repository:
        return f"{server}/{repository}"
    url = git("remote", "get-url", "origin").strip()
    url = re.sub(r"^git@([^:]+):", r"https://\1/", url)
    url = re.sub(r"^(https?://)[^@/]*@", r"\1", url)  # 認証情報を URL に残さない
    return url.removesuffix(".git")


def split_ref(value: str) -> tuple[str, str]:
    """href を（パス, ?以降と#以降）に分ける。"""
    cut = min((i for i in (value.find("?"), value.find("#")) if i >= 0), default=len(value))
    return value[:cut], value[cut:]


class Site:
    def __init__(self, out: Path, repo_url: str, ref: str) -> None:
        self.out = out
        self.repo_url = repo_url.rstrip("/")
        self.ref = ref
        self.prefix = ROOT.relative_to(Path(git("rev-parse", "--show-toplevel").strip()).resolve()).as_posix()
        listed = git("ls-files", "-z", "--", *SITE_DIRS).split("\0")
        self.files = sorted(name for name in listed if name and (ROOT / name).is_file())
        self.present = set(self.files) | {"index.html"}

    def github_url(self, relative: str, is_dir: bool) -> str | None:
        """ai_generated/ からの相対パスを GitHub の表示 URL に変える。リポジトリの外なら None。"""
        repo_path = posixpath.normpath(posixpath.join(self.prefix, relative)) if self.prefix not in ("", ".") else relative
        if repo_path == ".." or repo_path.startswith("../"):
            return None
        kind = "tree" if is_dir else "blob"
        path = "" if repo_path == "." else "/" + quote(repo_path)
        return f"{self.repo_url}/{kind}/{self.ref}{path}"

    def rewrite_href(self, page: str, raw: str) -> str:
        value = html.unescape(raw)
        if not value or value.startswith(("#", "/")) or SCHEME.match(value):
            return raw
        path, rest = split_ref(value)
        if not path:
            return raw
        base = posixpath.dirname(page)
        target = posixpath.normpath(posixpath.join(base, unquote(path)))
        is_dir = path.endswith("/") or (ROOT / target).is_dir()
        if target.endswith(".md") and not target.startswith("../"):
            mirror = f"html/{target[:-3]}.html"
            if mirror in self.present:
                return html.escape(quote(posixpath.relpath(mirror, base)) + rest, quote=True)
        if target in self.present or (is_dir and posixpath.join(target, "index.html") in self.present):
            return raw
        url = self.github_url(target, is_dir)
        return raw if url is None else html.escape(url + rest, quote=True)

    def transform(self, page: str, text: str) -> str:
        text = ANCHOR_HREF.sub(lambda m: m.group(1) + self.rewrite_href(page, m.group(2)) + m.group(3), text)
        source_base = self.github_url(".", False) + "/"
        meta = f'<meta name="cp-source-base" content="{html.escape(source_base, quote=True)}">\n'
        text, count = re.subn(r"</head>", meta + "</head>", text, count=1, flags=re.IGNORECASE)
        if not count:
            raise ValueError(f"{page}: </head> がありません")
        banner = BANNER.format(repo=html.escape(self.repo_url, quote=True))
        text, count = BODY_OPEN.subn(lambda m: m.group(0) + "\n" + banner, text, count=1)
        if not count:
            raise ValueError(f"{page}: <body> がありません")
        return text

    def build(self) -> None:
        if self.out.exists():
            if any(self.out.iterdir()) and not (self.out / "html" / "README.html").is_file():
                raise SystemExit(f"{self.out} は空でなく、以前の出力にも見えないので消しません")
            shutil.rmtree(self.out)
        for name in self.files:
            source, target = ROOT / name, self.out / name
            target.parent.mkdir(parents=True, exist_ok=True)
            if name.endswith(".html"):
                target.write_text(self.transform(name, source.read_text(encoding="utf-8")), encoding="utf-8")
            else:
                shutil.copyfile(source, target)
        (self.out / "index.html").write_text(self.transform("index.html", REDIRECT), encoding="utf-8")

    def broken_links(self) -> list[str]:
        problems = []
        for page in sorted(self.present):
            if not page.endswith(".html"):
                continue
            text = (self.out / page).read_text(encoding="utf-8")
            for raw in LOCAL_REF.findall(text):
                value = html.unescape(raw)
                if not value or value.startswith(("#", "/")) or SCHEME.match(value):
                    continue
                path, _ = split_ref(value)
                if not path:
                    continue
                target = posixpath.normpath(posixpath.join(posixpath.dirname(page), unquote(path)))
                found = (self.out / target).is_file() or (self.out / target / "index.html").is_file()
                if not found:
                    problems.append(f"{page}: {value}")
        return problems


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--out", type=Path, default=ROOT / "build" / "pages", help="出力先（中身は作り直す）")
    parser.add_argument("--repo-url", default=None, help="GitHub のリポジトリ URL（既定：GITHUB_REPOSITORY か origin）")
    parser.add_argument("--ref", default="main", help="ソースへのリンクに使うブランチ（既定：main）")
    args = parser.parse_args(argv)
    out = args.out.resolve()
    if out == ROOT or ROOT.is_relative_to(out) or any(out.is_relative_to(ROOT / d) for d in SITE_DIRS):
        parser.error(f"出力先 {out} は ai_generated/ 自身や html/・visualizations/ の中にできません")
    site = Site(out, args.repo_url or default_repo_url(), args.ref)
    site.build()
    problems = site.broken_links()
    for problem in problems:
        print(f"リンク先がサイトにありません: {problem}", file=sys.stderr)
    pages = sum(name.endswith(".html") for name in site.present)
    print(f"{out}: {len(site.present)} files ({pages} pages){'' if not problems else f', {len(problems)} broken links'}")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())

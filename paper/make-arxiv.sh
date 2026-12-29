#!/usr/bin/env bash
# Packs the built paper into arxiv.tar.gz: one main.tex without comments (arXiv
# makes the source public), main.bbl, and only the files the paper uses. Then
# builds that copy on its own, to catch missing files before arXiv does.
# Run it through `make arxiv`, which builds main.pdf first.
set -euo pipefail
cd "$(dirname "$0")"

if grep -rn --include='*.tex' '\\todo{' main.tex sections figures; then
  echo "error: resolve the \\todo notes above first" >&2
  exit 1
fi

rm -rf arxiv arxiv.tar.gz
mkdir arxiv
latexpand --empty-comments main.tex > arxiv/main.tex
cp main.bbl arxiv/

# main.fls lists every file the build read. Absolute paths belong to TeX Live;
# the .tex files are already merged into main.tex.
sed -n 's/^INPUT //p' main.fls | sed 's|^\./||' | sort -u |
  { grep -vE '^/|\.(tex|aux|bbl|out|toc|lof|lot)$' || true; } |
  while IFS= read -r file; do
    mkdir -p "arxiv/$(dirname "$file")"
    cp "$file" "arxiv/$file"
  done

check=$(mktemp -d)
trap 'rm -rf "$check"' EXIT
cp -r arxiv/. "$check"
for _ in 1 2 3; do
  if ! (cd "$check" && pdflatex -interaction=nonstopmode -halt-on-error main.tex > build.txt); then
    tail -n 30 "$check/build.txt" >&2
    echo "error: the packed source does not build on its own" >&2
    exit 1
  fi
done
if grep -E 'undefined (references|citations)|Citation .* undefined|Reference .* undefined' "$check/main.log"; then
  echo "error: the packed source has undefined references" >&2
  exit 1
fi

tar -czf arxiv.tar.gz -C arxiv .
echo "Wrote arxiv.tar.gz:"
tar -tzf arxiv.tar.gz | grep -v '/$'

#!/usr/bin/env bash
# Render every equation of the report slides to PNG, after a change of a .tex (needs pdflatex, pdftocairo).
set -eu
cd "$(dirname "$0")"
tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT
for t in *.tex; do
  pdflatex -interaction=nonstopmode -halt-on-error -output-directory "$tmp" "$t" >/dev/null
  pdftocairo -png -r 600 -transp -singlefile "$tmp/${t%.tex}.pdf" "${t%.tex}"
done

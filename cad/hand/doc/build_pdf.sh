#!/bin/zsh
# Builds extraHand_V2_V3_Design.pdf from the renders and result files.
cd "$(dirname "$0")"; P=$HOME/miniforge3/envs/cadquery/bin/python; mkdir -p fig
$P make_doc.py && "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome" --headless=new --disable-gpu --no-pdf-header-footer --virtual-time-budget=10000 --print-to-pdf=../extraHand_V2_V3_Design.pdf doc.html 2>/dev/null
ls -la ../extraHand_V2_V3_Design.pdf

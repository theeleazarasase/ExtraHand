#!/bin/zsh
cd "$(dirname "$0")"
$HOME/miniforge3/envs/cadquery/bin/python make.py && "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome" --headless=new --disable-gpu --no-pdf-header-footer --virtual-time-budget=10000 --print-to-pdf=../../extraHand_BOM.pdf doc.html 2>/dev/null

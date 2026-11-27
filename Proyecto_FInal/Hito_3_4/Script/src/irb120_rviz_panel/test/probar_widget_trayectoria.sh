#!/usr/bin/env bash
set -euo pipefail
base="$(cd "$(dirname "$0")/.." && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
moc "$base/src/widget_trayectoria.hpp" -o "$tmp/moc_widget_trayectoria.cpp"
g++ -std=c++17 -fPIC $(pkg-config --cflags Qt5Widgets) -I"$base/src" \
  "$base/test/widget_trayectoria_test.cpp" "$base/src/widget_trayectoria.cpp" \
  "$tmp/moc_widget_trayectoria.cpp" -o "$tmp/test" $(pkg-config --libs Qt5Widgets)
QT_QPA_PLATFORM=offscreen "$tmp/test"

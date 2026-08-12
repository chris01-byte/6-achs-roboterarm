#!/usr/bin/env bash
set -euo pipefail

version="${1:-0.1.0}"
architecture="$(dpkg --print-architecture)"
project_root="$(cd "$(dirname "$0")/../.." && pwd)"
package_root="$project_root/build/deb-root"
release_dir="$project_root/release"

cd "$project_root"
python -m PyInstaller --noconfirm --clean packaging/RoboterarmBench.spec

rm -rf "$package_root"
install -d \
  "$package_root/DEBIAN" \
  "$package_root/opt/roboterarm-bench" \
  "$package_root/usr/share/applications" \
  "$package_root/usr/share/icons/hicolor/scalable/apps" \
  "$package_root/usr/share/doc/roboterarm-bench" \
  "$release_dir"

install -m 0755 dist/RoboterarmBench \
  "$package_root/opt/roboterarm-bench/RoboterarmBench"
install -m 0644 packaging/linux/de.chris01.roboterarm-bench.desktop \
  "$package_root/usr/share/applications/de.chris01.roboterarm-bench.desktop"
install -m 0644 packaging/roboterarm-bench.svg \
  "$package_root/usr/share/icons/hicolor/scalable/apps/de.chris01.roboterarm-bench.svg"
install -m 0644 packaging/linux/README-Ubuntu.txt \
  "$package_root/usr/share/doc/roboterarm-bench/README-Ubuntu.txt"

sed \
  -e "s/@VERSION@/$version/g" \
  -e "s/@ARCHITECTURE@/$architecture/g" \
  packaging/linux/control.in > "$package_root/DEBIAN/control"

dpkg-deb --root-owner-group --build "$package_root" \
  "$release_dir/roboterarm-bench_${version}_${architecture}.deb"

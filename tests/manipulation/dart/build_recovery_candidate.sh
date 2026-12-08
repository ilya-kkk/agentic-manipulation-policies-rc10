#!/usr/bin/env bash
# Explicit candidate build, not used by normal compose/startup. Never run on
# real hardware; install only into a NEW scratch directory.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
if [[ $# != 1 || "$1" != /tmp/* ]]; then
  echo "usage: bash $0 /tmp/new-dart-6.13.2-candidate" >&2
  exit 2
fi
root="$1"
mkdir "$root" # Refuse to overwrite any existing source/build/install.
git clone --depth 1 --branch v6.13.2 https://github.com/dartsim/dart.git "$root/source"
test "$(git -C "$root/source" rev-parse HEAD)" = a51e08c210d7892605c6dc0b9ae96fce4446d9fe
test "$(git -C "$root/source" hash-object dart/constraint/JointConstraint.cpp)" = bf032f0ffb2a14f1f201c1d73a3d89c19198d402
git -C "$root/source" apply --check "$here/patches/0001-servo-stop-recovery-v6.13.2.patch"
git -C "$root/source" apply "$here/patches/0001-servo-stop-recovery-v6.13.2.patch"
git -C "$root/source" diff --check
git -C "$root/source" diff --stat
cmake -S "$root/source" -B "$root/build" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=17 \
  -DBUILD_SHARED_LIBS=ON -DDART_BUILD_GUI_OSG=OFF \
  -DDART_BUILD_DARTPY=OFF -DDART_BUILD_EXTRAS=OFF \
  -DDART_TREAT_WARNINGS_AS_ERRORS=OFF \
  -DCMAKE_INSTALL_PREFIX="$root/install" -DCMAKE_INSTALL_LIBDIR=lib
cmake --build "$root/build" --parallel "${DART_BUILD_JOBS:-2}"
cmake --install "$root/build"
echo "Candidate installed in $root/install; NOT deployed to Gazebo."

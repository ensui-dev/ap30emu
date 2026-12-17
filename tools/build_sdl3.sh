#!/bin/sh
# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
#
# Build a static SDL3 for the release builds:
#   tools/build_sdl3.sh PREFIX [extra CMake arguments]
# Downloads the pinned SDL3 source release, checks its SHA-256, builds it as a static library
# (position-independent, so the test library can link it too) and installs it in PREFIX.
# Then: make SDL_STATIC=1 PKG_CONFIG_PATH=PREFIX/lib/pkgconfig
set -eu

SDL_VERSION=3.4.22
SDL_SHA256=60311d7eb782ba4db8dcf29c01c25e04071973a464a31dd96016dcdbe3ec9427

prefix=$1
shift
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

tarball="SDL3-$SDL_VERSION.tar.gz"
curl -fsSL -o "$work/$tarball" "https://github.com/libsdl-org/SDL/releases/download/release-$SDL_VERSION/$tarball"
if command -v sha256sum >/dev/null 2>&1; then sum=$(sha256sum "$work/$tarball"); else sum=$(shasum -a 256 "$work/$tarball"); fi
if [ "${sum%% *}" != "$SDL_SHA256" ]; then
    echo "build_sdl3.sh: $tarball: SHA-256 mismatch (${sum%% *})" >&2
    exit 1
fi
tar -xzf "$work/$tarball" -C "$work"

cmake -S "$work/SDL3-$SDL_VERSION" -B "$work/build" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$prefix" \
    -DCMAKE_INSTALL_LIBDIR=lib \
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
    -DSDL_SHARED=OFF -DSDL_STATIC=ON \
    -DSDL_TEST_LIBRARY=OFF -DSDL_TESTS=OFF -DSDL_EXAMPLES=OFF \
    "$@"
cmake --build "$work/build" --parallel "${SDL_JOBS:-4}"
cmake --install "$work/build"
cp "$work/SDL3-$SDL_VERSION/LICENSE.txt" "$prefix/LICENSE-SDL3.txt"
echo "SDL3 $SDL_VERSION installed in $prefix"

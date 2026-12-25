#!/bin/bash

set -e

cd "$(dirname "$0")"

echo "Configuring CloudApp..."
cmake --preset msvc-release

echo "Building CloudApp..."
cmake --build --preset msvc-release

echo "Build completed!"
#!/bin/sh
# Set up an LLVM/Clang tree with the DSC (DSP56800E/EX) backend and build
# clang + llc.
#   compiler/setup.sh [WORKDIR]     (default: the directory above this repo)
# Creates WORKDIR/llvm-project (LLVM 23.1.6 + our patch, with the backend
# sources symlinked from this repo) and WORKDIR/llvm-build.
set -e
REPO=$(cd "$(dirname "$0")/.." && pwd)
WORK=${1:-$(dirname "$REPO")}
TAG=llvmorg-23.1.6
SRC=$WORK/llvm-project
BUILD=$WORK/llvm-build

if [ ! -d "$SRC" ]; then
    git clone --depth 1 --branch $TAG https://github.com/llvm/llvm-project.git "$SRC"
fi
cd "$SRC"
if git diff --quiet; then
    git apply "$REPO/compiler/patches/llvm-23.1.6-dsc.patch"
fi
ln -sfn "$REPO/compiler/llvm/DSC" llvm/lib/Target/DSC
ln -sf "$REPO/compiler/clang/DSC.h" clang/lib/Basic/Targets/DSC.h
ln -sf "$REPO/compiler/clang/DSC.cpp" clang/lib/Basic/Targets/DSC.cpp
ln -sf "$REPO/compiler/clang/DSCCodeGen.cpp" clang/lib/CodeGen/Targets/DSC.cpp

mkdir -p "$BUILD"
cd "$BUILD"
cmake -G Ninja "$SRC/llvm" \
    -DCMAKE_BUILD_TYPE=Release -DLLVM_ENABLE_ASSERTIONS=ON \
    -DBUILD_SHARED_LIBS=ON -DLLVM_CCACHE_BUILD=ON \
    -DLLVM_TARGETS_TO_BUILD=MSP430 -DLLVM_EXPERIMENTAL_TARGETS_TO_BUILD=DSC \
    -DLLVM_ENABLE_PROJECTS=clang -DLLVM_PARALLEL_LINK_JOBS=2 \
    -DLLVM_OPTIMIZED_TABLEGEN=ON -DLLVM_INCLUDE_BENCHMARKS=OFF \
    -DLLVM_INCLUDE_EXAMPLES=OFF -DLLVM_ENABLE_ZSTD=OFF -DLLVM_ENABLE_LIBXML2=OFF
ninja clang llc FileCheck not count
echo "built: $BUILD/bin/clang, $BUILD/bin/llc"

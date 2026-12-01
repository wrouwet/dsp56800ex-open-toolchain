#!/bin/sh
# Package a self-contained Linux x86-64 toolchain for the MC56F83000-EVK:
# clang/llc with the DSC backend, dsc-as, dsc-objdump, dsc-probe, the
# runtime, a blink + printf example and udev rules.
#   [VERSION=...] tools/make-release.sh [LLVM_BUILD_DIR]  -> dist/dsc-toolchain-<VERSION or date>-linux-x86_64.tar.xz
set -e
REPO=$(cd "$(dirname "$0")/.." && pwd)
BUILD=${1:-$(dirname "$REPO")/llvm-build}
NAME=dsc-toolchain-${VERSION:-$(date +%Y%m%d)}-linux-x86_64
OUT=$REPO/dist/$NAME
rm -rf "$OUT"
mkdir -p "$OUT/bin" "$OUT/lib" "$OUT/tools"

# Compiler: clang and llc, the shared libraries they load, Clang's headers.
cp "$BUILD/bin/clang-23" "$OUT/bin/clang"
cp "$BUILD/bin/llc" "$OUT/bin/llc"
for lib in $(ldd "$BUILD/bin/clang-23" "$BUILD/bin/llc" | awk '/=>/ {print $3}' | sort -u); do
    case "$lib" in
    "$BUILD"/*|*/libstdc++.so*|*/libgcc_s.so*) cp -L "$lib" "$OUT/lib/" ;;
    esac
done
mkdir -p "$OUT/lib/clang"
cp -r "$BUILD/lib/clang/23" "$OUT/lib/clang/"
strip --strip-unneeded "$OUT/bin/clang" "$OUT/bin/llc" 2>/dev/null || true
strip --strip-unneeded "$OUT/lib/"*.so* 2>/dev/null || true
# The build directory is baked into RUNPATH; replace it (same length) with
# a path relative to the binary.
python3 - "$BUILD/lib" "$OUT/bin/clang" "$OUT/bin/llc" "$OUT"/lib/*.so* <<'EOF'
import sys
old = sys.argv[1].encode()
new = b"$ORIGIN/../lib"
new = new + b"/" * (len(old) - len(new))
import os
for path in sys.argv[2:]:
    if not os.path.exists(path):        # static build: no shared libraries
        continue
    data = open(path, "rb").read()
    if old in data:
        open(path, "wb").write(data.replace(old, new))
EOF

# Tools (Python 3 + pyusb), with wrappers in bin/.
cp -r "$REPO/tools/dsc-as" "$REPO/tools/dsc-objdump" "$REPO/tools/dsc-probe" "$REPO/tools/dsc-gdb" \
      "$REPO/tools/uart-console" "$REPO/tools/osjtag-update" "$REPO/tools/inc2h" \
      "$REPO/tools/flash-agent" "$OUT/tools/"
mkdir -p "$OUT/tools/isa"
cp "$REPO"/tools/isa/*.py "$OUT/tools/isa/"
mkdir -p "$OUT/isa"
cp "$REPO/isa/opcodes.json" "$OUT/isa/"
for t in dsc-as dsc-objdump dsc-probe dsc-gdb uart-console osjtag-update; do
    printf '#!/bin/sh\nexec python3 "$(dirname "$0")/../tools/%s" "$@"\n' "$t" > "$OUT/bin/$t"
    chmod +x "$OUT/bin/$t"
done

# Device header, runtime (sources + prebuilt), example, udev rules, docs.
cp -r "$REPO/include" "$OUT/"
mkdir -p "$OUT/runtime"
cp "$REPO"/runtime/*.c "$REPO"/runtime/*.asm "$REPO/runtime/Makefile" "$OUT/runtime/"
make -s -C "$REPO/runtime" LLVM="$BUILD/bin"
cp -r "$REPO/runtime/build" "$OUT/runtime/"
sed -i 's|^LLVM    ?= .*|LLVM    ?= $(abspath $(dir $(lastword $(MAKEFILE_LIST)))../bin)|' "$OUT/runtime/Makefile"
mkdir -p "$OUT/examples"
cp -r "$REPO/examples/hello-c" "$OUT/examples/"
rm -rf "$OUT/examples/hello-c/build"
sed -i 's|^LLVM    ?= .*|LLVM    ?= $(abspath $(TOP)/bin)|; s|^PYTHON  ?= .*|PYTHON  ?= python3|' \
    "$OUT/examples/hello-c/Makefile"
cp -r "$REPO/udev" "$OUT/"
mkdir -p "$OUT/docs"
cp "$REPO/docs/hardware-findings.md" "$REPO/docs/probe-firmware.md" "$REPO/docs/compiler-notes.md" \
   "$REPO/compiler/README.md" "$OUT/docs/"
cp "$REPO/release/README.md" "$OUT/README.md"
cp "$REPO/release/LICENSES.md" "$OUT/LICENSES.md"
cp "$REPO/HOWTO.md" "$OUT/HOWTO.md"

mkdir -p "$REPO/dist"
tar -C "$REPO/dist" -cJf "$REPO/dist/$NAME.tar.xz" "$NAME"
ls -lh "$REPO/dist/$NAME.tar.xz"

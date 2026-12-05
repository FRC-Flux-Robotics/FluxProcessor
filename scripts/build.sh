#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

mkdir -p libs build/classes/main build/classes/test build/libs dist

if [ -f "$ROOT_DIR/../FluxFig/dist/fluxfig.jar" ]; then
  cp "$ROOT_DIR/../FluxFig/dist/fluxfig.jar" "$ROOT_DIR/libs/fluxfig-1.0.0.jar"
fi

rm -rf build/classes/main build/classes/test
mkdir -p build/classes/main build/classes/test

echo "[1/3] Compiling FluxProcessor (Java 17+ compatible bytecode)..."
javac --release 17 -encoding UTF-8 -Xlint:all,-serial -Werror -cp libs/fluxfig-1.0.0.jar -d build/classes/main $(find src/main/java -name "*.java" | sort)
javac --release 17 -encoding UTF-8 -Xlint:all,-serial -Werror -cp build/classes/main:libs/fluxfig-1.0.0.jar -d build/classes/test $(find src/test/java -name "*.java" | sort)

echo "[2/3] Running FluxProcessor unit & integration tests..."
java -ea -Djava.awt.headless=true -cp build/classes/main:build/classes/test:libs/fluxfig-1.0.0.jar frc.flux.processor.FluxProcessorTest

echo "[3/3] Packaging self-contained executable build/libs/flux-processor.jar & dist/flux-processor.jar..."
(
  cd build/classes/main
  jar xf "$ROOT_DIR/libs/fluxfig-1.0.0.jar" frc
)
cat > build/MANIFEST.MF <<'EOF'
Manifest-Version: 1.0
Main-Class: frc.flux.processor.FluxProcessorMain
Implementation-Title: FluxProcessor
Implementation-Version: 2027.1.0
EOF
jar --create --date=1980-01-01T00:00:02Z --file build/libs/flux-processor.jar --manifest build/MANIFEST.MF -C build/classes/main .
cp build/libs/flux-processor.jar dist/flux-processor.jar

echo "Done! Executable JAR: $ROOT_DIR/dist/flux-processor.jar"

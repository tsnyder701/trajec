#!/usr/bin/env bash
# Build OpenCV with Java bindings and install the JAR into the local Maven repo.
# This is needed because the Homebrew opencv formula does not include JNI bindings.
# Run once before the first `lein run`.

set -euo pipefail

OPENCV_VERSION="4.13.0"
GROUP_ID="opencv"
ARTIFACT_ID="opencv"
INSTALL_DIR="$HOME/.opencv-java"
BUILD_DIR="$INSTALL_DIR/build"
JAR_TARGET="$INSTALL_DIR/opencv-${OPENCV_VERSION}.jar"
DYLIB_TARGET="$INSTALL_DIR/libopencv_java$(echo $OPENCV_VERSION | tr -d .).dylib"

# ---- Check if already done --------------------------------------------------

if [ -f "$JAR_TARGET" ] && [ -f "$DYLIB_TARGET" ]; then
  echo "==> OpenCV Java bindings already built."
  JAR="$JAR_TARGET"
  DYLIB="$DYLIB_TARGET"
else
  echo "==> Building OpenCV $OPENCV_VERSION with Java bindings..."
  echo "    This takes ~15-30 minutes on first run."

  # ---- Ensure base opencv is installed via brew (for deps) --------------------
  if ! brew list opencv &>/dev/null; then
    echo "==> Installing OpenCV via Homebrew (for headers and dependencies)..."
    brew install opencv
  fi

  # ---- Find Java home ---------------------------------------------------------
  JAVA_HOME_DIR=$(/usr/libexec/java_home 2>/dev/null || echo "$JAVA_HOME")
  if [ -z "$JAVA_HOME_DIR" ]; then
    echo "ERROR: JAVA_HOME not found. Install a JDK first."
    exit 1
  fi
  echo "==> Java home: $JAVA_HOME_DIR"

  # ---- Download OpenCV source -------------------------------------------------
  mkdir -p "$BUILD_DIR"
  SRC_DIR="$INSTALL_DIR/opencv-${OPENCV_VERSION}"

  if [ ! -d "$SRC_DIR" ]; then
    echo "==> Downloading OpenCV $OPENCV_VERSION source..."
    curl -L "https://github.com/opencv/opencv/archive/${OPENCV_VERSION}.tar.gz" \
      -o "$INSTALL_DIR/opencv-${OPENCV_VERSION}.tar.gz"
    tar -xzf "$INSTALL_DIR/opencv-${OPENCV_VERSION}.tar.gz" -C "$INSTALL_DIR"
  fi

  # ---- CMake configure --------------------------------------------------------
  echo "==> Configuring build..."
  cmake -S "$SRC_DIR" -B "$BUILD_DIR" \
    -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_JAVA=ON \
    -DBUILD_opencv_java=ON \
    -DJAVA_HOME="$JAVA_HOME_DIR" \
    -DJAVA_INCLUDE_PATH="$JAVA_HOME_DIR/include" \
    -DJAVA_INCLUDE_PATH2="$JAVA_HOME_DIR/include/darwin" \
    -DJAVA_AWT_INCLUDE_PATH="$JAVA_HOME_DIR/include" \
    -DCMAKE_PREFIX_PATH="$(brew --prefix)" \
    -DWITH_QT=OFF \
    -DWITH_GTK=OFF \
    -DWITH_FFMPEG=ON \
    -DBUILD_TESTS=OFF \
    -DBUILD_PERF_TESTS=OFF \
    -DBUILD_EXAMPLES=OFF \
    -DBUILD_opencv_apps=OFF \
    -DBUILD_SHARED_LIBS=ON \
    -DBUILD_opencv_python3=OFF \
    -DBUILD_opencv_python2=OFF \
    -DOPENCV_EXTRA_MODULES_PATH="" \
    -DCMAKE_INSTALL_PREFIX="$INSTALL_DIR/install"

  # ---- Build (parallel) -------------------------------------------------------
  echo "==> Building (this will take a while)..."
  NCPUS=$(sysctl -n hw.ncpu)
  cmake --build "$BUILD_DIR" --target opencv_java -- -j"$NCPUS"

  # ---- Copy outputs -----------------------------------------------------------
  JAR_BUILT=$(find "$BUILD_DIR" -name "opencv-*.jar" | head -1)
  DYLIB_BUILT=$(find "$BUILD_DIR" -name "libopencv_java*.dylib" | head -1)

  if [ -z "$JAR_BUILT" ] || [ -z "$DYLIB_BUILT" ]; then
    echo "ERROR: Build artifacts not found. Check build output above."
    exit 1
  fi

  cp "$JAR_BUILT"   "$JAR_TARGET"
  cp "$DYLIB_BUILT" "$DYLIB_TARGET"
  JAR="$JAR_TARGET"
  DYLIB="$DYLIB_TARGET"
  echo "==> Build complete."
fi

# ---- Install JAR to local Maven repo ----------------------------------------
echo "==> Installing JAR to local Maven repo..."
echo "    JAR:   $JAR"
echo "    dylib: $DYLIB"

mvn install:install-file \
  -Dfile="$JAR" \
  -DgroupId="$GROUP_ID" \
  -DartifactId="$ARTIFACT_ID" \
  -Dversion="$OPENCV_VERSION" \
  -Dpackaging=jar \
  -DgeneratePom=true

DYLIB_DIR=$(dirname "$DYLIB")

# ---- Patch project.clj with correct native lib path ------------------------
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT="$SCRIPT_DIR/../project.clj"
sed -i '' "s|/opt/homebrew/opt/opencv/lib/java|$DYLIB_DIR|g" "$PROJECT"
echo "==> Updated project.clj :jvm-opts with native lib path: $DYLIB_DIR"

echo ""
echo "==> Done! You can now run:"
echo "    lein run -- --input your_video.mp4 --output results"

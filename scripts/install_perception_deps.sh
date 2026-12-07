#!/usr/bin/env bash
# Install the Python dependencies of elevation_mapping_cupy for launch/perception.py.
#
# Everything goes into ONE directory (default /opt/emc_pydeps) that
# perception.py puts on PYTHONPATH for the mapper process only. Nothing is
# installed into /opt/venv or the system site-packages, so the learned-policy
# stack (ONNX Runtime, NumPy 2, CPU PyTorch) is not touched. To undo: delete
# the directory.
#
# Run inside the robot container:
#   online :  scripts/install_perception_deps.sh
#   offline:  scripts/install_perception_deps.sh /path/to/wheel_dir
# The offline directory must hold the arm64 / cp312 wheels for the packages
# below, plus (if tf_transformations is not installed from apt) the
# ros-jazzy-tf-transformations_*.deb, which is unpacked without dpkg.
set -euo pipefail

WHEEL_DIR="${1:-}"
TARGET="${EMC_PYDEPS_DIR:-/opt/emc_pydeps}"
# CuPy 14 needs NumPy 2; the mapper runs on the system NumPy 1.26, so stay on 13.x.
PACKAGES=("cupy-cuda12x<14" fastrlock shapely ruamel.yaml ruamel.yaml.clib
          simple-parsing docstring-parser typing-extensions)

PIP_ARGS=(--no-deps --upgrade --target "$TARGET")
if [ -n "$WHEEL_DIR" ]; then
  PIP_ARGS+=(--no-index --find-links "$WHEEL_DIR")
else
  # The base image points pip at a Jetson mirror that no longer exists.
  PIP_ARGS+=(--index-url https://pypi.org/simple)
fi

# transforms3d normally comes from apt (python3-transforms3d).
if ! /usr/bin/python3 -c "import transforms3d" 2>/dev/null; then
  PACKAGES+=(transforms3d)
fi

mkdir -p "$TARGET"
python3 -m pip install "${PIP_ARGS[@]}" "${PACKAGES[@]}"

# tf_transformations is a ROS package (apt: ros-jazzy-tf-transformations). When
# it is missing and a .deb was supplied, unpack just the Python module.
if ! PYTHONPATH="$TARGET:${PYTHONPATH:-}" /usr/bin/python3 -c "import tf_transformations" 2>/dev/null; then
  DEB=""
  if [ -n "$WHEEL_DIR" ]; then
    DEB="$(find "$WHEEL_DIR" -maxdepth 1 -name 'ros-jazzy-tf-transformations_*.deb' | head -n 1)"
  fi
  if [ -n "$DEB" ]; then
    TMP="$(mktemp -d)"
    dpkg-deb -x "$DEB" "$TMP"
    cp -r "$TMP"/opt/ros/jazzy/lib/python3*/site-packages/tf_transformations "$TARGET"/
    rm -rf "$TMP"
  else
    echo "tf_transformations missing: apt install ros-jazzy-tf-transformations python3-transforms3d" >&2
    exit 1
  fi
fi

echo "--- import check (system python, as the mapper runs)"
PYTHONPATH="$TARGET:${PYTHONPATH:-}" /usr/bin/python3 - <<'PY'
import numpy, scipy, cv2
import cupy, shapely, ruamel.yaml, simple_parsing, transforms3d, tf_transformations
print("numpy", numpy.__version__, "| cupy", cupy.__version__, "| shapely", shapely.__version__)
try:
    x = cupy.arange(8, dtype=cupy.float32)
    k = cupy.ElementwiseKernel("float32 a", "float32 b", "b = a * 2", "emc_check")
    print("GPU kernel compile + run OK:", float(k(x).sum()))
except Exception as exc:  # noqa: BLE001
    raise SystemExit(f"CuPy cannot use the GPU: {exc}")
PY
echo "Done: $TARGET"

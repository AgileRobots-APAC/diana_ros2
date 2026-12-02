#!/bin/bash
# Wrapper to filter compile_commands.json before running ament_clang_tidy
# Usage: .run_clang_tidy_filtered.sh <build_dir> [ament_clang_tidy args...]

set -e

BUILD_DIR="$(cd "${1:?Usage: $0 <build_dir> [ament_clang_tidy args...]}" && pwd)"
shift

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FILTER_SCRIPT="${SCRIPT_DIR}/.filter_compile_commands.py"

# Prevent concurrent wrappers from filtering/restoring the same database.
exec 9>"$BUILD_DIR/.diana_clang_tidy.lock"
flock -n 9 || { echo "Another clang-tidy wrapper is running" >&2; exit 1; }
BACKUP="$BUILD_DIR/compile_commands_original.json"
if [ -e "$BACKUP" ]; then
  echo "Existing recovery backup: $BACKUP. Inspect before restoring/removing it." >&2
  exit 1
fi

restore_database() {
  local status=$?
  trap - EXIT
  if [ -e "$BACKUP" ]; then
    python3 "$FILTER_SCRIPT" "$BUILD_DIR" --restore || exit 1
  fi
  exit "$status"
}
trap restore_database EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# Filter compile_commands.json to only include diana_* packages
echo "[Filter] Filtering compile_commands.json..."
python3 "$FILTER_SCRIPT" "$BUILD_DIR"

# Ensure .clang-tidy config is accessible from workspace root and build directory
# clang-tidy searches up the directory tree for .clang-tidy starting from the working directory
WORKSPACE_ROOT=$(cd "$BUILD_DIR/../.." && pwd)

# Create symlink at workspace root if it doesn't exist (use absolute path for symlink target)
if [ ! -f "${WORKSPACE_ROOT}/.clang-tidy" ]; then
  if [ -f "${WORKSPACE_ROOT}/src/.clang-tidy" ]; then
    ln -s "${WORKSPACE_ROOT}/src/.clang-tidy" "${WORKSPACE_ROOT}/.clang-tidy" 2>/dev/null || true
  fi
fi

# Also create symlink at build parent directory for compatibility
if [ ! -f "$BUILD_DIR/../.clang-tidy" ]; then
  if [ -f "${WORKSPACE_ROOT}/.clang-tidy" ]; then
    ln -s "${WORKSPACE_ROOT}/.clang-tidy" "$BUILD_DIR/../.clang-tidy" 2>/dev/null || true
  elif [ -f "${WORKSPACE_ROOT}/src/.clang-tidy" ]; then
    ln -s "${WORKSPACE_ROOT}/src/.clang-tidy" "$BUILD_DIR/../.clang-tidy" 2>/dev/null || true
  fi
fi

# Run ament_clang_tidy
echo "[clang-tidy] Running clang-tidy on filtered database..."
ament_clang_tidy "$BUILD_DIR" "$@"

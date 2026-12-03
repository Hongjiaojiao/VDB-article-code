#!/usr/bin/env bash

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${ROOT_DIR}/build"
BUILD_TYPE="${BUILD_TYPE:-Release}"
GENERATOR="${CMAKE_GENERATOR:-}"

usage() {
  cat <<'EOF'
Usage:
  ./build.sh                  Build all targets
  ./build.sh all              Build all targets
  ./build.sh backend          Build backend target
  ./build.sh frontend         Build frontend target
  ./build.sh desktop          Build desktop target
  ./build.sh clean            Remove build directory
  ./build.sh run-backend      Run backend binary
  ./build.sh run-frontend     Run frontend binary
  ./build.sh run-desktop      Run desktop binary

Environment variables:
  BUILD_TYPE=Debug|Release
  CMAKE_GENERATOR="Unix Makefiles"

Examples:
  ./build.sh desktop
  ./build.sh clean
  BUILD_TYPE=Debug ./build.sh backend
  ./build.sh run-desktop
EOF
}

configure() {
  echo "Project root: ${ROOT_DIR}"
  echo "Build dir: ${BUILD_DIR}"
  echo "Build type: ${BUILD_TYPE}"

  mkdir -p "${BUILD_DIR}"

  local -a configure_args=(
    -S "${ROOT_DIR}"
    -B "${BUILD_DIR}"
    -DCMAKE_BUILD_TYPE="${BUILD_TYPE}"
  )

  if [[ -n "${GENERATOR}" ]]; then
    configure_args+=(-G "${GENERATOR}")
  fi

  cmake "${configure_args[@]}"
}

build_target() {
  local target="$1"
  shift || true

  configure

  if [[ "${target}" == "all" ]]; then
    cmake --build "${BUILD_DIR}" --config "${BUILD_TYPE}" "$@"
  else
    cmake --build "${BUILD_DIR}" --config "${BUILD_TYPE}" --target "${target}" "$@"
  fi
}

clean_build() {
  if [[ -d "${BUILD_DIR}" ]]; then
    echo "Removing build directory: ${BUILD_DIR}"
    rm -rf "${BUILD_DIR}"
  else
    echo "Build directory does not exist: ${BUILD_DIR}"
  fi
}

run_binary() {
  local binary_path="$1"
  local binary_name
  binary_name="$(basename "${binary_path}")"

  local -a candidates=(
    "${binary_path}"
    "${BUILD_DIR}/bin/${binary_name}"
  )

  local resolved_path=""
  for candidate in "${candidates[@]}"; do
    if [[ -x "${candidate}" ]]; then
      resolved_path="${candidate}"
      break
    fi
  done

  if [[ -z "${resolved_path}" ]]; then
    echo "Binary not found, building first: ${binary_name}"
    case "${binary_name}" in
      ms_backend) build_target ms_backend ;;
      ms_frontend) build_target ms_frontend ;;
      ms_desktop) build_target ms_desktop ;;
      *)
        echo "Unknown binary: ${binary_path}" >&2
        exit 1
        ;;
    esac

    for candidate in "${candidates[@]}"; do
      if [[ -x "${candidate}" ]]; then
        resolved_path="${candidate}"
        break
      fi
    done
  fi

  if [[ -z "${resolved_path}" ]]; then
    echo "Built target, but binary still not found. Tried:" >&2
    for candidate in "${candidates[@]}"; do
      echo "  ${candidate}" >&2
    done
    exit 1
  fi

  exec "${resolved_path}"
}

COMMAND="${1:-all}"
if [[ $# -gt 0 ]]; then
  shift
fi

case "${COMMAND}" in
  all)
    build_target all "$@"
    ;;
  backend)
    build_target ms_backend "$@"
    ;;
  frontend)
    build_target ms_frontend "$@"
    ;;
  desktop)
    build_target ms_desktop "$@"
    ;;
  clean)
    clean_build
    ;;
  run-backend)
    run_binary "${BUILD_DIR}/backend/ms_backend"
    ;;
  run-frontend)
    run_binary "${BUILD_DIR}/frontend/ms_frontend"
    ;;
  run-desktop)
    run_binary "${BUILD_DIR}/desktop/ms_desktop"
    ;;
  help|-h|--help)
    usage
    ;;
  *)
    echo "Unknown command: ${COMMAND}" >&2
    echo >&2
    usage
    exit 1
    ;;
esac

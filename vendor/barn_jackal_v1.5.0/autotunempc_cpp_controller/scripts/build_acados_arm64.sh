#!/usr/bin/env bash
# Build acados v0.5.5 + BLASFEO for x86_64 workstations and ARM64 edge targets
# (Jetson Orin / Raspberry Pi 5). Auto-detects uname -m when BLASFEO_TARGET is unset:
#   x86_64|amd64  -> X64_INTEL_HASWELL   (fallback: BLASFEO_TARGET=GENERIC)
#   aarch64|arm64 -> ARMV8A_ARM_CORTEX_A57
# Configurable BLASFEO_TARGET overrides:
#   X64_INTEL_HASWELL             (x86_64 default)
#   GENERIC                       (portable fallback for any x86_64 / ARM64 / QEMU)
#   ARMV8A_ARM_CORTEX_A57         (ARM64 default — Jetson Orin / Cortex-A76/A78AE compatible)
#   ARMV8A_ARM_CORTEX_A76         (Raspberry Pi 5 native)
set -euo pipefail

ACADOS_TAG="${ACADOS_TAG:-v0.5.5}"
ACADOS_SRC="${ACADOS_SRC:-/tmp/acados-src}"
ACADOS_WITH_QPOASES="${ACADOS_WITH_QPOASES:-OFF}"
JOBS="${JOBS:-$(nproc)}"

_host_arch="$(uname -m)"
if [[ -z "${BLASFEO_TARGET:-}" ]]; then
  case "${_host_arch}" in
    x86_64|amd64)
      BLASFEO_TARGET="X64_INTEL_HASWELL"
      ;;
    aarch64|arm64)
      BLASFEO_TARGET="ARMV8A_ARM_CORTEX_A57"
      ;;
    *)
      BLASFEO_TARGET="GENERIC"
      echo "Unrecognized architecture ${_host_arch}; using BLASFEO_TARGET=GENERIC" >&2
      ;;
  esac
fi

if [[ -z "${ACADOS_PREFIX:-}" ]]; then
  if [[ "$(id -u)" -eq 0 ]] || [[ -d /opt/acados && -w /opt/acados ]] || [[ -w /opt ]]; then
    ACADOS_PREFIX="/opt/acados"
  else
    ACADOS_PREFIX="${HOME}/.local/acados"
  fi
fi

echo "export ACADOS_SOURCE_DIR=\"${ACADOS_PREFIX}\""

if [[ -f "${ACADOS_PREFIX}/lib/libacados.so" && -f "${ACADOS_PREFIX}/include/acados_c/ocp_nlp_interface.h" ]]; then
  echo "acados already installed at ${ACADOS_PREFIX}" >&2
  echo "export ACADOS_SOURCE_DIR=\"${ACADOS_PREFIX}\""
  exit 0
fi

if [[ ! -d "${ACADOS_SRC}/.git" ]]; then
  git clone --depth 1 --branch "${ACADOS_TAG}" --recurse-submodules --shallow-submodules \
    https://github.com/acados/acados.git "${ACADOS_SRC}"
fi

cmake -S "${ACADOS_SRC}" -B "${ACADOS_SRC}/build" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="${ACADOS_PREFIX}" \
  -DBLASFEO_TARGET="${BLASFEO_TARGET}" \
  -DHPIPM_TARGET=GENERIC \
  -DACADOS_WITH_QPOASES="${ACADOS_WITH_QPOASES}" \
  -DACADOS_WITH_OSQP=OFF \
  -DACADOS_WITH_QPDUNES=OFF \
  -DACADOS_WITH_OPENMP=OFF \
  -DACADOS_SILENT=ON

cmake --build "${ACADOS_SRC}/build" --parallel "${JOBS}"
cmake --install "${ACADOS_SRC}/build"

if [[ -f "${ACADOS_SRC}/lib/link_libs.json" ]]; then
  cp "${ACADOS_SRC}/lib/link_libs.json" "${ACADOS_PREFIX}/lib/link_libs.json"
fi

if [[ "${CLEANUP_SRC:-0}" == "1" ]]; then
  rm -rf "${ACADOS_SRC}"
fi

echo "Installed acados ${ACADOS_TAG} (arch=${_host_arch}, BLASFEO_TARGET=${BLASFEO_TARGET}) to ${ACADOS_PREFIX}"
echo "export ACADOS_SOURCE_DIR=\"${ACADOS_PREFIX}\""

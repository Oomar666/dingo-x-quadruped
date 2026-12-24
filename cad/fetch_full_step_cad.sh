#!/usr/bin/env bash
# Fetch the full editable Dingo Quadruped CAD assemblies (STEP & SolidWorks SLDASM)
# from Yerbert/DingoCAD (MIT License) GitHub LFS media endpoints with SHA-256 verification.
#
# Downloaded files are stored in cad/reference_dingo/full_cad/ (gitignored) so the
# repository stays lightweight while any reviewer can obtain the exact full assembly
# in a single command.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT_DIR="${SCRIPT_DIR}/reference_dingo/full_cad"
FORCE=0

if [[ "${1:-}" == "--force" ]]; then
  FORCE=1
fi

mkdir -p "${OUT_DIR}"

STEP_NAME="Dingo Quadruped.STEP"
STEP_URL="https://media.githubusercontent.com/media/Yerbert/DingoCAD/main/Dingo%20Quadruped.STEP"
STEP_SHA256="bcffef324bcb1f340053fb622f992fb846a031399ff014acc1528e95a6694d21"
STEP_SIZE_BYTES=221340153

SLDASM_NAME="Dingo Quadruped.SLDASM"
SLDASM_URL="https://media.githubusercontent.com/media/Yerbert/DingoCAD/main/Dingo%20Quadruped.SLDASM"
SLDASM_SHA256="66a9dd754b716655487e80b05b40c78dd6250ab7a936b0962131c65d032659ac"
SLDASM_SIZE_BYTES=64862814

verify_sha256() {
  local filepath="$1"
  local expected="$2"
  local actual
  actual="$(sha256sum "${filepath}" | awk '{print $1}')"
  if [[ "${actual}" != "${expected}" ]]; then
    echo "ERROR: SHA-256 mismatch for ${filepath}" >&2
    echo "  Expected: ${expected}" >&2
    echo "  Actual:   ${actual}" >&2
    return 1
  fi
  return 0
}

fetch_and_verify() {
  local filename="$1"
  local url="$2"
  local expected_sha="$3"
  local expected_size="$4"
  local dest="${OUT_DIR}/${filename}"
  local tmp="${dest}.part"

  if [[ "${FORCE}" -eq 0 && -f "${dest}" ]]; then
    echo "[CHECK] Existing file found: ${dest}"
    if verify_sha256 "${dest}" "${expected_sha}"; then
      echo "[OK]    SHA-256 verified (skipping download): ${filename}"
      return 0
    else
      echo "[WARN]  Existing file failed checksum; re-downloading: ${filename}"
    fi
  fi

  echo "[FETCH] Downloading ${filename} (${expected_size} bytes) ..."
  rm -f "${tmp}"
  curl -fL --retry 3 --retry-delay 2 --progress-bar -o "${tmp}" "${url}"

  local actual_size
  actual_size="$(stat -c%s "${tmp}")"
  if [[ "${actual_size}" -ne "${expected_size}" ]]; then
    echo "ERROR: Unexpected file size for ${filename}: got ${actual_size}, expected ${expected_size}" >&2
    rm -f "${tmp}"
    return 1
  fi

  if ! verify_sha256 "${tmp}" "${expected_sha}"; then
    rm -f "${tmp}"
    return 1
  fi

  mv "${tmp}" "${dest}"
  echo "[OK]    Verified ${filename} (SHA-256: ${expected_sha})"
}

echo "=== Dingo-X Full CAD Acquisition (Yerbert/DingoCAD, MIT License) ==="
echo "Output directory: ${OUT_DIR}"
echo ""

fetch_and_verify "${STEP_NAME}" "${STEP_URL}" "${STEP_SHA256}" "${STEP_SIZE_BYTES}"
fetch_and_verify "${SLDASM_NAME}" "${SLDASM_URL}" "${SLDASM_SHA256}" "${SLDASM_SIZE_BYTES}"

echo ""
echo "All full CAD assemblies downloaded and verified successfully."

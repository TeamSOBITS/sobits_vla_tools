#!/bin/bash
# Installs the pinned vla.cpp release for `model.vlacpp`: vla-server + its converters.
#
#   scripts/install_vlacpp.sh [cuda|cpu] [prefix]     (default: cuda ~/vla.cpp)
#
# cuda = the CUDA 13.4 build with its own CUDA runtime (NVIDIA driver >= 580, no toolkit).
# Needs Ubuntu 24.04 (glibc 2.39) and libzmq5. A new version means new digests below.
set -euo pipefail

TAG=v1.0.0
VARIANT="${1:-cuda}"
PREFIX="${2:-${HOME}/vla.cpp}"
URL="https://github.com/VinRobotics/vla.cpp"

case "${VARIANT}" in
    cuda) PLATFORM=linux-x86_64-cuda-13.4
          FILES=("vla.cpp-${TAG}-${PLATFORM}.tar.gz e29923762535c04ef018b40273be7abb48d5ea416ebec3511f9c4a00b7c7ec9b"
                 "cudart-vla.cpp-${TAG}-${PLATFORM}.tar.gz 56c9ca8a8cc9f9d0d3d7a7b6c5d06e0aafcff23fb30e7881e28e3136d4ac1e55") ;;
    cpu)  PLATFORM=linux-x86_64-cpu
          FILES=("vla.cpp-${TAG}-${PLATFORM}.tar.gz 088abc621d5df8e8ce9aa52cbce71535513945ac3ad263b161d5cdbfa59b0701") ;;
    *) echo "usage: $0 [cuda|cpu] [prefix]" >&2; exit 2 ;;
esac

if ! ldconfig -p | grep 'libzmq\.so\.5' > /dev/null; then
    echo "libzmq5 is missing: sudo apt install libzmq5" >&2
    exit 1
fi

mkdir -p "${PREFIX}"
TMP="$(mktemp -d "${PREFIX}/.download.XXXXXX")"
trap 'rm -rf "${TMP}"' EXIT
for entry in "${FILES[@]}"; do
    read -r name sha <<< "${entry}"
    curl -fL --retry 3 -o "${TMP}/${name}" "${URL}/releases/download/${TAG}/${name}"
    echo "${sha}  ${TMP}/${name}" | sha256sum --check --quiet
    tar -xzf "${TMP}/${name}" -C "${PREFIX}"
done
[ -d "${PREFIX}/src-${TAG}" ] || git -c advice.detachedHead=false clone --quiet --depth 1 --branch "${TAG}" "${URL}" "${PREFIX}/src-${TAG}"

SERVER="$(find "${PREFIX}" -path "*${PLATFORM}*" -name vla-server -type f | head -n 1)"
[ -n "${SERVER}" ] || { echo "vla-server not found under ${PREFIX}" >&2; exit 1; }
if LD_LIBRARY_PATH="$(dirname "${SERVER}")" ldd "${SERVER}" | grep 'not found'; then
    echo "vla-server has unresolved libraries (above)" >&2
    exit 1
fi
# The launch files start this wrapper (vlacpp_gguf:=...).
cat > "${PREFIX}/vla-server" <<EOF
#!/bin/sh
LD_LIBRARY_PATH="$(dirname "${SERVER}")" exec "${SERVER}" "\$@"
EOF
chmod +x "${PREFIX}/vla-server"
echo "vla-server: ${PREFIX}/vla-server"
echo "converters: --vlacpp-src ${PREFIX}/src-${TAG}"

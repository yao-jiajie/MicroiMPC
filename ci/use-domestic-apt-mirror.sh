#!/usr/bin/env bash
set -euo pipefail

ubuntu_mirror="${APT_UBUNTU_MIRROR:-http://mirrors.ustc.edu.cn/ubuntu}"
debian_mirror="${APT_DEBIAN_MIRROR:-http://mirrors.ustc.edu.cn/debian}"
debian_security_mirror="${APT_DEBIAN_SECURITY_MIRROR:-http://mirrors.ustc.edu.cn/debian-security}"

. /etc/os-release
codename="${VERSION_CODENAME:-}"

if [[ -z "${codename}" ]]; then
    echo "VERSION_CODENAME is missing in /etc/os-release" >&2
    exit 1
fi

mkdir -p /etc/apt/sources.list.d

if [[ -f /etc/apt/sources.list ]]; then
    cp -a /etc/apt/sources.list /etc/apt/sources.list.ci-backup
    : > /etc/apt/sources.list
fi

find /etc/apt/sources.list.d -maxdepth 1 \
    \( -name "*.list" -o -name "*.sources" \) \
    -exec sh -c 'for file do mv "$file" "$file.ci-backup"; done' sh {} +

case "${ID}" in
    ubuntu)
        cat > /etc/apt/sources.list.d/ci-domestic.sources <<EOF
Types: deb
URIs: ${ubuntu_mirror}
Suites: ${codename} ${codename}-updates ${codename}-backports
Components: main restricted universe multiverse
Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg

Types: deb
URIs: ${ubuntu_mirror}
Suites: ${codename}-security
Components: main restricted universe multiverse
Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg
EOF
        ;;
    debian)
        cat > /etc/apt/sources.list.d/ci-domestic.sources <<EOF
Types: deb
URIs: ${debian_mirror}
Suites: ${codename} ${codename}-updates
Components: main
Signed-By: /usr/share/keyrings/debian-archive-keyring.gpg

Types: deb
URIs: ${debian_security_mirror}
Suites: ${codename}-security
Components: main
Signed-By: /usr/share/keyrings/debian-archive-keyring.gpg
EOF
        ;;
    *)
        echo "Unsupported apt distro: ${ID}" >&2
        exit 1
        ;;
esac

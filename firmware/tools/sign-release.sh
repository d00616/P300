#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Sign a draft release made by .github/workflows/release.yml with the key on a YubiKey (PIV slot 9c) and publish it.
#   firmware/tools/sign-release.sh v4.0.0 [--serial N] [--slot 9c]
# Needs: gh (logged in), python3 with cryptography and ykman (Debian: python3-cryptography, yubikey-manager).
# The signature is checked against the public keys of the tagged tree (firmware/esp/main/update_key.pem), i.e. the
# keys the XIAO firmware of this release accepts.
set -eu
tag=${1:?usage: sign-release.sh vX.Y.Z [--serial N] [--slot 9c]}
shift
top=$(git rev-parse --show-toplevel)
d=$(mktemp -d)
trap 'rm -rf "$d"' EXIT
git -C "$top" show "$tag:firmware/esp/main/update_key.pem" > "$d/keys.pem"
mkdir "$d/rel"
gh release download "$tag" -D "$d/rel" -p p300-manifest.txt -p 'p300-esp-*.bin'
grep -qx "version $tag" "$d/rel/p300-manifest.txt" || { echo "manifest is not for $tag"; exit 1; }
python3 "$top/firmware/tools/release.py" sign --yubikey --pub "$d/keys.pem" "$@" "$d/rel"
python3 "$top/firmware/tools/release.py" verify --pub "$d/keys.pem" "$d/rel"
printf 'Upload the signature and publish %s? [y/N] ' "$tag"
read -r ok
[ "$ok" = y ] || { echo "not published"; exit 1; }
gh release upload "$tag" "$d/rel/p300-manifest.sig" --clobber
gh release edit "$tag" --draft=false --latest
echo "published: $tag"

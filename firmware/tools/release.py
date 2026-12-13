#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Signed releases of the XIAO firmware (format: firmware/esp/main/update_manifest.h).

The XIAO accepts a manifest signed by any public key in firmware/esp/main/update_key.pem (one PEM block per key,
e.g. one per YubiKey). Signature: ECDSA P-256 / SHA-256 over p300-manifest.txt, DER.

    release.py pack --version v4.0.1 --out dist xiao=build/p300-esp.bin
        writes dist/p300-manifest.txt and p300-esp-<mode>.bin (no signature; the CI does this).
    release.py pack ... --key release-key.pem
        also signs with a key file (or the environment variable P300_SIGNING_KEY, PEM text).

    release.py sign --yubikey [--slot 9c] [--serial N] dist
        signs dist/p300-manifest.txt with the key in the PIV slot of a YubiKey (asks for the PIN), writes
        dist/p300-manifest.sig.
    release.py yubikey-pub [--slot 9c] [--serial N]
        prints the public key of the PIV slot (PEM), to append to update_key.pem.

    release.py verify --pub firmware/esp/main/update_key.pem dist
        checks signature, sizes and hashes like the XIAO does.

    release.py genkey release-key.pem public.pem
        key pair in files (without a YubiKey). Keep the private key secret.
"""
import argparse
import getpass
import hashlib
import os
import re
import shutil
import sys

from cryptography.exceptions import InvalidSignature
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec


def genkey(a):
    if os.path.exists(a.private):
        sys.exit(f"{a.private} exists, not overwritten")
    k = ec.generate_private_key(ec.SECP256R1())
    with open(a.private, "wb") as f:
        os.fchmod(f.fileno(), 0o600)
        f.write(k.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8,
                                serialization.NoEncryption()))
    with open(a.public, "wb") as f:
        f.write(k.public_key().public_bytes(serialization.Encoding.PEM,
                                            serialization.PublicFormat.SubjectPublicKeyInfo))
    print(f"private key: {a.private} (secret!), public key: {a.public}")


def load_key(path):
    pem = os.environ.get("P300_SIGNING_KEY", "").encode() if not path else open(path, "rb").read()
    if not pem:
        return None
    return serialization.load_pem_private_key(pem, password=None)


def load_pubs(path):
    """all public keys of a PEM file (one block per key)"""
    text = open(path, "rb").read().decode()
    blocks = re.findall(r"-----BEGIN PUBLIC KEY-----.+?-----END PUBLIC KEY-----", text, re.S)
    if not blocks:
        sys.exit(f"{path}: no public key")
    return [serialization.load_pem_public_key(b.encode()) for b in blocks]


def verify_any(pubs, sig, data):
    for pub in pubs:
        try:
            pub.verify(sig, data, ec.ECDSA(hashes.SHA256()))
            return pub
        except InvalidSignature:
            pass
    raise InvalidSignature()


def pack(a):
    os.makedirs(a.out, exist_ok=True)
    lines = ["p300-update 1", f"version {a.version}"]
    for spec in a.images:
        mode, path = spec.split("=", 1)
        data = open(path, "rb").read()
        name = f"p300-esp-{mode}.bin"
        shutil.copyfile(path, os.path.join(a.out, name))
        lines.append(f"file {mode} {name} {len(data)} {hashlib.sha256(data).hexdigest()}")
    manifest = ("\n".join(lines) + "\n").encode()
    open(os.path.join(a.out, "p300-manifest.txt"), "wb").write(manifest)
    key = load_key(a.key)
    if key:
        sig = key.sign(manifest, ec.ECDSA(hashes.SHA256()))  # DER, as mbedtls_pk_verify expects
        open(os.path.join(a.out, "p300-manifest.sig"), "wb").write(sig)
    else:
        print("no key: manifest not signed (release.py sign --yubikey)", file=sys.stderr)
    print(manifest.decode(), end="")


def yubikey_piv(serial):
    """open the PIV application of the (only, or the given) YubiKey"""
    from ykman.device import list_all_devices
    from yubikit.core.smartcard import SmartCardConnection
    from yubikit.piv import PivSession
    devs = [(d, i) for d, i in list_all_devices() if serial is None or i.serial == serial]
    if len(devs) != 1:
        sys.exit("no YubiKey found" if not devs else "several YubiKeys: --serial")
    dev, info = devs[0]
    conn = dev.open_connection(SmartCardConnection)
    return conn, PivSession(conn), info.serial


def slot_of(name):
    from yubikit.piv import SLOT
    return SLOT(int(name, 16))


def yubikey_pub(a):
    conn, piv, serial = yubikey_piv(a.serial)
    with conn:
        meta = piv.get_slot_metadata(slot_of(a.slot))
        pem = meta.public_key.public_bytes(serialization.Encoding.PEM,
                                           serialization.PublicFormat.SubjectPublicKeyInfo).decode()
    print(f"# YubiKey {serial}, PIV slot {a.slot}", file=sys.stderr)
    print(pem, end="")


def sign(a):
    path = os.path.join(a.dir, "p300-manifest.txt")
    manifest = open(path, "rb").read()
    print(manifest.decode(), end="")
    if a.yubikey:
        from yubikit.piv import KEY_TYPE
        conn, piv, serial = yubikey_piv(a.serial)
        with conn:
            piv.verify_pin(getpass.getpass(f"PIV PIN of YubiKey {serial}: "))
            print("touch the YubiKey if it blinks", file=sys.stderr)
            sig = piv.sign(slot_of(a.slot), KEY_TYPE.ECCP256, manifest, hashes.SHA256())  # DER
    else:
        key = load_key(a.key)
        if not key:
            sys.exit("no key: --yubikey, --key or P300_SIGNING_KEY")
        sig = key.sign(manifest, ec.ECDSA(hashes.SHA256()))
    if a.pub:
        try:
            verify_any(load_pubs(a.pub), sig, manifest)
        except InvalidSignature:
            sys.exit(f"the signature does not fit any key in {a.pub}: wrong slot or key not added yet")
    open(os.path.join(a.dir, "p300-manifest.sig"), "wb").write(sig)
    print(f"signed: {os.path.join(a.dir, 'p300-manifest.sig')}")


def verify(a):
    pubs = load_pubs(a.pub)
    manifest = open(os.path.join(a.dir, "p300-manifest.txt"), "rb").read()
    sig = open(os.path.join(a.dir, "p300-manifest.sig"), "rb").read()
    try:
        verify_any(pubs, sig, manifest)
    except InvalidSignature:
        sys.exit("signature invalid")
    for line in manifest.decode().splitlines():
        p = line.split()
        if p and p[0] == "file":
            mode, name, size, sha = p[1], p[2], int(p[3]), p[4]
            data = open(os.path.join(a.dir, name), "rb").read()
            if len(data) != size or hashlib.sha256(data).hexdigest() != sha:
                sys.exit(f"{name}: size or hash wrong")
            print(f"ok {mode}: {name} {size} bytes")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("genkey")
    g.add_argument("private")
    g.add_argument("public")
    p = sub.add_parser("pack")
    p.add_argument("--version", required=True)
    p.add_argument("--key")
    p.add_argument("--out", required=True)
    p.add_argument("images", nargs="+", help="mode=path")
    s = sub.add_parser("sign")
    s.add_argument("--yubikey", action="store_true")
    s.add_argument("--slot", default="9c")
    s.add_argument("--serial", type=int)
    s.add_argument("--key")
    s.add_argument("--pub", help="check the new signature against these keys before writing it")
    s.add_argument("dir")
    y = sub.add_parser("yubikey-pub")
    y.add_argument("--slot", default="9c")
    y.add_argument("--serial", type=int)
    v = sub.add_parser("verify")
    v.add_argument("--pub", required=True)
    v.add_argument("dir")
    a = ap.parse_args()
    {"genkey": genkey, "pack": pack, "sign": sign, "yubikey-pub": yubikey_pub, "verify": verify}[a.cmd](a)


if __name__ == "__main__":
    main()

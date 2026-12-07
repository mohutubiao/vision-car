"""Generate local HTTPS credentials without shipping a shared private key."""

import argparse
import ipaddress
import os
from pathlib import Path
import shutil
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output-dir", type=Path,
        default=Path(__file__).resolve().parents[1] / "main/web_server/certs",
    )
    parser.add_argument("--ip", action="append", default=[], type=ipaddress.ip_address,
                        help="Device IP to include in the certificate; repeatable")
    args = parser.parse_args()
    target = args.output_dir.resolve()
    cert = target / "servercert.pem"
    key = target / "prvtkey.pem"
    if cert.exists() and key.exists():
        print("Existing certificate and key preserved:", target)
        return
    if cert.exists() or key.exists():
        parser.error("Incomplete certificate pair; resolve it manually before generating")
    openssl = shutil.which("openssl")
    if not openssl:
        parser.error("OpenSSL is required; install it and add it to PATH")
    target.mkdir(parents=True, exist_ok=True)
    san = ",".join(["DNS:localhost"] + [f"IP:{ip}" for ip in args.ip])
    with tempfile.TemporaryDirectory(prefix=".cert-", dir=target) as temp:
        temp = Path(temp)
        subprocess.run([
            openssl, "req", "-x509", "-newkey", "rsa:2048", "-sha256",
            "-nodes", "-days", "365", "-subj", "/CN=vision-car",
            "-addext", f"subjectAltName={san}",
            "-keyout", str(temp / key.name), "-out", str(temp / cert.name),
        ], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        # Exclusive creation avoids overwriting credentials belonging to another build.
        for destination in (key, cert):
            fd = os.open(destination, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
            with os.fdopen(fd, "wb") as output:
                output.write((temp / destination.name).read_bytes())
    print("Generated local self-signed certificate and private key:", target)
    print("Do not publish the private key or firmware containing it.")


if __name__ == "__main__":
    main()

"""Build latest.txt from a V2 OTA app. Upload v1/<sequence>/app.bin first;
verify the served bytes and Content-Length, then replace v1/latest.txt last.
Never overwrite a numbered binary. Serve latest.txt with Cache-Control: no-cache.
"""
import argparse
import hashlib
import struct
from pathlib import Path


def manifest(data):
    if (len(data) < 308 or data[0] != 0xE9 or data[12:14] != b'\x09\x00'
            or data[32:36] != bytes.fromhex('3254cdab')
            or data[288:304] != b's3-robot-v2/ota\0'):
        raise ValueError('expected an ESP32-S3 V2 OTA application image')
    sequence, = struct.unpack_from('<I', data, 304)
    if not sequence or hashlib.sha256(data[:-32]).digest() != data[-32:]:
        raise ValueError('missing sequence or invalid ESP image hash')
    return (f'robot-ota-v1\ns3-robot-v2\n{sequence}\n{len(data)}\n'
            f'{hashlib.sha256(data).hexdigest()}\n').encode('ascii')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('app', type=Path)
    p.add_argument('output', type=Path)
    args = p.parse_args()
    args.output.write_bytes(manifest(args.app.read_bytes()))

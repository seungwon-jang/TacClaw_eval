"""Read independent camera and tactile frames from a TacClaw board."""

import argparse
import json
import math
import socket
import struct

from lz4 import block


SENSOR_PORTS = {"camera": 50090, "left": 50091, "right": 50092}
HEADER = struct.Struct("!I")
MAX_PAYLOAD = 16 * 1024 * 1024


def read_exact(connection, length):
    data = bytearray(length)
    remaining = memoryview(data)
    while remaining:
        received = connection.recv_into(remaining)
        if not received:
            raise ConnectionError("TacClaw closed the sensor stream")
        remaining = remaining[received:]
    return data


def read_sensor_frame(connection):
    """Read one frame and return its metadata and decoded payload bytes."""
    size = HEADER.unpack(read_exact(connection, HEADER.size))[0]
    if not 0 < size <= 16_384:
        raise ValueError("Invalid TacClaw metadata length")
    meta = json.loads(read_exact(connection, size))
    if (not isinstance(meta, dict) or meta.get("sensor") not in tuple(SENSOR_PORTS)
            or type(meta.get("exposure_ns")) is not int or meta["exposure_ns"] <= 0
            or not isinstance(meta.get("boot_id"), str) or not meta["boot_id"]):
        raise ValueError("Invalid TacClaw frame metadata")

    length = meta.get("bytes")
    if type(length) is not int or not 0 < length <= MAX_PAYLOAD:
        raise ValueError("Invalid TacClaw payload length")
    data = read_exact(connection, length)
    if meta.get("format") != "flow_f32le_lz4":
        return meta, data

    shape = meta.get("shape")
    if (meta["sensor"] == "camera" or not isinstance(shape, list) or len(shape) != 3
            or shape[2] != 2 or not all(type(d) is int and d > 0 for d in shape)):
        raise ValueError("Invalid compressed flow shape")
    size = math.prod(shape) * 4
    if not length < size <= MAX_PAYLOAD:
        raise ValueError("Invalid compressed flow size")
    try:
        decoded = block.decompress(data, uncompressed_size=size, return_bytearray=True)
    except block.LZ4BlockError as error:
        raise ValueError("Invalid LZ4 flow payload") from error
    if len(decoded) != size:
        raise ValueError("Unexpected decoded flow size")
    meta.update(format="flow_f32le", bytes=size, wire_bytes=length)
    return meta, decoded


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    reader = commands.add_parser("read-sensor", help="Print metadata for incoming frames")
    reader.add_argument("sensor", choices=SENSOR_PORTS)
    reader.add_argument("--host", default="192.168.127.10")
    reader.add_argument("--count", type=int, default=10)
    args = parser.parse_args()
    if args.count < 1:
        parser.error("--count must be positive")
    with socket.create_connection((args.host, SENSOR_PORTS[args.sensor]), timeout=5) as connection:
        connection.settimeout(30)
        for _ in range(args.count):
            meta, _ = read_sensor_frame(connection)
            if meta["sensor"] != args.sensor:
                raise ValueError(f"Expected {args.sensor}, received {meta['sensor']}")
            print(json.dumps(meta), flush=True)


if __name__ == "__main__":
    main()

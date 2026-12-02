"""Board clock exchange for the dedicated TacClaw LAN, no clock adjustment."""
from pathlib import Path
import socket
import struct
import time
import uuid

REPLY = struct.Struct('!16sQQQQQ')


def serve(host='192.168.127.10', port=50103, peer_ip='192.168.127.20'):
    boot = uuid.UUID(Path('/proc/sys/kernel/random/boot_id').read_text().strip()).bytes
    with socket.create_server((host, port), backlog=1) as listener:
        while True:
            client, (peer, _) = listener.accept()
            with client:
                if peer != peer_ip:
                    continue
                client.settimeout(3)
                client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                try:
                    while client.recv(1) == b'T':
                        t1 = time.monotonic_ns()
                        before = time.monotonic_ns()
                        wall = time.time_ns()
                        after = time.monotonic_ns()
                        t2 = time.monotonic_ns()
                        client.sendall(REPLY.pack(boot, t1, t2, wall, before, after))
                except OSError:
                    pass


if __name__ == '__main__':
    serve()

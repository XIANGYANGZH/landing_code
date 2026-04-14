#!/usr/bin/env python3
import argparse
import socket
import sys
from typing import List, Tuple


def parse_targets(raw: str) -> List[Tuple[str, int]]:
    targets: List[Tuple[str, int]] = []
    for item in raw.split(","):
        item = item.strip()
        if not item:
            continue
        if ":" not in item:
            raise ValueError(f"Invalid target '{item}', expected host:port")
        host, port_str = item.rsplit(":", 1)
        port = int(port_str)
        targets.append((host.strip(), port))
    if not targets:
        raise ValueError("No valid targets provided")
    return targets


def main() -> int:
    parser = argparse.ArgumentParser(description="UDP fanout relay for MAVLink/QGC forwarding")
    parser.add_argument("--listen-host", default="127.0.0.1")
    parser.add_argument("--listen-port", type=int, required=True)
    parser.add_argument("--targets", required=True, help="Comma-separated host:port list")
    args = parser.parse_args()

    try:
        targets = parse_targets(args.targets)
    except ValueError as exc:
        print(f"[fanout] {exc}", file=sys.stderr, flush=True)
        return 2

    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    rx.bind((args.listen_host, args.listen_port))

    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tx.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

    print(
        f"[fanout] listening on {args.listen_host}:{args.listen_port}, "
        f"targets={','.join(f'{h}:{p}' for h, p in targets)}",
        flush=True,
    )

    try:
        while True:
            data, _ = rx.recvfrom(65535)
            for host, port in targets:
                try:
                    tx.sendto(data, (host, port))
                except OSError:
                    pass
    except KeyboardInterrupt:
        pass
    finally:
        rx.close()
        tx.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())


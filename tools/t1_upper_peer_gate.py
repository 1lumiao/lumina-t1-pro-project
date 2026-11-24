"""Pass one restricted SSH channel to the control service's private socket."""
import os
import select
import socket
import sys


def main(path):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as peer:
        peer.connect(path)
        inbound = sys.stdin.fileno()
        while True:
            ready, _, _ = select.select([inbound, peer], [], [])
            if inbound in ready:
                data = os.read(inbound, 65536)
                if not data:
                    return
                peer.sendall(data)
            if peer in ready:
                data = peer.recv(65536)
                if not data:
                    return
                sys.stdout.buffer.write(data)
                sys.stdout.buffer.flush()


if __name__ == "__main__":
    main(sys.argv[1])

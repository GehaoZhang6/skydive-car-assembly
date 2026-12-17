"""WSL side of the panel tunnel (run with python3 inside WSL).

WSL2 in NAT mode cannot reach the Windows host's 127.0.0.1, but Windows can
reach WSL ports. So tools/tunnel_win.py keeps a pool of connections open to
POOL_PORT here; each browser connection to 127.0.0.1:WEB_PORT takes one, sends
b"G", and the Windows side connects it to the panel on Windows 127.0.0.1:8765.
"""
import queue
import socket
import sys
import threading

POOL_PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 18765
WEB_PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 8765
pool: "queue.Queue[socket.socket]" = queue.Queue()


def pipe(src, dst):
    try:
        while True:
            data = src.recv(65536)
            if not data:
                break
            dst.sendall(data)
    except OSError:
        pass
    finally:
        for s in (src, dst):
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass


def listener(host, port):
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(128)
    return srv


def accept_pool():
    srv = listener("0.0.0.0", POOL_PORT)
    while True:
        conn, _ = srv.accept()
        pool.put(conn)


def handle(client):
    while True:
        try:
            upstream = pool.get(timeout=30)
        except queue.Empty:
            client.close()
            return
        try:
            upstream.sendall(b"G")
            break
        except OSError:
            upstream.close()
    threading.Thread(target=pipe, args=(client, upstream), daemon=True).start()
    pipe(upstream, client)


def main():
    threading.Thread(target=accept_pool, daemon=True).start()
    srv = listener("127.0.0.1", WEB_PORT)
    print(f"tunnel_wsl: browser port {WEB_PORT}, pool port {POOL_PORT}", flush=True)
    while True:
        client, _ = srv.accept()
        threading.Thread(target=handle, args=(client,), daemon=True).start()


if __name__ == "__main__":
    main()

"""Windows side of the panel tunnel; pairs with tools/tunnel_wsl.py.

Keeps WORKERS idle connections open to the WSL pool port (reached through WSL's
localhost forwarding). When the WSL side sends b"G", the connection is joined to
the panel at 127.0.0.1:PANEL_PORT and a fresh idle connection replaces it.
Only outbound connections are made, so no firewall rule is needed.
"""
import socket
import sys
import threading
import time

POOL_PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 18765
PANEL_PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 8765
WORKERS = 8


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


def worker():
    while True:
        try:
            wsl = socket.create_connection(("127.0.0.1", POOL_PORT), timeout=5)
            wsl.settimeout(None)
        except OSError:
            time.sleep(1.0)
            continue
        try:
            first = wsl.recv(1)
        except OSError:
            first = b""
        if first != b"G":
            wsl.close()
            time.sleep(0.5)
            continue
        try:
            panel = socket.create_connection(("127.0.0.1", PANEL_PORT), timeout=5)
            panel.settimeout(None)
        except OSError:
            wsl.close()
            continue
        threading.Thread(target=pipe, args=(wsl, panel), daemon=True).start()
        threading.Thread(target=pipe, args=(panel, wsl), daemon=True).start()


def keep_awake():
    """Ask Windows not to sleep on idle while the tunnel runs (closing the lid still sleeps)."""
    try:
        import ctypes
        ES_CONTINUOUS, ES_SYSTEM_REQUIRED = 0x80000000, 0x00000001
        ok = ctypes.windll.kernel32.SetThreadExecutionState(ES_CONTINUOUS | ES_SYSTEM_REQUIRED)
        print(f"tunnel_win: idle sleep blocked while running ({'ok' if ok else 'failed'})", flush=True)
    except (AttributeError, OSError):
        pass


def main():
    keep_awake()
    print(f"tunnel_win: {WORKERS} workers -> WSL :{POOL_PORT}, panel :{PANEL_PORT}", flush=True)
    for _ in range(WORKERS):
        threading.Thread(target=worker, daemon=True).start()
    while True:
        time.sleep(3600)


if __name__ == "__main__":
    main()

"""Minimal local HTTP server for the Self-Balancing Robot tuning & remote UI."""
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import sys


class NoCacheHandler(SimpleHTTPRequestHandler):
    def end_headers(self) -> None:
        self.send_header("Cache-Control", "no-store")
        super().end_headers()


def main() -> None:
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8080
    web_dir = str(Path(__file__).resolve().parent)
    handler = partial(NoCacheHandler, directory=web_dir)
    server = ThreadingHTTPServer(("127.0.0.1", port), handler)
    print(f"SBR Tuner Web UI berjalan di http://localhost:{port}")
    print("Tekan Ctrl+C untuk berhenti.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        server.server_close()


if __name__ == "__main__":
    main()

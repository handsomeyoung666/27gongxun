"""Optional loopback-only server. Double-click index.html also works offline."""
import functools
import http.server
from pathlib import Path
import webbrowser

def main():
    root = Path(__file__).resolve().parent
    handler = functools.partial(http.server.SimpleHTTPRequestHandler, directory=str(root))
    try:
        server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), handler)
    except OSError as exc:
        print('Cannot start local server:', exc)
        print('Open index.html directly instead.')
        return 1
    with server:
        url = 'http://127.0.0.1:{}/index.html'.format(server.server_port)
        print('Local offline planner:', url, flush=True)
        print('Close this console or press Ctrl+C to stop.', flush=True)
        webbrowser.open(url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
    return 0

if __name__ == '__main__':
    raise SystemExit(main())

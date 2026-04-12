#!/bin/sh
# Run this from the point-cloud/ directory to serve replay.html over HTTP.
# ES modules (import/export) require an HTTP server — file:// will silently
# block all module loads and the app will appear broken.
cd "$(dirname "$0")"
PORT=${1:-8080}
echo "Serving at http://localhost:$PORT/replay.html"
python3 -m http.server "$PORT"

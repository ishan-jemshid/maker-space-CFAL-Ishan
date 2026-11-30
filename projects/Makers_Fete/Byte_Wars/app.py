"""Byte Wars web server.

Serves ONLY the files inside ./public to the browser. The decoding logic lives
in decoder.py and runs here on the server, so visitors only ever see results.

Run:  python3 app.py   then open http://localhost:5000
"""
import os

from flask import Flask, abort, jsonify, request, send_from_directory

from decoder import decode_easy, decode_medium

PUBLIC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "public")

app = Flask(__name__, static_folder=None)
app.config["MAX_CONTENT_LENGTH"] = 64 * 1024  # reject giant requests from the internet


@app.get("/")
def index():
    return send_from_directory(PUBLIC_DIR, "byte_wars.html")


@app.get("/<path:filename>")
def public_files(filename):
    # send_from_directory refuses paths outside PUBLIC_DIR (e.g. ../decoder.py)
    return send_from_directory(PUBLIC_DIR, filename)


@app.post("/api/decode")
def api_decode():
    data = request.get_json(silent=True)
    if not isinstance(data, dict):
        abort(400)
    msg = data.get("msg")
    mode = data.get("mode")
    if not isinstance(msg, str) or mode not in ("Easy", "Medium"):
        abort(400)
    result = decode_medium(msg) if mode == "Medium" else decode_easy(msg)
    return jsonify(result=result)


if __name__ == "__main__":
    port = int(os.environ.get("PORT", 5000))
    # host 0.0.0.0 = reachable from other devices, not just this computer
    app.run(host="0.0.0.0", port=port, debug=False)

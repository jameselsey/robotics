"""CPU Piper with the health and raw PCM routes used by the ROS speech client."""

import audioop
import io
import json
import wave
from http.server import BaseHTTPRequestHandler, HTTPServer

from piper import PiperVoice

API = "/audio-analytics/v1/api"
MODEL = "/models/en_GB-southern_english_female-low.onnx"
RATE = 22050


def synthesize(voice, text):
    with io.BytesIO() as buffer:
        with wave.open(buffer, "wb") as wav:
            voice.synthesize_wav(text, wav)
        buffer.seek(0)
        with wave.open(buffer, "rb") as wav:
            pcm, _ = audioop.ratecv(
                wav.readframes(wav.getnframes()), 2, 1, wav.getframerate(), RATE, None
            )
    return pcm


class PiperHandler(BaseHTTPRequestHandler):
    # Each request has a bounded socket wait even when the client disconnects mid-body.
    timeout = 10

    def respond(self, content_type, body):
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == API + "/health":
            self.respond("application/json", b'{"status":"healthy"}')
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path != API + "/tts/synthesize":
            self.send_error(404)
            return
        try:
            size = int(self.headers.get("Content-Length", 0))
            if not 0 < size <= 16384:
                raise ValueError("Invalid request size")
            body = json.loads(self.rfile.read(size))
            text = body["text"]
            if not isinstance(text, str) or not text.strip() or len(text) > 1000:
                raise ValueError("Invalid synthesis text")
            if body.get("sample_rate", RATE) != RATE:
                raise ValueError("Unsupported sample rate")
        except (AttributeError, KeyError, TypeError, ValueError):
            self.send_error(400, "Invalid synthesis request")
            return

        self.respond("application/octet-stream", synthesize(self.server.voice, text))


def main():
    voice = PiperVoice.load(MODEL)
    with HTTPServer(("0.0.0.0", 8085), PiperHandler) as server:
        server.voice = voice
        server.serve_forever()


if __name__ == "__main__":
    main()

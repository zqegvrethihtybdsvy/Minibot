"""Incremental replay JSON, shared table-map renderer and bounded-memory GIF export."""
import io
import json
import math
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Thread


class Recording:
    """One JSON frame per line. Keep raw pre-localization data outside mapped frames."""
    def __init__(self, path, beacons):
        self.path = Path(path)
        self.file = self.path.with_suffix(".partial").open("x", encoding="utf-8")
        self.mapped = False
        self.first = True
        self.meta = dict(table_x=[0, 3000], table_y=[-1000, 1000], outer_beacon_margin_mm=250,
                    init_pose=None, known_beacons_mm=beacons,
                    raw_fields=["quality", "angle_deg", "distance_mm"])
        self.file.write('{"prelock":[\n')

    def append(self, frame):
        if frame["pose"] is not None and not self.mapped:
            self.file.write('],"frames":[\n')
            self.meta["init_pose"] = frame["pose"]
            self.mapped, self.first = True, True
        prefix = "" if self.first else ","
        self.file.write(prefix + json.dumps(frame, separators=(",", ":"), allow_nan=False) + "\n")
        self.first = False

    def close(self):
        if not self.mapped:
            self.file.write('],"frames":[')
        self.file.write('],"meta":' + json.dumps(self.meta) + "}\n")
        self.file.close()
        Path(self.file.name).replace(self.path)


def map_image(frame, path=(), coordinates=True):
    from PIL import Image, ImageDraw
    im = Image.new("P", (720, 468), 0)
    colors = [(246,248,249),(200,211,216),(28,43,54),(27,108,172),(216,66,34),(37,145,86)]
    im.putpalette([v for c in colors for v in c] + [0]*(768-len(colors)*3))
    draw = ImageDraw.Draw(im)

    def xy(x, y):
        return round(60 + x*0.2), round(230 - y*0.2)

    draw.rectangle((*xy(0,1000), *xy(3000,-1000)), outline=2)
    for x in range(500,3000,500):
        draw.line([xy(x,-1000),xy(x,1000)], fill=1)
    for y in (-500,0,500):
        draw.line([xy(0,y),xy(3000,y)], fill=1)
    pts = [xy(x,y) for x,y in frame["points"] if -300<x<3300 and -1120<y<1120]
    if pts:
        draw.point(pts, fill=3)
    if len(path)>1:
        draw.line([xy(*p) for p in path], fill=5, width=2)
    for beacon in frame["beacons"]:
        x,y = xy(beacon["wx"],beacon["wy"])
        draw.ellipse((x-4,y-4,x+4,y+4), fill=4)
        if coordinates:
            draw.text((max(2,min(x-24,625)),y+5), f'{beacon["wx"]},{beacon["wy"]}', fill=2)
    pose = frame["pose"]
    title = "Acquiring position"
    if pose is not None:
        x,y,a = pose
        cx,cy = xy(x,y)
        draw.ellipse((cx-6,cy-6,cx+6,cy+6),fill=5)
        draw.line([(cx,cy),xy(x+110*math.cos(a),y+110*math.sin(a))], fill=2,width=2)
        title = f"X {x:.0f} mm   Y {y:.0f} mm   heading {math.degrees(a):+.1f} deg"
    draw.text((12,443), f'{title}   |   {frame["t"]:.1f} s   |   blue: returns   red: detections', fill=2)
    return im


class LiveMap:
    def __init__(self, port, coordinates=False):
        owner = self
        self.snapshot = None
        self.trail = []
        class Handler(BaseHTTPRequestHandler):
            def do_GET(handler):
                if handler.path == "/":
                    body = b'<title>Minibot LiDAR</title><img id="map"><script>setInterval(()=>document.getElementById("map").src="/map.png?t="+Date.now(),250)</script>'
                    mime = "text/html"
                elif handler.path.split("?")[0] == "/map.png" and owner.snapshot is not None:
                    buf = io.BytesIO()
                    map_image(*owner.snapshot, coordinates=coordinates).save(buf, "PNG")
                    body, mime = buf.getvalue(), "image/png"
                else:
                    handler.send_error(404)
                    return
                handler.send_response(200)
                handler.send_header("Content-Type", mime)
                handler.send_header("Cache-Control", "no-store")
                handler.send_header("Content-Length", str(len(body)))
                handler.end_headers()
                handler.wfile.write(body)

            def log_message(self, *_):
                pass
        self.server = ThreadingHTTPServer(("",port), Handler)
        self.thread = Thread(target=self.server.serve_forever, kwargs={"poll_interval":0.05}, daemon=True)
        self.thread.start()

    def publish(self, frame):
        if frame["pose"] is not None:
            point = frame["pose"][:2]
            if not self.trail or math.dist(self.trail[-1], point) > 8:
                self.trail.append(point)
                self.trail = self.trail[-4000:]
        self.snapshot = frame, tuple(self.trail)

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()


def iter_frames(path):
    with open(path, encoding="utf-8") as file:
        first = file.readline()
        if first.rstrip().endswith('"prelock":['):
            for line in file:
                line = line.lstrip(",").strip()
                if line.startswith('{"t":'):
                    yield json.loads(line)
        else:
            file.seek(0)
            yield from json.load(file)["frames"]


def export_gif(source, target, fps=4, coordinates=False):
    from PIL import GifImagePlugin
    from collections import deque
    target = Path(target)
    trail = deque(maxlen=4000)
    previous = None
    # Keep one image in memory. All frames share the same fixed map palette.
    with target.with_suffix(".gif.tmp").open("wb") as out:
        def emit(image, seconds):
            for block in GifImagePlugin.getdata(image, duration=max(20,round(seconds*1000))):
                out.write(block)
        for frame in iter_frames(source):
            if previous is not None and frame["t"]-stamp < 1/fps:
                continue
            if frame["pose"] is not None:
                trail.append(frame["pose"][:2])
            image = map_image(frame, trail, coordinates)
            if previous is None:
                for block in GifImagePlugin.getheader(image, info={"loop":0})[0]:
                    out.write(block)
            else:
                emit(previous, frame["t"]-stamp)
            previous, stamp = image, frame["t"]
        if previous is None:
            raise ValueError("Recording contains no scans")
        if frame["t"] > stamp:
            emit(previous, frame["t"]-stamp)
            previous = map_image(frame, trail, coordinates)
        emit(previous, 1/fps)
        out.write(b";")
    target.with_suffix(".gif.tmp").replace(target)

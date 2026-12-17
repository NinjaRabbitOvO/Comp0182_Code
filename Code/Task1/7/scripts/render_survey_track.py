"""Render a recorded survey in map coordinates. No running ROS graph is required."""
import argparse
import base64
import csv
import json
import math
import os
import tempfile
from pathlib import Path

import cv2
import numpy as np
import yaml


FPS = 12
ROUTE = (182, 111, 15)  # OpenCV BGR
INK = (47, 45, 34)
START = (53, 145, 59)
FINISH = (61, 76, 199)


def text(image, value, xy, size=.49, color=INK, thickness=1):
    cv2.putText(image, value, xy, cv2.FONT_HERSHEY_SIMPLEX, size, color,
                thickness, cv2.LINE_AA)


class MapView:
    def __init__(self, folder):
        meta = yaml.safe_load((folder/"map.yaml").read_text())
        grid = cv2.imread(str(folder/meta["image"]), cv2.IMREAD_GRAYSCALE)
        if grid is None:
            raise ValueError("Cannot read the recorded occupancy map")
        height, width = grid.shape
        self.origin_x, self.origin_y, self.angle = meta["origin"]
        self.resolution = meta["resolution"]
        self.height = height
        self.scale = min(600/width, 458/height)
        w, h = round(width*self.scale), round(height*self.scale)
        self.left, self.top = 20+(600-w)//2, 65+(458-h)//2
        self.background = np.full((560,960,3), (246,247,247), np.uint8)
        raster = np.full((height,width,3), (215,218,218), np.uint8)
        raster[grid>=250] = (251,252,252)
        raster[grid<65] = (68,65,54)
        self.background[self.top:self.top+h,self.left:self.left+w] = cv2.resize(
            raster,(w,h),interpolation=cv2.INTER_NEAREST)
        cv2.line(self.background,(634,68),(634,520),(203,207,206),1)

    def pixel(self, x, y):
        dx, dy = x-self.origin_x, y-self.origin_y
        c, s = math.cos(self.angle), math.sin(self.angle)
        col = (c*dx+s*dy)/self.resolution
        row = self.height-(-s*dx+c*dy)/self.resolution
        return round(self.left+col*self.scale), round(self.top+row*self.scale)


class BuildingMap:
    """One world-aligned viewport for successive grids with different origins and sizes."""
    angle = 0.

    def __init__(self, grids, samples):
        extents = [s[2:4] for s in samples]
        for g in grids:
            x,y,a = g["origin"]
            w,h = g["width"]*g["resolution"],g["height"]*g["resolution"]
            c,s = math.cos(a), math.sin(a)
            extents.extend((x+c*u-s*v,y+s*u+c*v) for u,v in ((0,0),(w,0),(0,h),(w,h)))
        xmin,ymin = np.min(extents,axis=0)
        xmax,ymax = np.max(extents,axis=0)
        self.cx,self.cy = (xmin+xmax)/2,(ymin+ymax)/2
        self.zoom = min(600/(xmax-xmin),458/(ymax-ymin))
        self.background = np.full((560,960,3),(246,247,247),np.uint8)
        self.panel = self.background[65:523,20:620]
        self.panel[:] = (215,218,218)
        cv2.line(self.background,(634,68),(634,520),(203,207,206),1)

    def pixel(self, x, y):
        return round(320+(x-self.cx)*self.zoom),round(294-(y-self.cy)*self.zoom)

    def show(self, g):
        raw = np.frombuffer(base64.b64decode(g["png"],validate=True),dtype=np.uint8)
        grid = cv2.imdecode(raw,cv2.IMREAD_GRAYSCALE)
        if grid is None or grid.shape != (g["height"],g["width"]):
            raise ValueError(f"Unreadable map snapshot at {g['stamp_ns']}")
        x,y,a = g["origin"]
        c,s = math.cos(a),math.sin(a)
        z = self.zoom*g["resolution"]
        # Pixel (0,0) samples the centre of the top-left cell in the ROS grid.
        h = g["height"]-.5
        transform = np.array([[z*c,z*s,300+(x-self.cx)*self.zoom+z*(.5*c-h*s)],
                              [-z*s,z*c,229-(y-self.cy)*self.zoom-z*(.5*s+h*c)]])
        mapped = cv2.warpAffine(grid,transform,(600,458),flags=cv2.INTER_NEAREST,borderValue=205)
        self.panel[:] = (215,218,218)
        self.panel[mapped>=250] = (251,252,252)
        self.panel[mapped<65] = (68,65,54)


def map_timeline(folder):
    records = []
    for name in ("map-before-survey.jsonl","map-history.jsonl"):
        path = folder/name
        if path.is_file():
            with path.open() as stream:
                records.extend(json.loads(line) for line in stream if line.endswith("\n"))
    records.sort(key=lambda r:r["stamp_ns"])
    grids = [r for r in records if r["kind"]=="grid"]
    if not grids:
        raise ValueError("No live SLAM map snapshots in this recording")
    return records[0]["stamp_ns"],grids


def draw_status(frame, event, elapsed, speed, fresh, building=False):
    states = {"mapping":"Mapping", "exploring":"Exploring", "surveying":"Surveying", "survey_complete":"Parking",
              "parked":"Parked", "incomplete":"Incomplete"}
    text(frame, "Lab 7  /  Mapping" if building else "Lab 7  /  Survey path", (20,40), .95, thickness=2)
    text(frame, f"map TF   /   {speed}x", (736,37), .59)
    text(frame, f"{int(elapsed)//60:02d}:{int(elapsed)%60:02d}", (661,104), .98, thickness=2)
    state = states.get(event["state"],event["state"])
    text(frame, state + ("  " + event["target_room"] if event.get("target_room") else ""),
         (661,148), .74, thickness=2)
    text(frame, "Target   " + event["target"], (661,195), .58)
    rooms = event["rooms"]
    text(frame, f"Rooms scanned   {len(rooms)} / 8", (661,256), .57)
    signed = sorted((n,v["fruit"]) for n,v in rooms.items() if v["fruit"])
    text(frame, f"Signs read            {len(signed)} / 3", (661,289), .57)
    for i,(room,fruit) in enumerate(signed):
        text(frame, f"{room}   {fruit}", (661,333+30*i), .57, ROUTE)
    if not fresh and event["state"]!="mapping":
        text(frame, "Waiting for fresh TF", (661,457), .48)
    text(frame, "Start", (684,509), .46)
    cv2.circle(frame,(669,504),5,START,-1,cv2.LINE_AA)
    text(frame, "Robot", (790,509), .46)
    cv2.circle(frame,(775,504),5,ROUTE,-1,cv2.LINE_AA)


def render(folder, *, building=False):
    folder = Path(folder)
    speed = int(os.getenv("VIDEO_SPEED") or "6")
    if speed < 1:
        raise ValueError("VIDEO_SPEED must be a positive integer")
    with (folder/"motion.csv").open(newline="") as f:
        samples = [(int(r["stamp_ns"]),int(r["segment"]),float(r["x_m"]),float(r["y_m"]),
                    float(r["yaw_rad"])) for r in csv.DictReader(f)]
    if not samples:
        raise ValueError("No fresh map-to-base TF samples in motion.csv")
    with (folder/"motion-events.jsonl").open() as f:
        events = [json.loads(line) for line in f if line.strip()]
    if not events:
        raise ValueError("No recorded survey events")
    survey_start = events[0]["stamp_ns"] or samples[0][0]
    start = samples[0][0]
    grids = []
    if building:
        history_start,grids = map_timeline(folder)
        start = min(start,history_start)
        view = BuildingMap(grids,samples)
    else:
        view = MapView(folder)
    pixels = [view.pixel(r[2],r[3]) for r in samples]
    end = max(samples[-1][0],events[-1]["stamp_ns"],grids[-1]["stamp_ns"] if grids else 0)
    steps = math.ceil((end-start)*FPS/(speed*1e9))
    dest = folder/f"{'mapping' if building else 'motion'}-{speed}x.mp4"
    # Publish the finished file atomically, including when an export is retried.
    with tempfile.TemporaryDirectory(dir=folder,prefix=".export-") as scratch:
        temporary_video = Path(scratch)/"motion.mp4"
        for codec in ("avc1","mp4v"):
            movie = cv2.VideoWriter(str(temporary_video),cv2.VideoWriter_fourcc(*codec),FPS,(960,560))
            if movie.isOpened():
                break
            movie.release()
        else:
            raise RuntimeError("OpenCV has no available H.264 or MPEG-4 video encoder")
        try:
            j = last_map = -1
            k = 0
            trail = np.zeros((560,960),np.uint8)
            ink = np.full_like(view.background,ROUTE)
            for n in range(steps+FPS):
                stamp = min(end, start+round(n*speed*1e9/FPS))
                newest = last_map
                while newest+1<len(grids) and grids[newest+1]["stamp_ns"]<=stamp:
                    newest += 1
                if newest!=last_map:
                    view.show(grids[newest])
                    last_map = newest
                while j+1<len(samples) and samples[j+1][0]<=stamp:
                    if j>=0 and samples[j][1]==samples[j+1][1]:
                        if building:
                            cv2.line(trail,pixels[j],pixels[j+1],255,2)
                        else:
                            cv2.line(view.background,pixels[j],pixels[j+1],ROUTE,2,cv2.LINE_AA)
                    j += 1
                while k+1<len(events) and events[k+1]["stamp_ns"]<=stamp:
                    k += 1
                frame = view.background.copy()
                event = events[k]
                if building:
                    cv2.copyTo(ink,trail,frame)
                    if stamp<survey_start:
                        event = dict(state="mapping",target=events[0]["target"],rooms={})
                fresh = j>=0 and stamp-samples[j][0] <= 1_500_000_000
                draw_status(frame,event,(stamp-start)*1e-9,speed,fresh,building)
                for name,room in event["rooms"].items():
                    x,y = view.pixel(*room["xy"])
                    cv2.circle(frame,(x,y),3,INK,-1,cv2.LINE_AA)
                    text(frame,name,(x+5,y-5),.45,(255,255,255),3)
                    text(frame,name,(x+5,y-5),.45)
                if j>=0:
                    cv2.circle(frame,pixels[0],6,START,-1,cv2.LINE_AA)
                if fresh:
                    x,y = pixels[j]
                    angle = samples[j][4]-view.angle
                    tip = (round(x+12*math.cos(angle)),round(y-12*math.sin(angle)))
                    color = FINISH if event["state"]=="parked" else ROUTE
                    cv2.circle(frame,(x,y),6,color,-1,cv2.LINE_AA)
                    cv2.line(frame,(x,y),tip,color,3,cv2.LINE_AA)
                movie.write(frame)
        finally:
            movie.release()
        check = cv2.VideoCapture(str(temporary_video))
        try:
            if int(check.get(cv2.CAP_PROP_FRAME_COUNT)) != steps+FPS or not check.read()[0]:
                raise RuntimeError("The exported MP4 failed its frame count or playback check")
        finally:
            check.release()
        os.replace(temporary_video, dest)
    return dest


def render_videos(folder):
    yield render(folder)
    if (Path(folder)/"map-history.jsonl").is_file():
        yield render(folder,building=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    for output in render_videos(parser.parse_args().folder):
        print(output,flush=True)

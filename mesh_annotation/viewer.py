"""Synchronized canvases, camera navigation and screen-space drawing."""

import tkinter as tk
from dataclasses import replace
from tkinter import ttk

import numpy as np
from PIL import Image, ImageTk

from .camera import section_view
from .render import overlay, render_laser, render_mesh


class Viewer(ttk.Frame):
    def __init__(self, parent, data, on_region):
        super().__init__(parent)
        self.data = data
        self.on_region = on_region
        self.matches = []
        self.mode = tk.StringVar(value="浏览")
        self.pending = []
        self.drag = None
        self.timer = None
        self.rendered = None
        self.images = []
        self.z_min, self.z_max = map(float, (data.mesh.vertices[:, 2].min(),
                                           data.mesh.vertices[:, 2].max()))
        z = (self.z_min + self.z_max) / 2
        self.view = section_view(data.mesh.vertices, z)
        self.station = tk.DoubleVar(value=z)
        self.position = tk.StringVar()
        self.columnconfigure((0, 1), weight=1, uniform="panel")
        self.rowconfigure(1, weight=1)
        self.canvases = []
        for col, title in enumerate(("纹理模型   /   在此绘制区域", "激光点云   /   红色为命中点")):
            ttk.Label(self, text=title, padding=(8, 6)).grid(row=0, column=col, sticky="w")
            canvas = tk.Canvas(self, width=1, height=1, bg="#131c27", highlightthickness=0)
            canvas.grid(row=1, column=col, sticky="nsew", padx=2)
            canvas.bind("<ButtonPress-1>", self.press)
            canvas.bind("<B1-Motion>", self.move)
            canvas.bind("<ButtonRelease-1>", self.release)
            canvas.bind("<MouseWheel>", self.zoom)
            canvas.bind("<ButtonPress-2>", self.pan_start)
            canvas.bind("<B2-Motion>", self.move)
            canvas.bind("<ButtonRelease-2>", self.release)
            self.canvases.append(canvas)
        self.left = self.canvases[0]
        self.left.bind("<Configure>", self.resized)
        self.left.bind("<Motion>", self.rubber_band)
        self.left.bind("<Button-3>", self.finish)
        self._navigation()

    def _navigation(self):
        nav = ttk.Frame(self, padding=(4, 6))
        nav.grid(row=2, columnspan=2, sticky="ew")
        ttk.Label(nav, text="截面 Z（米）").pack(side="left")
        ttk.Scale(nav, variable=self.station, from_=self.z_min, to=self.z_max,
                  command=self.seek).pack(side="left", expand=True, fill="x", padx=8)
        entry = ttk.Entry(nav, textvariable=self.position, width=9)
        entry.pack(side="left", padx=5)
        entry.bind("<Return>", self.enter_position)
        for label, yaw in [("看 −X", -90), ("看 +X", 90), ("向前", 0), ("向后", 180)]:
            ttk.Button(nav, text=label, width=7,
                       command=lambda angle=yaw: self.face(angle)).pack(side="left", padx=2)
        ttk.Button(nav, text="截面居中", command=lambda: self.seek(self.station.get())).pack(side="left")

    def size(self):
        return self.left.winfo_width(), self.left.winfo_height()

    def resized(self, event):
        # A draft uses screen pixels until the user closes it.
        self.cancel()
        self.schedule()

    def enter_position(self, event):
        try:
            z = float(self.position.get())
            if not self.z_min <= z <= self.z_max:
                raise ValueError
        except ValueError:
            self.position.set(f"{self.view.eye[2]:.3f}")
            self.bell()
        else:
            self.seek(z)
        return "break"

    def set_view(self, view):
        self.cancel()
        self.view = view
        self.station.set(view.eye[2])
        self.schedule()

    def seek(self, z):
        self.set_view(section_view(self.data.mesh.vertices, float(z), self.view.yaw))

    def face(self, yaw):
        self.set_view(replace(self.view, yaw=yaw, pitch=0))

    def schedule(self):
        if self.timer is None:
            self.timer = self.after(25, self.redraw)

    def redraw(self):
        self.timer = None
        size = self.size()
        if min(size) < 2:
            return
        self.position.set(f"{self.view.eye[2]:.3f}")
        if self.rendered != (self.view, size):
            self.rgb, self.valid = render_mesh(self.data.mesh, self.data.mapper, self.view, size)
            self.rendered = (self.view, size)
        left = overlay(self.rgb, self.valid, self.view, self.matches)
        right = render_laser(self.data.mapper, self.data.colors, self.view, size,
                             self.data.mapper.mask(self.matches))
        self.images = [ImageTk.PhotoImage(Image.fromarray(pic)) for pic in (left, right)]
        for canvas, image in zip(self.canvases, self.images):
            canvas.delete("image")
            canvas.create_image(0, 0, image=image, anchor="nw", tags="image")
            canvas.tag_lower("image")

    def zoom(self, event):
        if not self.pending:
            fov = float(np.clip(self.view.fov * (0.88 if event.delta > 0 else 1 / 0.88), 5, 140))
            self.set_view(replace(self.view, fov=fov))

    def press(self, event):
        if self.mode.get() == "浏览" or event.widget != self.left:
            self.cancel()
            self.drag = ("turn", event.x, event.y, self.view)
        elif self.mode.get() == "矩形":
            self.drag = ("box", event.x, event.y, self.view)
        else:
            self.pending.append((event.x, event.y))
            self.rubber_band(event)

    def pan_start(self, event):
        self.cancel()
        self.drag = ("pan", event.x, event.y, self.view)

    def move(self, event):
        if not self.drag:
            return
        kind, x, y, initial = self.drag
        dx, dy = event.x - x, event.y - y
        if kind == "box":
            self.left.delete("draft")
            self.left.create_rectangle(x, y, event.x, event.y, outline="#ffd34b", width=2, tags="draft")
            return
        if kind == "pan":
            scale = 0.6 / initial.focal(self.size()[1])
            self.view = initial.moved(-dx * scale, -dy * scale, 0)
            self.station.set(self.view.eye[2])
        else:
            scale = initial.fov / self.size()[1]
            self.view = replace(initial, yaw=initial.yaw - dx * scale,
                                pitch=float(np.clip(initial.pitch + dy * scale, -89.9, 89.9)))
        self.schedule()

    def release(self, event):
        if self.drag is None:
            return
        kind, x, y, _ = self.drag
        self.drag = None
        if kind == "box":
            self.left.delete("draft")
            width, height = self.size()
            end_x = min(max(0, event.x), width)
            end_y = min(max(0, event.y), height)
            if min(abs(x - end_x), abs(y - end_y)) >= 3:
                self.pending = [(x, y), (end_x, y), (end_x, end_y), (x, end_y)]
                self.finish()

    def rubber_band(self, event):
        if self.pending:
            self.left.delete("draft")
            points = self.pending + [(event.x, event.y), self.pending[0]]
            self.left.create_line(*points, fill="#ffd34b", width=2, tags="draft")

    def finish(self, event=None):
        if len(self.pending) >= 3:
            uv = self.view.to_plane(self.pending, self.size())
            self.cancel()
            self.on_region(self.view, tuple(map(tuple, uv)))

    def cancel(self, event=None):
        self.pending.clear()
        self.drag = None
        self.left.delete("draft")

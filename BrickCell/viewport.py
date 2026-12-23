"""Native Matplotlib Qt canvas. Generate workcell surfaces directly from FK frames."""

import numpy as np
from controller import BRICK_H
from kinematics import PICK, PLACE, UFRAME, chain, translated
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
from matplotlib.colors import to_rgb
from matplotlib.figure import Figure
from mpl_toolkits.mplot3d.art3d import Line3DCollection, Poly3DCollection

BG = "#19292e"
AXIS = ["#f68473", "#a4df8c", "#72bffa"]
BOX = [
    [0, 1, 3, 2],
    [4, 6, 7, 5],
    [0, 4, 5, 1],
    [2, 3, 7, 6],
    [0, 2, 6, 4],
    [1, 5, 7, 3],
]


class Mesh:
    def __init__(self):
        self.faces, self.colors = [], []

    def face(self, xyz, color):
        normal = np.cross(xyz[1] - xyz[0], xyz[2] - xyz[0])
        normal /= max(1e-9, np.linalg.norm(normal))
        light = 0.65 + 0.30 * abs(normal @ np.array([0.25, -0.45, 0.85]))
        self.faces.append(xyz)
        self.colors.append(np.clip(np.array(to_rgb(color)) * light, 0, 1))

    def box(self, frame, size, color):
        corners = np.array(
            [[x, y, z] for x in (-0.5, 0.5) for y in (-0.5, 0.5) for z in (-0.5, 0.5)]
        )
        pts = (corners * size) @ frame[:3, :3].T + frame[:3, 3]
        for face in BOX:
            self.face(pts[face], color)

    def cylinder(self, a, b, radius, color, n=12):
        vec = b - a
        axis = vec / np.linalg.norm(vec)
        base = np.eye(3)[np.argmin(abs(axis))]
        u = np.cross(base, axis)
        u /= np.linalg.norm(u)
        v = np.cross(axis, u)
        angles = np.arange(n) * 2 * np.pi / n
        ring = radius * (np.cos(angles)[:, None] * u + np.sin(angles)[:, None] * v)
        self.face(a + ring, color)
        self.face(b + ring, color)
        for i in range(n):
            self.face(
                np.array([a + ring[i - 1], a + ring[i], b + ring[i], b + ring[i - 1]]),
                color,
            )

    def beam(self, a, b, width, depth, color):
        axis = (b - a) / np.linalg.norm(b - a)
        mid = np.cross(axis, [0.0, 0.0, 1.0])
        if np.linalg.norm(mid) < 0.01:
            mid = np.cross(axis, [0.0, 1.0, 0.0])
        mid /= np.linalg.norm(mid)
        frame = translated(*((a + b) / 2))
        frame[:3, :3] = np.column_stack((mid, np.cross(axis, mid), axis))
        self.box(frame, [width, depth, np.linalg.norm(b - a)], color)


def fixed_scene():
    mesh = Mesh()
    mesh.box(translated(z=40), [760, 700, 80], "#697878")
    mesh.cylinder(np.array([0.0, 0.0, 80]), np.array([0.0, 0.0, 330]), 265, "#a7aba1")
    for top in (PICK, PLACE):
        height = top[2] - BRICK_H
        for x in (-236, 236):
            for y in (-180, 180):
                mesh.box(
                    translated(top[0] + x, top[1] + y, height / 2),
                    [48, 48, height],
                    "#8dadae",
                )
        mesh.box(translated(*top[:2], height - 38), [550, 435, 76], "#619a9c")
        mesh.box(translated(*top[:2], height - 9), [575, 455, 18], "#a4d1ca")
    return mesh


def robot_mesh(cell):
    f = chain(cell.q)
    p = np.array([a[:3, 3] for a in f])
    m = Mesh()
    gold, pale, dark = "#ffb62f", "#ffc44c", "#53626a"
    base = np.array([0.0, 0.0, 330])
    shoulder = p[1]
    m.beam(base, shoulder, 400, 330, gold)
    m.beam(shoulder, p[2], 225, 225, gold)
    # Offset cylinder on the upper arm visually distinguishes front and back.
    offset = f[1][:3, 2] * 145
    m.cylinder(
        shoulder + offset + 0.1 * (p[2] - shoulder),
        p[2] + offset - 0.2 * (p[2] - shoulder),
        46,
        dark,
    )
    m.beam(p[2], p[4], 164, 192, pale)
    m.beam(p[4], p[6], 148, 145, gold)
    for point, axis, radius, halfwidth in [
        (shoulder, f[1][:3, 2], 192, 165),
        (p[2], f[2][:3, 2], 155, 142),
        (p[4], f[4][:3, 2], 106, 88),
    ]:
        m.cylinder(point - axis * halfwidth, point + axis * halfwidth, radius, gold)
        m.cylinder(
            point + axis * halfwidth,
            point + axis * (halfwidth + 16),
            radius * 0.72,
            dark,
        )
    m.cylinder(p[6] - f[6][:3, 2] * 30, p[6] + f[6][:3, 2] * 20, 83, dark)
    m.box(f[6] @ translated(z=66), [158, 104, 95], "#7d8b8d")
    m.box(f[7] @ translated(z=-31), [188, 112, 28], "#324650")
    for x in (-57.0, 57.0):
        cup = f[7] @ translated(x=x)
        m.cylinder(cup[:3, 3] - cup[:3, 2] * 18, cup[:3, 3], 31, "#47575a")
    m.box(cell.brick, [235, 135, BRICK_H], "#e38154")
    return m


class Viewport(FigureCanvasQTAgg):
    def __init__(self, cell):
        fig = Figure(facecolor=BG)
        super().__init__(fig)
        self.ax = fig.add_axes(
            [-0.04, -0.03, 1.08, 1.06], projection="3d", computed_zorder=False
        )
        ax = self.ax
        ax.set_facecolor(BG)
        ax.set_axis_off()
        ax.set_proj_type("ortho")
        self.home_view()
        grid = []
        for k in range(-1500, 3001, 250):
            grid.append([[k, -1750, 0], [k, 2000, 0]])
        for k in range(-1750, 2001, 250):
            grid.append([[-1500, k, 0], [3000, k, 0]])
        ax.add_collection3d(
            Line3DCollection(grid, colors="#3f555a", linewidths=0.45, zorder=0)
        )
        for top, name in ((PICK, "PICK"), (PLACE, "PLACE")):
            ax.text(
                top[0] + 230,
                top[1] - 220,
                top[2] - 180,
                name,
                color="#c7e1d9",
                fontsize=7,
                zorder=4,
                ha="left",
                va="top",
                bbox=dict(facecolor=BG, alpha=0.82, edgecolor="none", pad=1.4),
            )
        self.fixed = fixed_scene()
        self.surfaces = Poly3DCollection(
            [], linewidths=0.30, edgecolors="#4a4b42", zorder=2
        )
        ax.add_collection3d(self.surfaces)
        self.frames = [
            Line3DCollection(
                [[[0, 0, 0], [1, 0, 0]]], colors=AXIS, linewidths=2.2, zorder=5
            )
            for _ in range(3)
        ]
        for artist in self.frames:
            ax.add_collection3d(artist)
        self.labels = [
            ax.text(
                0,
                0,
                0,
                s,
                color="#ebf1ee",
                fontsize=7,
                zorder=6,
                bbox=dict(facecolor=BG, alpha=0.85, edgecolor="none", pad=1.5),
            )
            for s in ("WORLD", "UF 1", "TCP")
        ]
        (self.trail,) = ax.plot([], [], [], color="#fff4ba", lw=1.5, zorder=4)
        self.comparison = [
            ax.plot([], [], [], color=c, lw=2, ls=ls, zorder=5)[0]
            for c, ls in (("#eb94cc", "--"), ("#57dfd2", ":"))
        ]
        self.show_trail = True
        self.show_frames = True
        self.update_cell(cell)

    def home_view(self):
        self.ax.set(xlim=(-550, 2300), ylim=(-1450, 1550), zlim=(-80, 2300))
        self.ax.set_box_aspect((2850, 3000, 2380), zoom=1.13)
        self.ax.view_init(elev=24, azim=-53)
        self.draw_idle()

    def compare(self, paths=()):
        for i, line in enumerate(self.comparison):
            arr = np.asarray(paths[i]).T if i < len(paths) else [[], [], []]
            line.set_data_3d(*arr)
        self.draw_idle()

    def update_cell(self, cell):
        m = robot_mesh(cell)
        self.surfaces.set_verts(self.fixed.faces + m.faces)
        self.surfaces.set_facecolor(self.fixed.colors + m.colors)
        for frame, lines, label in zip(
            (np.eye(4), translated(*UFRAME), chain(cell.q)[-1]),
            self.frames,
            self.labels,
        ):
            pt = frame[:3, 3]
            lines.set_segments([[pt, pt + axis * 250] for axis in frame[:3, :3].T])
            label.set_position_3d(pt + [0, 0, 62])
            label.set_visible(self.show_frames)
            lines.set_visible(self.show_frames)
        self.trail.set_data_3d(
            *(
                np.asarray(cell.trail).T
                if cell.trail and self.show_trail
                else [[], [], []]
            )
        )
        self.draw_idle()

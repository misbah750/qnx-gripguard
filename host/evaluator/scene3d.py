"""3D chase-camera renderer for the demo video (Panda3D, offscreen).

It draws a simulation run, not new physics. Every frame takes the car's position, heading,
steering, accelerations and wheel use from a trace written by the evaluator (results*/...trace.csv).
Road, scenery and weather are decoration chosen per scenario. Rain and fog are drawn for the wet
road. On the black-ice road, the ice is drawn as a faint sheen because it is meant to be hard to see.

    from evaluator.scene3d import World
    w = World("wet_curve")
    img = w.render(trace, i, t, "#338ced", aspect=1.65)   # HxWx3 uint8, 800 rows
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from scenarios.library import library

RW, RH = 1920, 1200  # offscreen buffer; images are resized to the panel by the caller

_BASE = None
_TEX = None


def _base():
    """One offscreen Panda3D instance per process."""
    global _BASE, _TEX
    if _BASE is None:
        from panda3d.core import loadPrcFileData
        loadPrcFileData("", "\n".join([
            "window-type offscreen", f"win-size {RW} {RH}", "framebuffer-multisample 1", "multisamples 8",
            "audio-library-name null", "sync-video 0", "notify-level warning", "default-directnotify-level warning",
            "textures-power-2 none"]))
        from direct.showbase.ShowBase import ShowBase
        from panda3d.core import Texture, AntialiasAttrib
        _BASE = ShowBase()
        _BASE.disableMouse()
        _BASE.camLens.setNearFar(0.3, 4000.0)
        _BASE.render.setAntialias(AntialiasAttrib.MMultisample)
        _TEX = Texture()
        _BASE.win.addRenderTexture(_TEX, _BASE.win.RTMCopyRam)
    return _BASE


# ------------------------------------------------------------------ mesh helpers
def _rgb(h: str) -> Tuple[float, float, float]:
    h = h.lstrip("#")
    return tuple(int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4))


class Mesh:
    """Collects flat-shaded triangles and quads, then becomes one GeomNode."""

    def __init__(self):
        self.v: List[Tuple[float, float, float]] = []
        self.n: List[Tuple[float, float, float]] = []
        self.c: List[Tuple[float, float, float, float]] = []
        self.uv: List[Tuple[float, float]] = []
        self.tri: List[Tuple[int, int, int]] = []

    def poly(self, pts, color, out=None, uvs=None, normal=None):
        """Convex polygon (fan). `out` is a direction the face should point to (fixes winding)."""
        p = np.asarray(pts, float)
        geo = np.cross(p[1] - p[0], p[2] - p[0])
        if np.linalg.norm(geo) < 1e-12:
            for k in range(3, len(p)):
                geo = np.cross(p[1] - p[0], p[k] - p[0])
                if np.linalg.norm(geo) > 1e-12:
                    break
        if out is not None and np.dot(geo, out) < 0:
            p = p[::-1]
            geo = -geo
            if uvs is not None:
                uvs = list(uvs)[::-1]
        nrm = geo if normal is None else np.asarray(normal, float)
        nrm = nrm / (np.linalg.norm(nrm) + 1e-12)
        base = len(self.v)
        col = tuple(color) + (1.0,) if len(color) == 3 else tuple(color)
        for k, q in enumerate(p):
            self.v.append(tuple(q))
            self.n.append(tuple(nrm))
            self.c.append(col)
            self.uv.append(tuple(uvs[k]) if uvs is not None else (0.0, 0.0))
        for k in range(1, len(p) - 1):
            self.tri.append((base, base + k, base + k + 1))

    def node(self, name: str):
        from panda3d.core import (Geom, GeomNode, GeomTriangles, GeomVertexData, GeomVertexFormat,
                                  GeomVertexWriter, NodePath)
        vd = GeomVertexData(name, GeomVertexFormat.getV3n3c4t2(), Geom.UHStatic)
        vd.setNumRows(len(self.v))
        wv, wn = GeomVertexWriter(vd, "vertex"), GeomVertexWriter(vd, "normal")
        wc, wt = GeomVertexWriter(vd, "color"), GeomVertexWriter(vd, "texcoord")
        for v, n, c, t in zip(self.v, self.n, self.c, self.uv):
            wv.addData3(*v)
            wn.addData3(*n)
            wc.addData4(*c)
            wt.addData2(*t)
        tris = GeomTriangles(Geom.UHStatic)
        for a, b, c in self.tri:
            tris.addVertices(a, b, c)
        g = Geom(vd)
        g.addPrimitive(tris)
        gn = GeomNode(name)
        gn.addGeom(g)
        return NodePath(gn)


def _ear_clip(pts: Sequence[Tuple[float, float]]) -> List[Tuple[int, int, int]]:
    """Triangulate a simple CCW polygon."""
    idx = list(range(len(pts)))
    out = []

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    guard = 0
    while len(idx) > 3 and guard < 500:
        guard += 1
        for k in range(len(idx)):
            i0, i1, i2 = idx[k - 1], idx[k], idx[(k + 1) % len(idx)]
            a, b, c = pts[i0], pts[i1], pts[i2]
            if cross(a, b, c) <= 0:
                continue
            if any(cross(a, b, pts[j]) > 0 and cross(b, c, pts[j]) > 0 and cross(c, a, pts[j]) > 0
                   for j in idx if j not in (i0, i1, i2)):
                continue
            out.append((i0, i1, i2))
            idx.pop(k)
            break
    out.append(tuple(idx))
    return out


def _texture(arr: np.ndarray, name: str):
    from panda3d.core import SamplerState, Texture
    h, w = arr.shape[:2]
    tex = Texture(name)
    tex.setup2dTexture(w, h, Texture.T_unsigned_byte, Texture.F_rgb8)
    tex.setRamImage(np.ascontiguousarray(arr[::-1, :, ::-1]).astype(np.uint8).tobytes())
    tex.setWrapU(SamplerState.WM_repeat)
    tex.setWrapV(SamplerState.WM_repeat)
    tex.setMinfilter(SamplerState.FT_linear_mipmap_linear)
    tex.setMagfilter(SamplerState.FT_linear)
    tex.setAnisotropicDegree(8)
    return tex


def _blur_wrap(a: np.ndarray, sy: float, sx: float) -> np.ndarray:
    """Gaussian blur that wraps around the edges (FFT), so textures tile without seams."""
    h, w = a.shape
    fy = np.fft.fftfreq(h)[:, None]
    fx = np.fft.fftfreq(w)[None, :]
    g = np.exp(-2 * (np.pi ** 2) * ((sy * fy) ** 2 + (sx * fx) ** 2))
    return np.real(np.fft.ifft2(np.fft.fft2(a) * g))


def _noise_tex(seed: int, size: int, lo: float, hi: float, grain: float, blotch: float, streak: bool = False):
    rng = np.random.default_rng(seed)
    a = _blur_wrap(rng.normal(0, 1, (size, size)), grain, grain)
    big = _blur_wrap(rng.normal(0, 1, (size, size)), size / 10, size / 10)
    if streak:
        a = a / (a.std() + 1e-6) + 0.8 * (lambda z: z / (z.std() + 1e-6))(_blur_wrap(rng.normal(0, 1, (size, size)),
                                                                                     4.0, 0.6))
    a = a / (a.std() + 1e-6) + blotch * big / (big.std() + 1e-6)
    a = (a - a.min()) / (a.max() - a.min())
    a = lo + (hi - lo) * a
    specks = rng.random((size, size)) > 0.985
    a[specks] = np.minimum(1.0, a[specks] + 0.12)
    g = (np.clip(a, 0, 1) * 255).astype(np.uint8)
    return np.repeat(g[:, :, None], 3, axis=2)


def _radial_tex(size: int = 128):
    y, x = np.mgrid[-1:1:size * 1j, -1:1:size * 1j]
    r = np.sqrt((x / 1.0) ** 2 + (y / 1.0) ** 2)
    a = np.clip(1.0 - r, 0, 1) ** 1.6
    return a


# ------------------------------------------------------------------ environments
ENV = {
    "rain": dict(zenith="#5d6773", horizon="#9aa3ad", fog=0.0075, sun=0.42, amb=0.62, sun_hpr=(140, -55, 0),
                 asphalt=(0.30, 0.31, 0.33), road_spec=0.85, grass=(0.30, 0.42, 0.24), gravel=(0.42, 0.40, 0.37),
                 tree=(0.13, 0.25, 0.14), hills="#7f8a86", rain=True, frost=False, clouds=0.0),
    "cold": dict(zenith="#3f6fae", horizon="#cfdbe6", fog=0.0022, sun=1.05, amb=0.50, sun_hpr=(-35, -22, 0),
                 asphalt=(0.42, 0.42, 0.43), road_spec=0.25, grass=(0.50, 0.56, 0.47), gravel=(0.55, 0.53, 0.50),
                 tree=(0.14, 0.24, 0.17), hills="#8fa1ad", rain=False, frost=True, clouds=0.55),
    "dry": dict(zenith="#3f78c4", horizon="#d9e3ea", fog=0.0020, sun=1.10, amb=0.40, sun_hpr=(60, -40, 0),
                asphalt=(0.40, 0.40, 0.41), road_spec=0.15, grass=(0.34, 0.50, 0.25), gravel=(0.55, 0.52, 0.47),
                tree=(0.12, 0.30, 0.14), hills="#88a0a8", rain=False, frost=False, clouds=0.45),
}
SCENARIO_ENV = {"wet_curve": "rain", "wet_s_curve": "rain", "black_ice_curve": "cold", "ice_curve": "cold",
                "ice_brake_in_curve": "cold", "dry_curve": "dry", "link_dropout": "dry"}

# Lane layout, metres left (+) of the simulated path: the car drives in the right-hand lane.
LANE = 3.6
ROAD_R, ROAD_L = -LANE / 2 - 0.25, LANE * 1.5 + 0.25


class World:
    def __init__(self, scenario: str):
        base = _base()
        from panda3d.core import (AmbientLight, DirectionalLight, Fog, Material, NodePath, TransparencyAttrib,
                                  Vec4)
        self.base = base
        self.sc = library()[scenario]
        self.env = ENV[SCENARIO_ENV.get(scenario, "dry")]
        e = self.env
        self.root = NodePath(f"world_{scenario}")
        tr = self.track = self.sc.make_track()
        # extend the centreline straight before the start and after the end
        step = 4
        s = tr.s[::step]
        x, y, psi = tr.x[::step], tr.y[::step], tr.psi[::step]
        pre = np.arange(-160.0, 0.0, 1.0)
        post = np.arange(1.0, 400.0, 1.0)
        self.cx = np.concatenate([x[0] + pre * math.cos(psi[0]), x, x[-1] + post * math.cos(psi[-1])])
        self.cy = np.concatenate([y[0] + pre * math.sin(psi[0]), y, y[-1] + post * math.sin(psi[-1])])
        self.cpsi = np.concatenate([np.full(len(pre), psi[0]), psi, np.full(len(post), psi[-1])])
        self.cs = np.concatenate([pre, s, s[-1] + post])

        self._build_ground()
        self._build_road()
        self._build_scenery(seed=len(scenario) * 7919)
        self._build_sky()
        if e.get("clouds", 0) > 0:
            self._build_clouds(e["clouds"])

        # lights
        sun = DirectionalLight("sun")
        k = e["sun"]
        sun.setColor(Vec4(k, k * 0.97, k * 0.92, 1))
        sun.setShadowCaster(True, 4096, 4096)
        from panda3d.core import ColorWriteAttrib, CullFaceAttrib, RenderState
        sun.setInitialState(RenderState.make(CullFaceAttrib.makeReverse(), ColorWriteAttrib.make(ColorWriteAttrib.COff)))
        lens = sun.getLens()
        lens.setFilmSize(46, 46)
        lens.setNearFar(1, 160)
        self.sun = self.root.attachNewNode(sun)
        self.sun.setHpr(*e["sun_hpr"])
        self.root.setLight(self.sun)
        amb = AmbientLight("amb")
        a = e["amb"]
        amb.setColor(Vec4(a * 0.95, a * 0.98, a * 1.05, 1))
        self.root.setLight(self.root.attachNewNode(amb))
        fog = Fog("fog")
        hz = _rgb(e["horizon"])
        fog.setColor(*hz)
        fog.setExpDensity(e["fog"])
        self.root.setFog(fog)
        self.root.setShaderAuto()
        self.cars: Dict[str, NodePath] = {}
        self.skids: Dict[str, List[Tuple[float, NodePath]]] = {}

    # -------------------------------------------------------------- building
    def _offset(self, i, off, z=0.0):
        return (self.cx[i] - off * math.sin(self.cpsi[i]), self.cy[i] + off * math.cos(self.cpsi[i]), z)

    def _strip(self, m: Mesh, a: float, b: float, z: float, color, uv_scale=None, keep=None):
        n = len(self.cs)
        for i in range(n - 1):
            if keep is not None and not keep(self.cs[i]):
                continue
            p = [self._offset(i, a, z), self._offset(i, b, z), self._offset(i + 1, b, z), self._offset(i + 1, a, z)]
            uvs = None
            if uv_scale:
                u0, u1 = a / uv_scale[0], b / uv_scale[0]
                v0, v1 = self.cs[i] / uv_scale[1], self.cs[i + 1] / uv_scale[1]
                uvs = [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]
            m.poly(p, color, out=(0, 0, 1), uvs=uvs, normal=(0, 0, 1))

    def _build_ground(self):
        from panda3d.core import Material
        e = self.env
        x0, x1 = self.cx.min() - 1500, self.cx.max() + 1500
        y0, y1 = self.cy.min() - 1500, self.cy.max() + 1500
        m = Mesh()
        tile = 9.0
        m.poly([(x0, y0, 0), (x1, y0, 0), (x1, y1, 0), (x0, y1, 0)], e["grass"], out=(0, 0, 1),
               uvs=[(x0 / tile, y0 / tile), (x1 / tile, y0 / tile), (x1 / tile, y1 / tile), (x0 / tile, y1 / tile)])
        g = m.node("ground")
        g.reparentTo(self.root)
        g.setTexture(_texture(_noise_tex(3, 512, 0.62, 1.0, 1.2, 1.2, streak=True), "grass"))
        mat = Material()
        mat.setSpecular((0.02, 0.02, 0.02, 1))
        mat.setShininess(5)
        g.setMaterial(mat)
        # mown stripes along the verges for a sense of speed
        st = Mesh()
        dark = tuple(c * 0.88 for c in e["grass"])
        for side, (a, b) in ((1, (ROAD_L + 1.2, ROAD_L + 14)), (-1, (ROAD_R - 14, ROAD_R - 1.2))):
            self._strip(st, a, b, 0.012, dark, keep=lambda s: int(math.floor(s / 6.0)) % 2 == 0)
        sn = st.node("stripes")
        sn.reparentTo(self.root)
        sn.setTexture(_texture(_noise_tex(5, 256, 0.75, 1.0, 1.0, 0.6, streak=True), "stripe"))

    def _build_road(self):
        from panda3d.core import Material, TransparencyAttrib
        e = self.env
        m = Mesh()
        self._strip(m, ROAD_R, ROAD_L, 0.03, e["asphalt"], uv_scale=(3.0, 3.0))
        road = m.node("road")
        road.reparentTo(self.root)
        road.setTexture(_texture(_noise_tex(11, 512, 0.55, 1.0, 0.7, 0.9), "asphalt"))
        mat = Material()
        sp = e["road_spec"]
        mat.setSpecular((sp, sp, sp, 1))
        mat.setShininess(28 if sp > 0.5 else 12)
        road.setMaterial(mat)
        sh = Mesh()
        self._strip(sh, ROAD_R - 0.9, ROAD_R, 0.022, e["gravel"], uv_scale=(1.0, 1.5))
        self._strip(sh, ROAD_L, ROAD_L + 0.9, 0.022, e["gravel"], uv_scale=(1.0, 1.5))
        shn = sh.node("shoulders")
        shn.reparentTo(self.root)
        shn.setTexture(_texture(_noise_tex(13, 256, 0.6, 1.0, 0.6, 0.3), "gravel"))
        lines = Mesh()
        white = (0.86, 0.86, 0.84)
        self._strip(lines, ROAD_R + 0.25, ROAD_R + 0.40, 0.04, white)
        self._strip(lines, ROAD_L - 0.40, ROAD_L - 0.25, 0.04, white)
        self._strip(lines, LANE / 2 - 0.07, LANE / 2 + 0.07, 0.04, white, keep=lambda s: (s % 12.0) < 4.0)
        ln = lines.node("lines")
        ln.reparentTo(self.root)
        lmat = Material()
        lmat.setSpecular((0.3, 0.3, 0.3, 1))
        lmat.setShininess(20)
        ln.setMaterial(lmat)
        # low-grip zones: a faint glossy sheen (black ice is meant to be hard to see)
        for z in self.track.zones:
            zm = Mesh()
            self._strip(zm, ROAD_R + 0.1, ROAD_L - 0.1, 0.045, (0.05, 0.07, 0.10, 0.30),
                        keep=lambda s, z=z: z.s0 <= s < z.s1)
            zn = zm.node("ice")
            zn.reparentTo(self.root)
            zn.setTransparency(TransparencyAttrib.MAlpha)
            im = Material()
            im.setSpecular((1.0, 1.0, 1.0, 1))
            im.setShininess(90)
            zn.setMaterial(im)

    def _build_scenery(self, seed: int):
        e = self.env
        rng = np.random.default_rng(seed)
        cxy = np.column_stack([self.cx, self.cy])
        trees = Mesh()
        trunk_c = (0.30, 0.22, 0.15)
        for i in range(0, len(self.cs), 9):
            for side in (1, -1):
                if rng.random() < 0.25:
                    continue
                off = side * (11 + rng.exponential(16)) + (LANE if side > 0 else 0)
                px, py, _ = self._offset(i, off)
                px += rng.normal(0, 3)
                py += rng.normal(0, 3)
                if np.min(np.hypot(cxy[:, 0] - px, cxy[:, 1] - py)) < 9.5:
                    continue
                h = rng.uniform(7, 15)
                r = h * rng.uniform(0.22, 0.30)
                shade = rng.uniform(0.75, 1.15)
                col = tuple(min(1, c * shade) for c in e["tree"])
                if e["frost"]:
                    col = tuple(min(1, 0.75 * c + 0.12) for c in col)
                self._cone(trees, px, py, h * 0.22, r, h, col, 9)
                self._cone(trees, px, py, h * 0.45, r * 0.75, h * 0.55 + h * 0.45, tuple(c * 0.92 for c in col), 9)
                self._cyl(trees, px, py, 0.0, h * 0.25, 0.18 + h * 0.01, trunk_c, 6)
        tn = trees.node("trees")
        tn.reparentTo(self.root)
        # delineator posts
        posts = Mesh()
        for i in range(0, len(self.cs), 25):
            for off in (ROAD_R - 1.3, ROAD_L + 1.3):
                px, py, _ = self._offset(i, off)
                self._box(posts, px, py, 0.0, 0.07, 0.07, 1.0, (0.92, 0.92, 0.90), self.cpsi[i])
                self._box(posts, px, py, 0.80, 0.075, 0.075, 0.12, (0.08, 0.08, 0.08), self.cpsi[i])
        pn = posts.node("posts")
        pn.reparentTo(self.root)
        # distant hills
        hills = Mesh()
        cxm, cym = self.cx.mean(), self.cy.mean()
        hc = _rgb(e["hills"])
        for k in range(46):
            a = 2 * math.pi * k / 46 + rng.normal(0, 0.03)
            dist = rng.uniform(900, 1300)
            self._cone(hills, cxm + dist * math.cos(a), cym + dist * math.sin(a), 0.0, rng.uniform(160, 300),
                       rng.uniform(45, 110), hc, 12)
        hn = hills.node("hills")
        hn.reparentTo(self.root)

    @staticmethod
    def _cone(m: Mesh, x, y, z0, r, z1, col, n):
        for k in range(n):
            a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
            p0 = (x + r * math.cos(a0), y + r * math.sin(a0), z0)
            p1 = (x + r * math.cos(a1), y + r * math.sin(a1), z0)
            mid = (a0 + a1) / 2
            m.poly([p0, p1, (x, y, z1)], col, out=(math.cos(mid), math.sin(mid), r / max(z1 - z0, 1e-3)))

    @staticmethod
    def _cyl(m: Mesh, x, y, z0, z1, r, col, n):
        for k in range(n):
            a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
            q = [(x + r * math.cos(a0), y + r * math.sin(a0), z0), (x + r * math.cos(a1), y + r * math.sin(a1), z0),
                 (x + r * math.cos(a1), y + r * math.sin(a1), z1), (x + r * math.cos(a0), y + r * math.sin(a0), z1)]
            mid = (a0 + a1) / 2
            m.poly(q, col, out=(math.cos(mid), math.sin(mid), 0))

    @staticmethod
    def _box(m: Mesh, x, y, z, hx, hy, h, col, psi=0.0):
        c, s = math.cos(psi), math.sin(psi)

        def P(dx, dy, dz):
            return (x + dx * c - dy * s, y + dx * s + dy * c, z + dz)
        corners = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
        for k in range(4):
            (ax, ay), (bx, by) = corners[k], corners[(k + 1) % 4]
            nx, ny = (ax + bx) / 2, (ay + by) / 2
            m.poly([P(ax, ay, 0), P(bx, by, 0), P(bx, by, h), P(ax, ay, h)], col,
                   out=(nx * c - ny * s, nx * s + ny * c, 0))
        m.poly([P(*corners[k], h) for k in range(4)], col, out=(0, 0, 1))

    def _build_clouds(self, cover: float):
        """A high layer of soft procedural clouds (unlit), fading into the haze at the horizon."""
        from panda3d.core import CardMaker, SamplerState, Texture, TransparencyAttrib
        rng = np.random.default_rng(42)
        n = 512
        a = sum(_blur_wrap(rng.normal(0, 1, (n, n)), sg, sg) * w for sg, w in ((40, 1.0), (14, 0.45), (5, 0.2)))
        a = (a - a.mean()) / (a.std() + 1e-9)
        alpha = np.clip((a - (1.1 - 1.6 * cover)) / 1.3, 0, 1) ** 1.3 * 0.92
        shade = np.clip(0.80 + 0.20 * np.clip(-a / 2.5, -1, 1), 0, 1)
        rgba = np.zeros((n, n, 4), np.uint8)
        rgba[..., 0] = rgba[..., 1] = (shade * 255).astype(np.uint8)
        rgba[..., 2] = np.clip(shade * 255 * 1.02, 0, 255).astype(np.uint8)
        rgba[..., 3] = (alpha * 255).astype(np.uint8)
        tex = Texture("clouds")
        tex.setup2dTexture(n, n, Texture.T_unsigned_byte, Texture.F_rgba8)
        tex.setRamImage(np.ascontiguousarray(rgba[:, :, [2, 1, 0, 3]]).tobytes())
        tex.setWrapU(SamplerState.WM_repeat)
        tex.setWrapV(SamplerState.WM_repeat)
        tex.setMinfilter(SamplerState.FT_linear_mipmap_linear)
        cm = CardMaker("clouds")
        cm.setFrame(-4000, 4000, -4000, 4000)
        cm.setUvRange((0, 0), (5, 5))
        c = self.root.attachNewNode(cm.generate())
        c.setP(90)
        c.setPos(self.cx.mean(), self.cy.mean(), 420)
        c.setTexture(tex)
        c.setTransparency(TransparencyAttrib.MAlpha)
        c.setLightOff(1)
        c.setShaderOff(1)
        c.setTwoSided(True)
        c.setDepthWrite(False)
        c.setBin("background", 5)

    def _build_sky(self):
        from panda3d.core import Material
        zen, hor = np.array(_rgb(self.env["zenith"])), np.array(_rgb(self.env["horizon"]))
        m = Mesh()
        R = 3000.0
        nl, na = 48, 36
        for j in range(nl):
            e0, e1 = math.radians(-8 + 98 * j / nl), math.radians(-8 + 98 * (j + 1) / nl)
            for k in range(na):
                a0, a1 = 2 * math.pi * k / na, 2 * math.pi * (k + 1) / na

                def P(e, a):
                    return (R * math.cos(e) * math.cos(a), R * math.cos(e) * math.sin(a), R * math.sin(e))
                f = max(0.0, (e0 + e1) / 2) / (math.pi / 2)
                col = hor + (zen - hor) * (f ** 0.55)
                m.poly([P(e0, a0), P(e0, a1), P(e1, a1), P(e1, a0)], tuple(col), out=(0, 0, 0),
                       normal=(0, 0, 1))
        self.sky = m.node("sky")
        self.sky.reparentTo(self.root)
        self.sky.setBin("background", 0)
        self.sky.setDepthWrite(False)
        self.sky.setLightOff(1)
        self.sky.setFogOff(1)
        self.sky.setShaderOff(1)
        self.sky.setTwoSided(True)

    # -------------------------------------------------------------- car
    def car(self, color: str):
        if color in self.cars:
            return self.cars[color]
        from panda3d.core import Material, NodePath, TransparencyAttrib
        paint = _rgb(color)
        glass = (0.06, 0.08, 0.10)
        root = NodePath("car")
        body = Mesh()
        dark = (0.05, 0.05, 0.055)
        # side view of the lower body (forward f, height z) and of the cabin; plan view rounds the ends
        top_lo = [(-2.38, 0.70), (-2.30, 0.84), (-2.10, 0.90), (-1.45, 0.92), (1.15, 0.86), (1.70, 0.80),
                  (2.25, 0.72), (2.38, 0.64)]
        bot_lo = [(-2.38, 0.46), (-2.28, 0.32), (-2.18, 0.28), (2.22, 0.28), (2.33, 0.36), (2.38, 0.48)]
        top_gh = [(-1.55, 0.92), (-0.80, 1.40), (0.35, 1.37), (1.12, 0.87)]

        def interp(pts, f):
            return float(np.interp(f, [q[0] for q in pts], [q[1] for q in pts]))

        def hw_plan(f):
            e = max(0.0, abs(f) - 1.75) / 0.92
            return 0.90 * math.sqrt(max(0.0, 1.0 - e * e))

        def sec_lo(f):
            hw, zb, zt = hw_plan(f), interp(bot_lo, f), interp(top_lo, f)
            right = [(hw * 0.94, zb), (hw, min(zb + 0.10, zt)), (hw, max(zt - 0.12, zb)), (hw * 0.95, zt - 0.03),
                     (hw * 0.82, zt)]
            return right + [(-x, z) for x, z in right[::-1]] + [right[0]]

        def sec_gh(f):
            zb, zt = interp(top_lo, f), interp(top_gh, f)
            wb = hw_plan(f) * 0.90
            wt = 0.66
            right = [(wb, zb), (wb - (wb - wt) * 0.85, zb + (zt - zb) * 0.85), (wt * 0.92, zt)]
            return right + [(-x, z) for x, z in right[::-1]] + [right[0]]

        def col_lo(f, j):
            return paint

        def col_gh(f, j):
            side = j in (0, 1, 3, 4)
            if side:
                pillar = f < -1.28 or f > 0.98 or -0.30 < f < -0.18
                return paint if pillar else glass
            return glass if (f > 0.36 or f < -0.78) else paint

        self._tube(body, np.linspace(-2.38, 2.38, 44), sec_lo, col_lo)
        self._tube(body, np.linspace(-1.55, 1.12, 26), sec_gh, col_gh, caps=False)
        # wheel arches, sills and mirrors
        for fy in (1.42, -1.42):
            for sgn in (-1, 1):
                arc = [(sgn * (hw_plan(fy) + 0.004), fy + 0.44 * math.cos(a), 0.33 + 0.44 * math.sin(a))
                       for a in np.linspace(math.radians(-8), math.radians(188), 18)]
                body.poly(arc, dark, out=(sgn, 0, 0))
        for sgn in (-1, 1):
            self._box(body, sgn * 0.92, 0.0, 0.27, 0.035, 0.95, 0.10, dark)
            self._box(body, sgn * 0.86, 0.98, 0.86, 0.075, 0.045, 0.085, paint)
        bn = body.node("body")
        bn.reparentTo(root)
        pm = Material()
        pm.setSpecular((0.9, 0.9, 0.9, 1))
        pm.setShininess(70)
        bn.setMaterial(pm)
        # lights and plate (unlit, so they glow)
        tail, head = Mesh(), Mesh()
        for sgn in (-1, 1):
            tail.poly([(sgn * 0.30, -2.392, 0.58), (sgn * 0.60, -2.392, 0.58), (sgn * 0.60, -2.392, 0.68),
                       (sgn * 0.30, -2.392, 0.68)], (1, 1, 1), out=(0, -1, 0))
            head.poly([(sgn * 0.30, 2.392, 0.54), (sgn * 0.56, 2.392, 0.54), (sgn * 0.56, 2.392, 0.62),
                       (sgn * 0.30, 2.392, 0.62)], (0.95, 0.95, 0.90), out=(0, 1, 0))
        for m, name in ((tail, "tail"), (head, "head")):
            nd = m.node(name)
            nd.reparentTo(root)
            nd.setLightOff(1)
            nd.setShaderOff(1)
            nd.setTwoSided(True)
            if name == "tail":
                self_tail = nd
        plate = Mesh()
        plate.poly([(-0.26, -2.395, 0.46), (0.26, -2.395, 0.46), (0.26, -2.395, 0.57), (-0.26, -2.395, 0.57)],
                   (0.85, 0.85, 0.82), out=(0, -1, 0))
        plate.poly([(-0.80, -2.26, 0.30), (0.80, -2.26, 0.30), (0.80, -2.26, 0.42), (-0.80, -2.26, 0.42)],
                   (0.10, 0.10, 0.11), out=(0, -1, 0))
        pn = plate.node("plate")
        pn.reparentTo(root)
        # wheels (front ones steer)
        wheels = []
        for fy in (1.42, -1.42):
            for sx in (-1, 1):
                w = Mesh()
                self._wheel(w, sx * 0.80, 0.33, 0.33, 0.24, sx)
                wn = w.node("wheel")
                holder = root.attachNewNode("wheel_holder")
                holder.setPos(0, fy, 0)
                wn.reparentTo(holder)
                wn.setPos(0, 0, 0)
                wheels.append((fy > 0, holder))
        # contact shadow
        from panda3d.core import CardMaker, Texture
        cm = CardMaker("ao")
        cm.setFrame(-1.25, 1.25, -2.75, 2.75)
        ao = root.attachNewNode(cm.generate())
        ao.setP(-90)
        ao.setZ(0.06)
        ao.setTransparency(TransparencyAttrib.MAlpha)
        a = _radial_tex(128)
        aot = Texture("ao")
        aot.setup2dTexture(128, 128, Texture.T_unsigned_byte, Texture.F_rgba8)
        rgba = np.zeros((128, 128, 4), np.uint8)
        rgba[..., 3] = (np.clip(a * 1.6, 0, 1) * 175).astype(np.uint8)
        aot.setRamImage(rgba.tobytes())
        ao.setTexture(aot)
        ao.setLightOff(1)
        ao.setShaderOff(1)
        ao.setColor(0, 0, 0, 1)
        ao.setDepthWrite(False)
        ao.setBin("transparent", 0)
        root.setPythonTag("wheels", wheels)
        root.setPythonTag("body", bn)
        root.setPythonTag("internals", self._internals(root))
        root.setPythonTag("lights", self_tail)
        self.cars[color] = root
        return root

    # Where the parts sit in the car frame (x right, y forward, z up), for the x-ray view and its labels.
    PARTS = {
        "qnx": (0.0, -0.95, 0.52), "imu": (0.0, 0.05, 0.36), "steer": (0.36, 0.95, 0.78),
        "rain": (0.0, 0.42, 1.30), "wheel_fl": (-0.80, 1.42, 0.33), "wheel_fr": (0.80, 1.42, 0.33),
        "wheel_rl": (-0.80, -1.42, 0.33), "wheel_rr": (0.80, -1.42, 0.33), "eps": (0.0, 1.42, 0.40),
        "motor": (0.0, 1.85, 0.52),
    }

    def _internals(self, root):
        from panda3d.core import LineSegs
        node = root.attachNewNode("internals")
        m = Mesh()
        P = self.PARTS
        self._box(m, *P["qnx"], 0.20, 0.15, 0.10, (0.20, 0.55, 0.93))
        self._box(m, P["imu"][0], P["imu"][1], P["imu"][2] - 0.04, 0.05, 0.05, 0.08, (0.98, 0.70, 0.08))
        self._box(m, P["steer"][0], P["steer"][1], P["steer"][2] - 0.04, 0.05, 0.05, 0.08, (0.98, 0.70, 0.08))
        self._box(m, P["rain"][0], P["rain"][1], P["rain"][2] - 0.03, 0.07, 0.04, 0.05, (0.98, 0.70, 0.08))
        for k in ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"):
            x, y, z = P[k]
            self._box(m, x * 0.80, y, z - 0.05, 0.04, 0.05, 0.10, (0.98, 0.70, 0.08))
        self._box(m, 0.0, P["eps"][1], P["eps"][2] - 0.04, 0.62, 0.05, 0.08, (0.55, 0.57, 0.60))
        self._box(m, 0.0, P["motor"][1], 0.30, 0.42, 0.28, 0.40, (0.40, 0.42, 0.45))
        parts = m.node("parts")
        parts.reparentTo(node)
        parts.setLightOff(1)
        parts.setShaderOff(1)
        ls = LineSegs("wires")
        ls.setThickness(2.0)
        ls.setColor(0.45, 0.72, 1.0, 1)
        qx, qy, qz = P["qnx"]
        for k in ("imu", "steer", "rain", "wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr", "eps", "motor"):
            x, y, z = P[k]
            if k.startswith("wheel"):
                x *= 0.80
            ls.moveTo(qx, qy, qz)
            ls.drawTo(qx, qy, 0.30)
            ls.drawTo(x, qy if abs(y - qy) < 0.01 else y, 0.30)
            ls.drawTo(x, y, z)
        wires = node.attachNewNode(ls.create())
        wires.setLightOff(1)
        wires.setShaderOff(1)
        node.setDepthTest(False)
        node.setDepthWrite(False)
        node.setBin("fixed", 50)
        node.hide()
        return node

    def set_xray(self, car, on: bool):
        from panda3d.core import TransparencyAttrib
        body = car.getPythonTag("body")
        if on:
            body.setTransparency(TransparencyAttrib.MAlpha)
            body.setAlphaScale(0.30)
            body.setDepthWrite(False)
            body.setBin("transparent", 10)
            car.getPythonTag("internals").show()
        else:
            body.clearTransparency()
            body.clearColorScale()
            body.setDepthWrite(True)
            body.clearBin()
            car.getPythonTag("internals").hide()

    def project(self, car, pts, w: int, h: int):
        """Pixel positions (x right, y down) of car-frame points in the last rendered view."""
        from panda3d.core import Point2, Point3
        base = self.base
        lens = base.cam.node().getLens()
        out = []
        for p in pts:
            pc = base.cam.getRelativePoint(car, Point3(*p))
            f = Point2()
            ok = lens.project(pc, f)
            out.append(((f[0] + 1) / 2 * w, (1 - (f[1] + 1) / 2) * h, bool(ok)))
        return out

    @staticmethod
    def _tube(m: Mesh, fs, section, color, caps=True):
        """Body made of cross-sections (x, z) taken at forward positions fs."""
        secs = [section(f) for f in fs]
        for k in range(len(fs) - 1):
            A, B = secs[k], secs[k + 1]
            fm = 0.5 * (fs[k] + fs[k + 1])
            zc = 0.5 * (min(z for _, z in A) + max(z for _, z in A))
            for j in range(len(A) - 1):
                q = [(A[j][0], fs[k], A[j][1]), (A[j + 1][0], fs[k], A[j + 1][1]),
                     (B[j + 1][0], fs[k + 1], B[j + 1][1]), (B[j][0], fs[k + 1], B[j][1])]
                cx = sum(p[0] for p in q) / 4
                cz = sum(p[2] for p in q) / 4
                m.poly(q, color(fm, j), out=(cx, 0.0, cz - zc))
        if caps:
            for f, sec, sgn in ((fs[0], secs[0], -1), (fs[-1], secs[-1], 1)):
                m.poly([(x, f, z) for x, z in sec[:-1]], color(f, -1), out=(0, sgn, 0))

    @staticmethod
    def _wheel(m: Mesh, x, z, r, w, sgn, n=16):
        tyre, rim = (0.07, 0.07, 0.075), (0.55, 0.57, 0.60)
        xi, xo = x - sgn * w / 2, x + sgn * w / 2
        for k in range(n):
            a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
            p = lambda xx, a, rr=r: (xx, rr * math.cos(a), z + rr * math.sin(a))  # noqa: E731
            mid = (a0 + a1) / 2
            m.poly([p(xi, a0), p(xo, a0), p(xo, a1), p(xi, a1)], tyre, out=(0, math.cos(mid), math.sin(mid)))
            m.poly([p(xo, a0), p(xo, a1), (xo, 0, z)], tyre, out=(sgn, 0, 0))
            m.poly([p(xo + sgn * 0.003, a0, r * 0.62), p(xo + sgn * 0.003, a1, r * 0.62),
                    (xo + sgn * 0.003, 0, z)], rim, out=(sgn, 0, 0))

    # -------------------------------------------------------------- skid marks
    def skid_marks(self, key: str, d) -> List[Tuple[float, object]]:
        """Dark tyre marks wherever the tyres were at their grip limit, grouped in 0.5 s chunks."""
        if key in self.skids:
            return self.skids[key]
        from panda3d.core import TransparencyAttrib
        util = np.maximum(d["util_f"], d["util_r"])
        hot = (util > 0.97) | (np.abs(d["beta"]) > 0.08)
        chunks = []
        cur, cur_t = None, None
        for i in range(1, len(d["t"])):
            if not (hot[i] and hot[i - 1]):
                continue
            tchunk = math.floor(d["t"][i] / 0.5) * 0.5
            if cur is None or tchunk != cur_t:
                if cur is not None:
                    chunks.append((cur_t, cur))
                cur, cur_t = Mesh(), tchunk
            for fwd, lat in ((-1.42, 0.80), (-1.42, -0.80), (1.42, 0.80), (1.42, -0.80)):
                pts = []
                for j in (i - 1, i):
                    c, s = math.cos(d["psi"][j]), math.sin(d["psi"][j])
                    pts.append((d["x"][j] + fwd * c - lat * s, d["y"][j] + fwd * s + lat * c))
                (xa, ya), (xb, yb) = pts
                dx, dy = xb - xa, yb - ya
                L = math.hypot(dx, dy) + 1e-9
                nx, ny = -dy / L * 0.11, dx / L * 0.11
                cur.poly([(xa - nx, ya - ny, 0.05), (xa + nx, ya + ny, 0.05), (xb + nx, yb + ny, 0.05),
                          (xb - nx, yb - ny, 0.05)], (0.03, 0.03, 0.03, 0.55), out=(0, 0, 1), normal=(0, 0, 1))
        if cur is not None:
            chunks.append((cur_t, cur))
        nodes = []
        for tc, m in chunks:
            nd = m.node("skid")
            nd.setTransparency(TransparencyAttrib.MAlpha)
            nd.setDepthWrite(False)
            nd.setLightOff(1)
            nd.setShaderOff(1)
            nodes.append((tc, nd))
        self.skids[key] = nodes
        return nodes

    # -------------------------------------------------------------- render
    def pose_car(self, car, d, i):
        x, y, psi = d["x"][i], d["y"][i], d["psi"][i]
        car.setPos(x, y, 0.0)
        roll = float(np.clip(d["ay"][i] * 0.55, -5, 5))
        pitch = float(np.clip(d["ax"][i] * 0.45, -3.5, 3.0))
        car.setHpr(math.degrees(psi) - 90.0, pitch, roll)
        for front, holder in car.getPythonTag("wheels"):
            holder.setH(math.degrees(d["delta"][i]) if front else 0.0)
        braking = d["cmd_accel"][i] < -0.4
        lit = car.getPythonTag("lights")
        lit.setColor((1.0, 0.10, 0.08, 1) if braking else (0.55, 0.04, 0.04, 1), 1)

    def _aim_sun(self, x, y):
        self.sun.setPos(x, y, 0.0)
        self.sun.setPos(self.sun, 0, -90.0, 0)

    def _activate(self):
        base = self.base
        for ch in base.render.getChildren():
            if ch.getName().startswith("world_") and ch != self.root:
                ch.detachNode()
        if self.root.getParent() != base.render:
            self.root.reparentTo(base.render)
        base.setBackgroundColor(*_rgb(self.env["horizon"]), 1)

    def _finish(self, aspect: float, rain_t: Optional[float]):
        import cv2
        base = self.base
        base.camLens.setAspectRatio(aspect)
        self.sky.setPos(base.cam.getPos(base.render))
        base.graphicsEngine.renderFrame()
        img = np.frombuffer(_TEX.getRamImageAs("RGB"), np.uint8).reshape(_TEX.getYSize(), _TEX.getXSize(), 3)
        img = img[::-1].copy()
        if self.env["rain"] and rain_t is not None:
            img = self._rain(img, rain_t)
        return (img * _vignette(img.shape[:2])).astype(np.uint8)

    def _rain(self, img, t):
        import cv2
        h, w = img.shape[:2]
        rng = np.random.default_rng(7)
        n = int(420 * (w * h) / (1280 * 800))
        x0 = rng.uniform(0, w, n)
        y0 = rng.uniform(0, h, n)
        sp = rng.uniform(1600, 2600, n)
        ln = rng.uniform(16, 34, n) * h / 800
        y = (y0 + sp * t) % (h + 60) - 30
        x = (x0 - 0.18 * sp * t) % w
        over = img.copy()
        for k in range(n):
            cv2.line(over, (int(x[k]), int(y[k])), (int(x[k] - 0.18 * ln[k]), int(y[k] - ln[k])), (205, 210, 218), 1,
                     cv2.LINE_AA)
        return cv2.addWeighted(over, 0.45, img, 0.55, 0)

    def render(self, d, i: int, t: float, color: str, key: str, aspect: float, cam_course: np.ndarray):
        """Chase camera behind the car of trace `d` at sample i (video time t, for the rain)."""
        from panda3d.core import Point3
        self._activate()
        base = self.base
        for c in self.cars.values():
            c.detachNode()
        car = self.car(color)
        car.reparentTo(self.root)
        self.set_xray(car, False)
        self.pose_car(car, d, i)
        for k, nodes in self.skids.items():
            for tc, nd in nodes:
                nd.detachNode()
        for tc, nd in self.skid_marks(key, d):
            if tc <= d["t"][i]:
                nd.reparentTo(self.root)
        x, y = d["x"][i], d["y"][i]
        c = cam_course[i]
        cx, cy = math.cos(c), math.sin(c)
        base.cam.setPos(x - 8.6 * cx, y - 8.6 * cy, 3.0)
        base.cam.lookAt(Point3(x + 8.0 * cx, y + 8.0 * cy, 0.9))
        base.camLens.setFov(58)
        self._aim_sun(x, y)
        return self._finish(aspect, t)

    def render_orbit(self, d, i: int, t: float, color: str, key: str, angle: float, aspect: float,
                     radius: float = 7.5, height: float = 1.6, xray: bool = False, look_z: float = 0.75,
                     fov: float = 46.0, rain: bool = True):
        """Cinematic camera circling the car (for title cards)."""
        from panda3d.core import Point3
        self._activate()
        base = self.base
        for c in self.cars.values():
            c.detachNode()
        car = self.car(color)
        car.reparentTo(self.root)
        self.pose_car(car, d, i)
        for k, nodes in self.skids.items():
            for tc, nd in nodes:
                nd.detachNode()
        self.set_xray(car, xray)
        x, y, psi = d["x"][i], d["y"][i], d["psi"][i]
        a = psi + angle
        base.cam.setPos(x + radius * math.cos(a), y + radius * math.sin(a), height)
        base.cam.lookAt(Point3(x, y, look_z))
        base.camLens.setFov(fov)
        self._aim_sun(x, y)
        return self._finish(aspect, t if rain else None)


_VIG: Dict[Tuple[int, int], np.ndarray] = {}


def _vignette(shape) -> np.ndarray:
    if shape not in _VIG:
        h, w = shape
        yy, xx = np.mgrid[0:h, 0:w]
        v = 1.0 - 0.22 * (((xx - w / 2) / (w / 2)) ** 2 + ((yy - h / 2) / (h / 2)) ** 2) ** 1.5
        _VIG[shape] = v[..., None].astype(np.float32)
    return _VIG[shape]


_WORLDS: Dict[str, "World"] = {}


def get_world(scenario: str) -> "World":
    if scenario not in _WORLDS:
        _WORLDS[scenario] = World(scenario)
    return _WORLDS[scenario]


def camera_course(d, tau: float = 0.45) -> np.ndarray:
    """Direction the chase camera looks: the smoothed direction of travel (not the car's heading),
    so a sliding car is seen turning sideways."""
    dx, dy = np.gradient(d["x"]), np.gradient(d["y"])
    course = np.unwrap(np.arctan2(dy, dx))
    moving = np.hypot(dx, dy) > 2e-3
    for k in range(1, len(course)):
        if not moving[k]:
            course[k] = course[k - 1]
    out = np.empty_like(course)
    out[0] = course[0]
    a = 1.0 - math.exp(-0.02 / tau)
    for k in range(1, len(course)):
        out[k] = out[k - 1] + a * (course[k] - out[k - 1])
    return out

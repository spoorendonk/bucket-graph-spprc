"""Draw the docs site's figure, logo and favicon from the code's own bucket graph.

Run it from the repository root, with the dump program built (the build makes
it as `docs_bucket_graph`):

    python3 docs/figures/make_bucket_graph.py build/docs_bucket_graph

The dump program (bucket_graph.cpp) solves a small SPPRC and prints its
buckets, bucket arcs and optimal path. This script checks them (see `check`)
and writes, next to itself, `bucket-graph-light.svg` and `bucket-graph-dark.svg`
(the landing page's figure, one per Furo colour mode), `logo-light.svg`,
`logo-dark.svg` and `favicon.svg` (the optimal path's buckets and arcs, cut
from it), and `bucket-graph-card.png` (the light figure on a white card, the
image a link to the site shows on LinkedIn and elsewhere, which do not render
SVG). The PNG needs cairosvg, which `uvx` fetches. The docs build uses the
committed files and never runs this script; the ctest test `docs_figure` runs
it with `--check`, which writes nothing and fails when a committed SVG is not
the one it would draw.
"""

import argparse
import itertools
import json
import subprocess
import sys
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
CAIROSVG = ["uvx", "--from", "cairosvg==2.9.1", "cairosvg"]
CARD_SIZE = (1200, 627)  # LinkedIn's 1.91:1


@dataclass(frozen=True)
class Palette:
    """Colours of one Furo mode; `accent` is conf.py's color-brand-primary."""

    accent: str
    on_accent: str
    ink: str
    faded: str
    bucket: str


LIGHT = Palette("#6d28d9", "#ffffff", "#374151", "#9ca3af", "#ede9fe")
DARK = Palette("#a78bfa", "#1e1b2e", "#d1d5db", "#6b7280", "#2e2a45")
FAVICON_ACCENT = "#8b5cf6"


@dataclass(frozen=True)
class Arc:
    tail: int
    head: int
    cost: float
    time: float


@dataclass(frozen=True)
class Bucket:
    vertex: int
    lb: float
    ub: float
    arcs: tuple[tuple[int, int], ...]  # (arc, bucket it lands in)


@dataclass(frozen=True)
class Graph:
    source: int
    sink: int
    step: float
    arcs: list[Arc]
    windows: list[tuple[float, float]]
    buckets: list[Bucket]
    path: list[int]  # the optimal path's arcs
    cost: float

    @staticmethod
    def load(text: str) -> "Graph":
        d: dict[str, Any] = json.loads(text)
        return Graph(
            d["source"],
            d["sink"],
            d["step"],
            [Arc(a["from"], a["to"], a["cost"], a["time"]) for a in d["arcs"]],
            [(lb, ub) for lb, ub in d["windows"]],
            [
                Bucket(b["vertex"], b["lb"], b["ub"], tuple((a, t) for a, t in b["arcs"]))
                for b in d["buckets"]
            ],
            d["path"],
            d["cost"],
        )

    def bucket_at(self, vertex: int, time: float) -> int:
        """The bucket a label at `vertex` with this time is in."""
        mine = [i for i, b in enumerate(self.buckets) if b.vertex == vertex]
        inside = [i for i in mine if self.buckets[i].lb <= time < self.buckets[i].ub]
        # A window's upper end belongs to its last bucket.
        return inside[0] if inside else max(mine, key=lambda i: self.buckets[i].ub)

    def labels(self) -> list[tuple[int, float]]:
        """The optimal path's labels, as (bucket, time)."""
        start = self.windows[self.source][0]
        out = [(self.bucket_at(self.source, start), start)]
        for a in self.path:
            arc = self.arcs[a]
            time = max(out[-1][1] + arc.time, self.windows[arc.head][0])
            out.append((self.bucket_at(arc.head, time), time))
        return out


def all_paths(
    g: Graph, vertex: int, time: float, cost: float, path: list[int]
) -> Iterator[tuple[float, list[int]]]:
    """Every feasible path from `vertex` to the sink, with its cost."""
    if vertex == g.sink:
        yield cost, path
        return
    for i, a in enumerate(g.arcs):
        if a.tail == vertex:
            arrival = max(time + a.time, g.windows[a.head][0])
            if arrival <= g.windows[a.head][1]:
                yield from all_paths(g, a.head, arrival, cost + a.cost, [*path, i])


def check(g: Graph) -> None:
    """What the figure claims, checked against the problem data alone."""

    def require(ok: bool, what: str) -> None:
        if not ok:
            raise SystemExit(f"bucket graph: {what}")

    for v, (lb, ub) in enumerate(g.windows):
        mine = sorted((b.lb, b.ub) for b in g.buckets if b.vertex == v)
        ends = [mine[0][0], *(u for _, u in mine)]
        require(
            ends == [lb, *(b for b, _ in mine[1:]), ub],
            f"vertex {v}'s buckets do not split its window",
        )
        require(
            all(u == min(b + g.step, ub) for b, u in mine),
            f"vertex {v}'s buckets are not {g.step:g} wide up to the window's end",
        )
    # The caption in index.md says so.
    require(g.step == 10, f"the buckets are at most {g.step:g} wide, not 10")
    for i, b in enumerate(g.buckets):
        want = []
        for a, arc in enumerate(g.arcs):
            arrival = max(b.lb + arc.time, g.windows[arc.head][0])
            if arc.tail == b.vertex and arrival <= g.windows[arc.head][1]:
                want.append((a, g.bucket_at(arc.head, arrival)))
        require(sorted(b.arcs) == want, f"bucket {i} has other arcs than its start reaches")
    cost, best = min(all_paths(g, g.source, g.windows[g.source][0], 0.0, []))
    require(best == g.path and cost == g.cost, f"the optimal path is {best}, at {cost}")
    labels = g.labels()
    for a, ((tail, _), (head, _)) in zip(g.path, itertools.pairwise(labels), strict=True):
        require((a, head) in g.buckets[tail].arcs, f"arc {a} of the path is not a bucket arc")


# The figure's geometry: a column per vertex, time running up.
COLUMN = 108.0
BUCKET_WIDTH = 40.0
UNIT = 4.0  # pixels per unit of time
LEFT, TOP, RIGHT, BOTTOM = 62.0, 14.0, 8.0, 34.0
GAP = 2.0
MIN_HEIGHT = 22.0  # the source's bucket, whose window is one point
FONT = 'font-family="Helvetica, Arial, sans-serif"'


@dataclass(frozen=True)
class Frame:
    """Where the marks of a graph go."""

    g: Graph
    left: float
    top: float

    @property
    def horizon(self) -> float:
        return max(ub for _, ub in self.g.windows)

    def column(self, v: int) -> float:
        return self.left + v * COLUMN

    def y(self, time: float) -> float:
        return self.top + (self.horizon - time) * UNIT

    def box(self, b: Bucket) -> tuple[float, float, float, float]:
        """x, y, width and height of a bucket."""
        height = max((b.ub - b.lb) * UNIT - 2 * GAP, MIN_HEIGHT)
        middle = self.y((b.lb + b.ub) / 2)
        return self.column(b.vertex), middle - height / 2, BUCKET_WIDTH, height

    def rect(self, b: Bucket, fill: str) -> str:
        x, y, w, h = self.box(b)
        return (
            f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="5" fill="{fill}"/>'
        )

    def arc(self, tail: Bucket, head: Bucket) -> str:
        """The curve from one bucket's right side to another's left side."""
        x0, y0, w, h0 = self.box(tail)
        x1, y1, _, h1 = self.box(head)
        x0 += w
        y0 += h0 / 2
        y1 += h1 / 2
        bend = (x1 - x0) / 2
        return (
            f"M{x0:.1f},{y0:.1f} C{x0 + bend:.1f},{y0:.1f} {x1 - bend:.1f},{y1:.1f} "
            f"{x1:.1f},{y1:.1f}"
        )


def svg(size: tuple[float, float], view: tuple[float, ...], title: str, body: list[str]) -> str:
    """A standalone SVG document with a transparent background."""
    box = " ".join(f"{x:.1f}" for x in view)
    return "\n".join(
        [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{size[0]:.0f}" '
            f'height="{size[1]:.0f}" viewBox="{box}" role="img">',
            f"<title>{title}</title>",
            *body,
            "</svg>",
            "",
        ]
    )


def figure_body(g: Graph, pal: Palette) -> tuple[list[str], float, float]:
    """The figure's marks, and its width and height."""
    frame = Frame(g, LEFT, TOP)
    width = frame.column(len(g.windows) - 1) + BUCKET_WIDTH + RIGHT
    height = frame.y(0) + BOTTOM
    labels = g.labels()
    on_path = {i: time for i, time in labels}
    used = {(b, a) for (b, _), a in zip(labels, g.path, strict=False)}
    body = []

    def text(x: float, y: float, s: str, fill: str, size: int, extra: str = "") -> None:
        body.append(
            f'<text x="{x:.1f}" y="{y:.1f}" {FONT} font-size="{size}" '
            f'text-anchor="middle" fill="{fill}"{extra}>{s}</text>'
        )

    for t in range(0, int(frame.horizon) + 1, 20):
        y = frame.y(t)
        body.append(
            f'<line x1="{LEFT - 14:.1f}" y1="{y:.1f}" x2="{width:.1f}" y2="{y:.1f}" '
            f'stroke="{pal.faded}" stroke-opacity="0.25"/>'
        )
        text(LEFT - 28, y + 4, str(t), pal.ink, 13)
    mid = frame.y(frame.horizon / 2)
    text(14, mid, "time", pal.ink, 13, f' transform="rotate(-90 14 {mid:.1f})"')

    body += [frame.rect(b, pal.bucket) for i, b in enumerate(g.buckets) if i not in on_path]
    plain = [
        frame.arc(b, g.buckets[to])
        for i, b in enumerate(g.buckets)
        for a, to in b.arcs
        if (i, a) not in used
    ]
    body.append(
        f'<path d="{" ".join(plain)}" fill="none" stroke="{pal.faded}" stroke-opacity="0.7"/>'
    )
    # The path last, over the arcs that pass behind its buckets.
    body.append(path_arcs(frame, pal.accent, 3.5))
    body += [frame.rect(g.buckets[i], pal.accent) for i in on_path]
    for i, time in on_path.items():
        x, y, w, h = frame.box(g.buckets[i])
        text(x + w / 2, y + h / 2 + 5, f"{time:g}", pal.on_accent, 14, ' font-weight="bold"')
    for v in range(len(g.windows)):
        name = {g.source: "s", g.sink: "t"}.get(v, str(v))
        text(frame.column(v) + BUCKET_WIDTH / 2, height - 8, name, pal.ink, 15)
    return body, width, height


def path_arcs(frame: Frame, color: str, width: float) -> str:
    """The optimal path's bucket arcs."""
    buckets = [frame.g.buckets[i] for i, _ in frame.g.labels()]
    d = " ".join(frame.arc(a, b) for a, b in itertools.pairwise(buckets))
    return f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{width:g}"/>'


def draw_figure(g: Graph, pal: Palette) -> str:
    body, width, height = figure_body(g, pal)
    return svg((width, height), (0, 0, width, height), "The bucket graph of a small SPPRC", body)


def draw_card(g: Graph, pal: Palette) -> str:
    """The figure centred on a CARD_SIZE white card, for link previews."""
    body, width, height = figure_body(g, pal)
    card_w, card_h = CARD_SIZE
    scale = min((card_w - 80) / width, (card_h - 60) / height)
    x, y = (card_w - width * scale) / 2, (card_h - height * scale) / 2
    body = [
        f'<rect width="{card_w}" height="{card_h}" fill="#ffffff"/>',
        f'<g transform="translate({x:.1f} {y:.1f}) scale({scale:.4f})">',
        *body,
        "</g>",
    ]
    return svg(CARD_SIZE, (0, 0, card_w, card_h), "bucket-graph-spprc", body)


def draw_logo(g: Graph, accent: str, bucket: str, size: float, icon: bool) -> str:
    """A stretch of the figure around the path: its buckets and bucket arcs.

    An `icon` is square, its stroke about 2 pixels wide at 16 pixels, so that
    the path still reads in a browser tab.
    """
    frame = Frame(g, LEFT, TOP)
    labels = [i for i, _ in g.labels()]
    stretch = labels[1:4]
    vertices = {g.buckets[i].vertex for i in stretch}
    shown = [i for i, b in enumerate(g.buckets) if b.vertex in vertices]
    boxes = [frame.box(g.buckets[i]) for i in shown]
    x0, x1 = min(b[0] for b in boxes), max(b[0] + b[2] for b in boxes)
    y0, y1 = min(b[1] for b in boxes), max(b[1] + b[3] for b in boxes)
    pad = 6.0
    w, h = x1 - x0 + 2 * pad, y1 - y0 + 2 * pad
    view = (x0 - pad, y0 - pad, w, h)
    if icon:
        side = max(w, h)
        view = (x0 - pad - (side - w) / 2, y0 - pad - (side - h) / 2, side, side)
    d = " ".join(frame.arc(g.buckets[a], g.buckets[b]) for a, b in itertools.pairwise(stretch))
    body = [
        *(frame.rect(g.buckets[i], accent if i in stretch else bucket) for i in shown),
        f'<path d="{d}" fill="none" stroke="{accent}" stroke-width="{36 if icon else 9}"/>',
    ]
    return svg((size, size * view[3] / view[2]), view, "bucket-graph-spprc", body)


def drawings(g: Graph) -> dict[str, str]:
    """Every SVG, by file name."""
    out = {}
    for mode, pal in (("light", LIGHT), ("dark", DARK)):
        out[f"bucket-graph-{mode}.svg"] = draw_figure(g, pal)
        out[f"logo-{mode}.svg"] = draw_logo(g, pal.accent, pal.bucket, 128.0, icon=False)
    out["favicon.svg"] = draw_logo(g, FAVICON_ACCENT, "#c4b5fd", 64.0, icon=True)
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description="Draw the docs site's bucket graph figure.")
    parser.add_argument("dump", type=Path, help="the dump program, build/docs_bucket_graph")
    parser.add_argument("--check", action="store_true", help="compare the SVGs, write nothing")
    args = parser.parse_args()

    run = subprocess.run([args.dump.resolve()], stdout=subprocess.PIPE, text=True, check=True)
    g = Graph.load(run.stdout)
    check(g)
    svgs = drawings(g)
    if args.check:
        stale = [n for n, s in svgs.items() if (HERE / n).read_text(encoding="utf-8") != s]
        if stale:
            sys.exit(f"not what make_bucket_graph.py draws: {', '.join(stale)}; run it again")
        return
    # The card first: if cairosvg fails, no new SVG is left beside an old card,
    # which --check does not see.
    subprocess.run(
        [*CAIROSVG, "-", "-o", str(HERE / "bucket-graph-card.png")],
        input=draw_card(g, LIGHT),
        text=True,
        check=True,
    )
    for name, s in svgs.items():
        (HERE / name).write_text(s, encoding="utf-8")
    n_arcs = sum(len(b.arcs) for b in g.buckets)
    print(
        f"{len(g.buckets)} buckets, {n_arcs} bucket arcs; "
        f"path {[g.source, *(g.arcs[a].head for a in g.path)]}, cost {g.cost:g}"
    )


if __name__ == "__main__":
    main()

"""Draw the link cards: the images a link to the docs site or the repository shows.

Run it from the repository root, after make_bucket_graph.py, whose committed
figure it reads:

    python3 docs/figures/make_card.py

It writes, next to itself, `bucket-graph-card.png` (1200×627, LinkedIn's 1.91:1:
conf.py's Open Graph image, for links to the docs site) and `github-card.png`
(1280×640: the repository's social preview, which GitHub takes only as an
upload in the repository's settings). Each card is the name, a line about the
project and the two links on a panel in the site's accent colour, beside the
landing page's figure without its text (axis values, labels, bucket values),
which would not read at the size of a link preview. The docs card lists the
docs link first, the GitHub card the repository. The text is set in Inter,
which must be installed where fontconfig's `fc-match` finds it, and the PNGs
come from cairosvg, which `uvx` fetches and which needs the cairo library
(`brew install cairo` on macOS).
The docs build uses the committed files and never runs this script.
"""

import re
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
CAIROSVG = ["uvx", "--from", "cairosvg==2.9.1", "cairosvg"]
# cairosvg picks a face by family and only knows normal and bold, so the
# medium and semibold weights are named as the families fontconfig lists.
FONT = "Inter"
FONT_MEDIUM = "Inter Medium"
FONT_SEMIBOLD = "Inter SemiBold"

# The name breaks after a hyphen, onto two lines.
NAME = "bucket-\ngraph-spprc"
REPO = "bucket-graph-spprc"
BLURB = ("Bucket graph labeling for the", "shortest path problem with", "resource constraints")
# conf.py's ACCENT_LIGHT for the panel, and a pale tint of it for the icons.
ACCENT = "#6d28d9"
TINT = "#ede9fe"
FIGURE = HERE / "bucket-graph-light.svg"
# The part of the figure to show, in its own coordinates: the plot, without
# the margins the dropped axis labels leave.
FIGURE_VIEW = "42 7 722 424"

# Type sizes, set by eye so that the longest line fills the panel's width.
NAME_SIZE = 85
BLURB_SIZE = 27
LINK_SIZE = 24

# The canvas is 1280 wide; the docs card's is exactly as tall as 1200×627's
# shape needs (668.8), so that scaling it to 1200×627 on output fills every
# pixel.
WIDTH = 1280
DOCS_SIZE = (1200, 627)
GITHUB_SIZE = (1280, 640)
PANEL = 640
PAD = 72

# An icon is its viewBox side and path; a link is an icon and its label.
Icon = tuple[int, str]
Link = tuple[Icon, str]
# GitHub's Octicons, mark-github-16 and book-24.
GITHUB_ICON: Icon = (
    16,
    "M8 0c4.42 0 8 3.58 8 8a8.01 8.01 0 0 1-5.45 7.59c-.4.08-.55-.17-.55-.38 0-.27.01-1.13"
    ".01-2.2 0-.75-.25-1.23-.54-1.48 1.78-.2 3.65-.88 3.65-3.95 0-.88-.31-1.59-.82-2.15.08-.2"
    ".36-1.02-.08-2.12 0 0-.67-.22-2.2.82-.64-.18-1.32-.27-2-.27s-1.36.09-2 .27c-1.53-1.03-2.2"
    "-.82-2.2-.82-.44 1.1-.16 1.92-.08 2.12-.51.56-.82 1.28-.82 2.15 0 3.06 1.86 3.75 3.64 3.95"
    "-.23.2-.44.55-.51 1.07-.46.21-1.61.55-2.33-.66-.15-.24-.6-.83-1.23-.82-.67.01-.27.38.01.53"
    ".34.19.73.9.82 1.13.16.45.68 1.31 2.69.94 0 .67.01 1.3.01 1.49 0 .21-.15.45-.55.38A7.995"
    " 7.995 0 0 1 0 8c0-4.42 3.58-8 8-8",
)
DOCS_ICON: Icon = (
    24,
    "M0 3.75A.75.75 0 0 1 .75 3h7.497c1.566 0 2.945.8 3.751 2.014A4.5 4.5 0 0 1 15.75 3h7.5a.75"
    ".75 0 0 1 .75.75v15.063a.75.75 0 0 1-.755.75l-7.682-.052a3 3 0 0 0-2.142.878l-.89.891a.75"
    ".75 0 0 1-1.061 0l-.902-.901a3 3 0 0 0-2.121-.879H.75a.75.75 0 0 1-.75-.75Zm12.75 15.232a4.5"
    " 4.5 0 0 1 2.823-.971l6.927.047V4.5h-6.75a3 3 0 0 0-3 3ZM11.247 7.497a3 3 0 0 0-3-2.997H1.5"
    "V18h6.947c1.018 0 2.006.346 2.803.98Z",
)
GITHUB: Link = (GITHUB_ICON, f"spoorendonk/{REPO}")
DOCS: Link = (DOCS_ICON, f"spoorendonk.dk/{REPO}")


def figure_body() -> str:
    """The figure's marks, without its root element, title and text."""
    svg = FIGURE.read_text()
    svg = re.sub(r"<title>.*?</title>", "", svg, flags=re.S)
    svg = re.sub(r"<text[^>]*>[^<]*</text>", "", svg)
    return re.sub(r"</?svg[^>]*>", "", svg)


def card(height: float, links: list[Link]) -> str:
    """The card as SVG on a WIDTH × height canvas, its text block centred."""
    names = NAME.split("\n")
    name_lead, blurb_lead, link_lead = NAME_SIZE * 0.98, BLURB_SIZE * 1.33, 56
    # Baseline steps: name to blurb, blurb to links. The block runs from the
    # name's cap height to the last link's baseline.
    to_blurb, to_links = 36 + BLURB_SIZE, 76
    block = (
        NAME_SIZE * 0.76
        + (len(names) - 1) * name_lead
        + to_blurb
        + (len(BLURB) - 1) * blurb_lead
        + to_links
        + (len(links) - 1) * link_lead
    )
    y = (height - block) / 2 + NAME_SIZE * 0.76
    white = 'fill="#ffffff"'
    out = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{WIDTH}" height="{height:g}" '
        # The canvas has the output's exact shape, so "none" stretches nothing;
        # cairosvg carries it into nested <svg>s, so those set their own.
        f'viewBox="0 0 {WIDTH} {height:g}" preserveAspectRatio="none">',
        f'<rect width="{WIDTH}" height="{height:g}" fill="#ffffff"/>',
        f'<rect width="{PANEL}" height="{height:g}" fill="{ACCENT}"/>',
    ]
    for i, line in enumerate(names):
        out.append(
            f'<text x="{PAD - NAME_SIZE / 25:.1f}" y="{y + i * name_lead:.1f}" {white} '
            f'font-family="{FONT}" font-weight="700" font-size="{NAME_SIZE}" '
            f'letter-spacing="{-NAME_SIZE / 37.5:.2f}">{line}</text>'
        )
    y += (len(names) - 1) * name_lead + to_blurb
    for i, line in enumerate(BLURB):
        out.append(
            f'<text x="{PAD}" y="{y + i * blurb_lead:.1f}" {white} font-family="{FONT_MEDIUM}" '
            f'font-size="{BLURB_SIZE}">{line}</text>'
        )
    y += (len(BLURB) - 1) * blurb_lead + to_links
    for i, ((side, path), label) in enumerate(links):
        row = y + i * link_lead
        out.append(
            f'<svg x="{PAD}" y="{row - 25:.1f}" width="32" height="32" '
            f'viewBox="0 0 {side} {side}" preserveAspectRatio="xMidYMid meet">'
            f'<path d="{path}" fill="{TINT}"/></svg>'
        )
        out.append(
            f'<text x="{PAD + 48}" y="{row:.1f}" {white} font-family="{FONT_SEMIBOLD}" '
            f'font-size="{LINK_SIZE}">{label}</text>'
        )
    out.append(
        f'<svg x="{PANEL + 40}" y="40" width="{WIDTH - PANEL - 80}" height="{height - 80:g}" '
        f'viewBox="{FIGURE_VIEW}" preserveAspectRatio="xMidYMid meet">{figure_body()}</svg>'
    )
    out.append("</svg>")
    return "\n".join(out)


def render(svg: str, path: Path, size: tuple[int, int]) -> None:
    width, height = size
    args = ["-", "-o", str(path), "--output-width", str(width), "--output-height", str(height)]
    subprocess.run([*CAIROSVG, *args], input=svg.encode(), check=True)


def main() -> None:
    # Without Inter, fontconfig substitutes another face and the type no
    # longer fits the panel; stop rather than write that.
    if not shutil.which("fc-match"):
        sys.exit("make_card.py: needs fontconfig's fc-match, to check that Inter is installed.")
    for family in (FONT, FONT_MEDIUM, FONT_SEMIBOLD):
        found = subprocess.run(
            ["fc-match", "-f", "%{family}", family], capture_output=True, text=True
        ).stdout
        if family not in found:
            sys.exit(f"make_card.py: the {family} font is not installed (fc-match '{family}').")
    docs_height = WIDTH * DOCS_SIZE[1] / DOCS_SIZE[0]
    render(card(docs_height, [DOCS, GITHUB]), HERE / "bucket-graph-card.png", DOCS_SIZE)
    render(card(GITHUB_SIZE[1], [GITHUB, DOCS]), HERE / "github-card.png", GITHUB_SIZE)


if __name__ == "__main__":
    main()

"""Render the historical floor-contact regression from two engine builds.

Requires a C++20 compiler, Pillow, and a full clone or an exported baseline.
Run from any directory with `python3 path/to/demo/render_floor_contact.py`.
"""

import argparse
from dataclasses import dataclass
import math
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

from PIL import Image, ImageDraw, ImageFont


HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
DEMO_REVISION = "2edf1bcdd0bcfb46d62e9f7479e760202e07ef4d"
WALL_PASS = """    solve_contacts();

    for (auto& body : bodies_) {
        stats.wall_contacts += resolve_walls(body, arena_);
    }
"""

BACKGROUND = "#0d1420"
PANEL = "#182337"
FLOOR = "#263958"
BORDER = "#344861"
TEXT = "#f5f8fc"
MUTED = "#adbed3"
CORAL = "#ff9685"
MINT = "#70ecc7"
UPPER = "#507ac1"
LOWER = "#73bed7"
WIDTH, HEIGHT = 900, 475
SCALE = 2


@dataclass(frozen=True)
class Observed:
    floor: float
    lower_center: float
    lower_radius: float
    upper_center: float
    upper_radius: float

    @property
    def floor_penetration(self) -> float:
        return max(0.0, self.floor - (self.lower_center - self.lower_radius))

    @property
    def pair_overlap(self) -> float:
        return max(0.0, self.lower_radius + self.upper_radius - (self.upper_center - self.lower_center))


def measure(engine_source: Path, binary: Path) -> tuple[Observed, Observed]:
    compiler = shlex.split(os.environ.get("CXX", "c++"))
    subprocess.run(
        [*compiler, "-std=c++20", "-O2", "-ffp-contract=off", "-Wall", "-Wextra", "-Wpedantic",
         "-Werror", "-I", engine_source.parent, HERE / "floor_contact.cpp", engine_source,
         "-o", binary],
        check=True,
    )
    first, last = subprocess.check_output([binary], text=True).splitlines()
    return Observed(*map(float, first.split())), Observed(*map(float, last.split()))


def historical_file(path: str, baseline_tree: Path | None) -> str:
    if baseline_tree is not None:
        return (baseline_tree / path).read_text(encoding="utf-8")

    result = subprocess.run(
        ["git", "-C", ROOT, "show", f"{DEMO_REVISION}:{path}"],
        capture_output=True,
        text=True,
    )
    if result.returncode != 0:
        raise RuntimeError("The historical demo revision requires a full clone or --baseline-tree")
    return result.stdout


def sample_regression(
    baseline_tree: Path | None,
) -> tuple[tuple[Observed, Observed], tuple[Observed, Observed]]:
    source = historical_file("src/physics.cpp", baseline_tree)
    if source.count(WALL_PASS) != 1:
        raise RuntimeError("Expected one post-contact wall pass; review the comparison before rendering")

    with tempfile.TemporaryDirectory(prefix="floor-contact-") as scratch:
        folder = Path(scratch)
        (folder / "physics.hpp").write_text(
            historical_file("include/physics.hpp", baseline_tree), encoding="utf-8"
        )
        engine = folder / "physics.cpp"
        engine.write_text(source, encoding="utf-8")
        previous = folder / "physics_without_final_wall.cpp"
        previous.write_text(source.replace(WALL_PASS, "    solve_contacts();\n"), encoding="utf-8")
        unfixed = measure(previous, folder / "before")
        fixed = measure(engine, folder / "after")

    if (unfixed[0] != fixed[0]
            or not math.isclose(unfixed[1].floor_penetration, 0.119996, abs_tol=1e-9)
            or fixed[1].floor_penetration != 0
            or not math.isclose(fixed[1].pair_overlap, 0.180004, abs_tol=1e-9)):
        raise RuntimeError("Observed measurements do not reproduce the floor-contact regression")
    return unfixed, fixed


def render(before: Observed, after: Observed, tick: int) -> Image.Image:
    frame = Image.new("RGB", (WIDTH * SCALE, HEIGHT * SCALE), BACKGROUND)
    draw = ImageDraw.Draw(frame)

    def scaled(*coordinates: float) -> tuple[int, ...]:
        return tuple(round(coordinate * SCALE) for coordinate in coordinates)

    def label(x: int, y: int, value: str, size: int, color: str = TEXT, *, bold: bool = False) -> None:
        font = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
        try:
            face = ImageFont.truetype(font, size * SCALE)
        except OSError:
            face = ImageFont.load_default(size=size * SCALE)
        draw.text(scaled(x, y), value, font=face, fill=color, anchor="lt")

    label(32, 23, "Floor contact regression", 30, bold=True)
    stage = "Tick 0: both builds start in the same state" if tick == 0 else "Tick 1: 8.33 ms simulated"
    label(33, 63, stage, 19, MUTED)

    for x, name, sample, accent in ((30, "Before fix", before, CORAL), (462, "After fix", after, MINT)):
        draw.rounded_rectangle(scaled(x, 100, x + 406, 410), radius=14 * SCALE, fill=PANEL,
                               outline=BORDER, width=SCALE)
        label(x + 19, 117, name, 23, accent, bold=True)
        floor_y = 335
        draw.rectangle(scaled(x + 18, floor_y, x + 388, floor_y + 21), fill=FLOOR)
        draw.line(scaled(x + 18, floor_y, x + 388, floor_y), fill=MUTED, width=SCALE)
        label(x + 253, floor_y + 4, f"Floor at {sample.floor:g} m", 14, MUTED)

        center_x = x + 192
        pixels_per_meter = 105
        for world_y, radius, fill in ((sample.upper_center, sample.upper_radius, UPPER),
                                      (sample.lower_center, sample.lower_radius, LOWER)):
            center_y = floor_y - (world_y - sample.floor) * pixels_per_meter
            disk_radius = radius * pixels_per_meter
            draw.ellipse(scaled(center_x - disk_radius, center_y - disk_radius,
                                center_x + disk_radius, center_y + disk_radius),
                         fill=fill, outline=TEXT, width=SCALE)

        result = "Lower disk starts on the floor" if tick == 0 else (
            f"{sample.floor_penetration:.3f} m through floor"
        )
        label(x + 19, 373, result, 19, MUTED if tick == 0 else accent, bold=tick != 0)

    footer = ("The disks overlap before the solver runs." if tick == 0 else
              f"The wall pass keeps the disk inside. Pair overlap remains {after.pair_overlap:.3f} m.")
    label(33, 439, footer, 18, MUTED)
    return frame.resize((WIDTH, HEIGHT), Image.Resampling.LANCZOS)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--baseline-tree", type=Path,
        help=f"use an exported source tree from revision {DEMO_REVISION}",
    )
    args = parser.parse_args()
    before, after = sample_regression(args.baseline_tree)
    initial, final = (render(before[tick], after[tick], tick) for tick in range(2))
    output = HERE / "floor-contact.gif"
    initial.save(output, save_all=True, append_images=[final], duration=[1600, 3700], loop=0)
    print(f"Before: {before[1].floor_penetration:.6f} m through floor.")
    print(f"After: {after[1].floor_penetration:.6f} m through floor, "
          f"{after[1].pair_overlap:.6f} m residual pair overlap.")
    print(f"Saved {output.name} ({output.stat().st_size:,} bytes).")


if __name__ == "__main__":
    main()

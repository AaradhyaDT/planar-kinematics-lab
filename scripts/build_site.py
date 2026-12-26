"""Build the static GitHub Pages portal bundle for Autonomous Sumo."""

from __future__ import annotations

import argparse
import shutil
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
SITE_SRC = REPO_ROOT / "site"
SIM_SRC = REPO_ROOT / "sim" / "akhada-sim.html"
CAD_DIR = REPO_ROOT / "cad"
BRAND_DIR = REPO_ROOT / "docs" / "assets" / "brand"
DEFAULT_OUT = REPO_ROOT / "dist" / "site"

FORBIDDEN_CDN_TOKENS = (
    "https://fonts.googleapis.com",
    "http://fonts.googleapis.com",
    "<script src=",
    '<link rel="stylesheet" href="http',
    '<img src="http',
    "@import url(http",
    "@import url('http",
    '@import url("http',
)


def validate_zero_cdn(html_path: Path) -> None:
    """Assert that a built HTML file loads zero external CDN scripts, styles, or images."""
    content = html_path.read_text(encoding="utf-8")
    lower = content.lower()
    for token in FORBIDDEN_CDN_TOKENS:
        if token in lower:
            raise ValueError(
                f"Forbidden external CDN reference {token!r} found in {html_path}"
            )


def build_site(output_dir: Path | None = None) -> Path:
    """Copy only the public portal, 3D CAD viewer, PETG STLs, 2D simulator, and brand SVGs."""
    target = (output_dir or DEFAULT_OUT).resolve()
    if target.exists():
        shutil.rmtree(target)
    target.mkdir(parents=True, exist_ok=True)

    index_src = SITE_SRC / "index.html"
    if not index_src.is_file():
        raise FileNotFoundError(f"Required portal page missing: {index_src}")
    shutil.copy2(index_src, target / "index.html")

    cad_viewer_src = SITE_SRC / "cad-viewer.html"
    if not cad_viewer_src.is_file():
        raise FileNotFoundError(f"Required 3D CAD viewer missing: {cad_viewer_src}")
    shutil.copy2(cad_viewer_src, target / "cad-viewer.html")

    og_src = SITE_SRC / "og-card.png"
    if not og_src.is_file():
        raise FileNotFoundError(f"Required Open Graph card missing: {og_src}")
    shutil.copy2(og_src, target / "og-card.png")

    if not SIM_SRC.is_file():
        raise FileNotFoundError(f"Simulator HTML missing: {SIM_SRC}")
    sim_out = target / "sim"
    sim_out.mkdir(parents=True, exist_ok=True)
    shutil.copy2(SIM_SRC, sim_out / "akhada-sim.html")

    stl_files = sorted(CAD_DIR.glob("petg_*.stl"))
    if not stl_files:
        raise FileNotFoundError(f"No PETG STL files found in: {CAD_DIR}")
    cad_out = target / "cad"
    cad_out.mkdir(parents=True, exist_ok=True)
    for stl_file in stl_files:
        shutil.copy2(stl_file, cad_out / stl_file.name)

    if BRAND_DIR.is_dir():
        svg_files = sorted(BRAND_DIR.glob("*.svg"))
        if svg_files:
            brand_out = target / "assets" / "brand"
            brand_out.mkdir(parents=True, exist_ok=True)
            for svg_file in svg_files:
                shutil.copy2(svg_file, brand_out / svg_file.name)

    # Disable Jekyll processing on GitHub Pages.
    (target / ".nojekyll").write_text("", encoding="utf-8")

    validate_zero_cdn(target / "index.html")
    validate_zero_cdn(target / "cad-viewer.html")
    validate_zero_cdn(sim_out / "akhada-sim.html")
    return target


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Build Autonomous Sumo static GitHub Pages bundle."
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=DEFAULT_OUT,
        help="Destination directory for built static site (default: dist/site).",
    )
    args = parser.parse_args(argv)
    out = build_site(args.output)
    print(f"Built Autonomous Sumo web portal at: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

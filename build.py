#!/usr/bin/env python3
"""Assemble src/ into a single self-contained build/index.html."""
from pathlib import Path

root = Path(__file__).parent
css = (root / 'src/app.css').read_text()
body = (root / 'src/body.html').read_text()
engine = (root / 'src/engine.js').read_text()
app = (root / 'src/app.js').read_text()

for name, txt in [('engine', engine), ('app', app)]:
    assert '</script' not in txt.lower(), name
assert '</style' not in css.lower()

search = ("An interactive pathfinding lab for 2D and 3D mazes. Generate mazes with eleven classic algorithms "
          "(recursive backtracker, Prim, Kruskal, Wilson, recursive division and more), then watch 23 search "
          "algorithms such as A*, Dijkstra, jump point search, Theta* and D* Lite explore them step by step. "
          "Styled like an orienteering map with a magenta course, with a race-all comparison and a replanning robot.")
assert len(search) < 600

html = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<title>Path Finding App</title>
<meta name="claude:search" content="{search}">
<link rel="preconnect" href="https://fonts.googleapis.com">
<link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Overpass:wght@400;600;700;800&display=swap">
<style>
{css}</style>
</head>
<body>
{body}
<script>
{engine}</script>
<script>
{app}</script>
</body>
</html>
"""
out = root / 'index.html'
out.write_text(html)
print(out, len(html.encode()), 'bytes', html.count('\n'), 'lines')

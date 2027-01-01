"""Turn the drawing of a pad, an SVG or PNG file, into a picture.

The simulator paints it on the pad and a detector can look for it, both from the same file. Drawings
lie in drawings/ beside the scenarios. SVG files are drawn by rsvg-convert, from librsvg.
"""

import os
import subprocess
from pathlib import Path
from xml.etree import ElementTree

SUFFIXES = ('.svg', '.png')
# How far the shape of a drawing may be from its stated size. More means that one of the two is wrong.
SHAPE_TOLERANCE = 0.01


def find(name, root=None):
    """Return the file of a drawing. It is found as arenas are: beside the scenarios in use."""
    if not isinstance(name, str) or Path(name).name != name or Path(name).suffix.lower() not in SUFFIXES:
        raise ValueError(f'{name!r} is not the name of a .svg or .png file, such as pad.svg')
    if root is None:
        search = os.environ.get('REFERENCE_SCENARIO_PATH', '')
        roots = [Path(item) for item in search.split(os.pathsep) if item]
        roots = roots or [Path(__file__).resolve().parents[1] / 'scenarios']
    else:
        roots = [Path(root)]
    found = list(dict.fromkeys(path.resolve() for folder in roots if (path := folder / 'drawings' / name).is_file()))
    if len(found) != 1:
        where = ' and '.join(map(str, found)) if found else ', '.join(str(folder / 'drawings') for folder in roots)
        raise ValueError(f'{"two drawings named" if found else "no drawing"} {name}: {where}')
    return found[0]


def picture(path, size_m, pixels_per_m):
    """Draw a file as a BGR picture of its real size. What is transparent becomes white."""
    width, height = (max(1, round(side * pixels_per_m)) for side in size_m)
    draw = _svg if Path(path).suffix.lower() == '.svg' else _png
    return draw(Path(path), width, height)


def _shape_error(path, shape, width, height):
    return ValueError(
        f'{path.name}: the drawing is {shape[0] / shape[1]:.3f} times as wide as high, '
        f'but its stated size is {width / height:.3f} times'
    )


def _png(path, width, height):
    import cv2
    import numpy as np

    image = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    if image is None:
        raise ValueError(f'{path.name}: not a readable picture')
    if image.dtype != np.uint8:
        image = (image / 257).astype(np.uint8)
    if image.ndim == 2:
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    elif image.shape[2] == 4:
        alpha = image[:, :, 3:] / 255.0
        image = (image[:, :, :3] * alpha + 255.0 * (1.0 - alpha)).round().astype(np.uint8)
    rows, columns = image.shape[:2]
    if abs(columns * height / (rows * width) - 1) > SHAPE_TOLERANCE:
        raise _shape_error(path, (columns, rows), width, height)
    return cv2.resize(image, (width, height), interpolation=cv2.INTER_AREA)


def _svg(path, width, height):
    import cv2
    import numpy as np

    try:
        root = ElementTree.parse(path).getroot()
    except ElementTree.ParseError as error:
        raise ValueError(f'{path.name}: not a readable SVG file') from error
    try:
        _, _, across, down = (float(part) for part in root.get('viewBox', '').replace(',', ' ').split())
    except ValueError:
        across = down = 0.0
    # Without a viewBox a drawing cannot be drawn larger or smaller.
    if not across > 0 or not down > 0:
        raise ValueError(f'{path.name}: the <svg> element needs a viewBox')
    if abs(across * height / (down * width) - 1) > SHAPE_TOLERANCE:
        raise _shape_error(path, (across, down), width, height)
    # Its stated width and height give way to the wanted size: the viewBox alone says what the drawing shows.
    root.set('width', str(width))
    root.set('height', str(height))
    command = ['rsvg-convert', '-b', 'white']
    drawn = subprocess.run(command, input=ElementTree.tostring(root), capture_output=True, check=False)
    if drawn.returncode:
        raise ValueError(f'{path.name}: cannot draw the SVG file')
    return cv2.imdecode(np.frombuffer(drawn.stdout, np.uint8), cv2.IMREAD_COLOR)

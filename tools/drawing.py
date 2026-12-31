"""Turn the drawing of a pad, an SVG or PNG file, into a picture.

The simulator paints it on the pad and a detector can look for it, both from the same file. Drawings
lie in drawings/ beside the scenarios. SVG files are drawn by the librsvg that the images already have.
"""

import ctypes
import os
from pathlib import Path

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


class _Rectangle(ctypes.Structure):
    _fields_ = tuple((name, ctypes.c_double) for name in ('x', 'y', 'width', 'height'))


def _library(name, functions):
    library = ctypes.CDLL(name)
    for function, result, *arguments in functions:
        getattr(library, function).restype = result
        getattr(library, function).argtypes = arguments
    return library


def _svg(path, width, height):
    import numpy as np

    pointer, integer = ctypes.c_void_p, ctypes.c_int
    area = ctypes.POINTER(_Rectangle)
    rsvg = _library(
        'librsvg-2.so.2',
        [
            ('rsvg_handle_new_from_file', pointer, ctypes.c_char_p, pointer),
            ('rsvg_handle_get_intrinsic_dimensions', None, *([pointer] * 7)),
            ('rsvg_handle_render_document', integer, pointer, pointer, area, pointer),
        ],
    )
    cairo = _library(
        'libcairo.so.2',
        [
            ('cairo_image_surface_create', pointer, integer, integer, integer),
            ('cairo_create', pointer, pointer),
            ('cairo_surface_flush', None, pointer),
            ('cairo_image_surface_get_data', pointer, pointer),
            ('cairo_destroy', None, pointer),
            ('cairo_surface_destroy', None, pointer),
        ],
    )
    gobject = _library('libgobject-2.0.so.0', [('g_object_unref', None, pointer)])
    handle = rsvg.rsvg_handle_new_from_file(os.fsencode(path), None)
    if not handle:
        raise ValueError(f'{path.name}: not a readable SVG file')
    surface = cairo.cairo_image_surface_create(0, width, height)  # 0 is ARGB32: B, G, R, A in memory.
    context = cairo.cairo_create(surface)
    try:
        has_viewbox, box = integer(), _Rectangle()
        rsvg.rsvg_handle_get_intrinsic_dimensions(
            handle, None, None, None, None, ctypes.byref(has_viewbox), ctypes.byref(box)
        )
        # Without a viewBox a drawing cannot be drawn larger or smaller.
        if not has_viewbox or not box.width > 0 or not box.height > 0:
            raise ValueError(f'{path.name}: the <svg> element needs a viewBox')
        if abs(box.width * height / (box.height * width) - 1) > SHAPE_TOLERANCE:
            raise _shape_error(path, (box.width, box.height), width, height)
        view = _Rectangle(0, 0, width, height)
        if not rsvg.rsvg_handle_render_document(handle, context, view, None):
            raise ValueError(f'{path.name}: cannot draw the SVG file')
        cairo.cairo_surface_flush(surface)
        data = ctypes.string_at(cairo.cairo_image_surface_get_data(surface), width * height * 4)
    finally:
        cairo.cairo_destroy(context)
        cairo.cairo_surface_destroy(surface)
        gobject.g_object_unref(handle)
    pixels = np.frombuffer(data, np.uint8).reshape(height, width, 4)
    # The colours are already multiplied by their opacity, so adding the missing white is all that is left.
    return pixels[:, :, :3] + (255 - pixels[:, :, 3:])

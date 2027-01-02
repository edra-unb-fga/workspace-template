"""Drawings of pads: where the files are found and how they become pictures."""

import cv2
import numpy as np
import pytest

import drawing

# Twice as wide as high: black on the left half, nothing on the right.
SVG = (
    '<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="20mm" viewBox="0 0 20 10">'
    '<rect width="10" height="10"/></svg>'
)


def _file(tmp_path, name='pad.svg', text=SVG):
    (tmp_path / 'drawings').mkdir(exist_ok=True)
    path = tmp_path / 'drawings' / name
    path.write_text(text)
    return path


def test_the_picture_has_the_stated_size_and_white_where_nothing_is_drawn(tmp_path):
    picture = drawing.picture(_file(tmp_path), (1.0, 0.5), 100)
    assert picture.shape == (50, 100, 3)
    assert (picture[:, :49] == 0).all() and (picture[:, 51:] == 255).all()


def test_colours_and_sides_of_an_svg_are_those_of_the_file(tmp_path):
    text = SVG.replace('<rect width="10" height="10"/>', '<rect width="5" height="5" fill="#C8372D"/>')
    text = text.replace('height="20mm"', 'height="40mm"')  # Not the shape of the viewBox: the viewBox counts.
    picture = drawing.picture(_file(tmp_path, text=text), (2.0, 1.0), 10)
    assert picture[1, 1].tolist() == [45, 55, 200]  # B, G, R
    assert picture[1, -2].tolist() == picture[-2, 1].tolist() == [255, 255, 255]  # Upright and not mirrored.


def test_a_png_is_resized_and_its_transparency_becomes_white(tmp_path):
    path = _file(tmp_path).with_suffix('.png')
    image = np.zeros((10, 20, 4), np.uint8)
    image[:, :10, 3] = 255
    cv2.imwrite(str(path), image)
    picture = drawing.picture(path, (1.0, 0.5), 40)
    assert picture.shape == (20, 40, 3)
    assert (picture[:, :19] == 0).all() and (picture[:, 21:] == 255).all()


@pytest.mark.parametrize('suffix', ['.svg', '.png'])
def test_a_drawing_of_another_shape_than_stated_is_refused(tmp_path, suffix):
    path = _file(tmp_path).with_suffix(suffix)
    if suffix == '.png':
        cv2.imwrite(str(path), np.zeros((10, 20), np.uint8))
    with pytest.raises(ValueError, match=r'2\.000 times as wide as high, but its stated size is 1\.000 times'):
        drawing.picture(path, (1.0, 1.0), 100)


@pytest.mark.parametrize(
    'text,message',
    [
        ('<svg xmlns="http://www.w3.org/2000/svg" width="2cm" height="1cm"/>', 'needs a viewBox'),
        ('no drawing', 'not a readable SVG file'),
    ],
)
def test_an_svg_that_cannot_be_drawn_at_any_size_is_refused(tmp_path, text, message):
    with pytest.raises(ValueError, match=message):
        drawing.picture(_file(tmp_path, text=text), (2.0, 1.0), 100)


def test_drawings_are_found_beside_the_scenarios_of_every_workspace(tmp_path, monkeypatch):
    mine = _file(tmp_path, name='mine.svg')
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', f'{tmp_path}/platform:{tmp_path}')
    assert drawing.find('mine.svg') == mine.resolve()
    (tmp_path / 'platform/drawings').mkdir(parents=True)
    (tmp_path / 'platform/drawings/mine.svg').write_text(SVG)
    with pytest.raises(ValueError, match=r'two drawings named mine\.svg'):
        drawing.find('mine.svg')


def test_without_a_workspace_the_platforms_drawings_are_found(monkeypatch):
    monkeypatch.delenv('REFERENCE_SCENARIO_PATH', raising=False)
    for name, size in (('ref_pad_base.svg', (1.5, 1.0)), ('ref_pad_target.svg', (1.0, 1.0))):
        assert drawing.picture(drawing.find(name), size, 100).shape == (100, round(size[0] * 100), 3)


@pytest.mark.parametrize('name', ['../pad.svg', 'pad.pdf', 'pad', None])
def test_only_a_file_name_of_a_known_kind_names_a_drawing(tmp_path, name):
    with pytest.raises(ValueError, match=r'is not the name of a \.svg or \.png file'):
        drawing.find(name, tmp_path)

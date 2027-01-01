"""Makes the tiny ONNX files of test_box_node.py: constant boxes as a LibreYOLO26 model gives them, and the same
in a model that wants float16 pictures, which box_node does not give.

Needs the `onnx` package, which the images do not have: `pip install onnx`, then run this file.

The boxes are meant for a camera picture of 640x360 and a model input of 320x320. Below they are written in
picture pixels and moved into the model's input as the picture is placed there.
"""

from pathlib import Path

import numpy as np
from onnx import TensorProto, checker, helper, numpy_helper, save

NAMES = '{"0": "ref_pad_target", "1": "ref_pad_base"}'
# (left, top, right, bottom) in the picture, score of class 0, score of class 1
BOXES = [
    ((100, 50, 200, 150), 0.9, 0.0),
    ((102, 50, 202, 150), 0.8, 0.0),  # The same object again.
    ((-20, 300, 80, 400), 0.0, 0.7),  # Sticks out of the picture.
    ((300, 100, 400, 200), 0.3, 0.3),  # Too unsure.
    ((20, -120, 100, -20), 0.95, 0.0),  # Only in the grey around the picture.
    ((500, -100, 600, 60), 0.0, 0.85),  # Alike after the cut at the border, not before it.
    ((500, 0, 600, 60), 0.0, 0.75),
]


def make(name, number=TensorProto.FLOAT):
    # Scale 0.5, so 180 of the input's 320 rows are picture, from row 70 on.
    canvas = np.float32([box for box, *_ in BOXES]) * 0.5 + np.float32([0, 70, 0, 70])
    scores = np.float32([scores for _, *scores in BOXES])
    outputs = {'boxes': canvas[None], 'scores': scores[None]}
    graph = helper.make_graph(
        [
            helper.make_node('Constant', [], [name], value=numpy_helper.from_array(value))
            for name, value in outputs.items()
        ],
        f'tiny_{name}',
        [helper.make_tensor_value_info('images', number, [1, 3, 320, 320])],
        [helper.make_tensor_value_info(name, TensorProto.FLOAT, value.shape) for name, value in outputs.items()],
    )
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid('', 13)])
    model.ir_version = 7
    helper.set_model_props(model, {'model_family': 'libreyolo26', 'names': NAMES, 'task': 'detect'})
    checker.check_model(model)
    save(model, Path(__file__).with_name(f'tiny_{name}.onnx'))


if __name__ == '__main__':
    make('libreyolo26')
    make('fp16', number=TensorProto.FLOAT16)

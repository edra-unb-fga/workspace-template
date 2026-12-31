"""Makes the tiny ONNX files of test_box_node.py: constant boxes in the two output forms of a detector, and one
that wants float16 pictures, which box_node does not give.

Needs the `onnx` package, which the images do not have: `pip install onnx`, then run this file.

The boxes are meant for a camera picture of 640x360 and a model input of 320x320. Below they are written in
picture pixels and moved into the model's input as the family places the picture there.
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


def make(family, top, name=None, number=TensorProto.FLOAT):
    """`top` is how far down the input the picture begins: scale 0.5, so 180 of 320 rows are picture."""
    canvas = np.float32([box for box, *_ in BOXES]) * 0.5 + np.float32([0, top, 0, top])
    scores = np.float32([scores for _, *scores in BOXES])
    metadata = {'model_family': family, 'names': NAMES, 'task': 'detect'}
    if family == 'libreyolo26':
        outputs = {'boxes': canvas[None], 'scores': scores[None]}
    else:
        outputs = {'output': np.concatenate([canvas, scores], axis=1).T[None]}
        metadata['letterbox_pad'] = 'topleft'
    graph = helper.make_graph(
        [
            helper.make_node('Constant', [], [name], value=numpy_helper.from_array(value))
            for name, value in outputs.items()
        ],
        f'tiny_{family}',
        [helper.make_tensor_value_info('images', number, [1, 3, 320, 320])],
        [helper.make_tensor_value_info(name, TensorProto.FLOAT, value.shape) for name, value in outputs.items()],
    )
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid('', 13)])
    model.ir_version = 7
    helper.set_model_props(model, metadata)
    checker.check_model(model)
    save(model, Path(__file__).with_name(f'tiny_{name or family}.onnx'))


if __name__ == '__main__':
    make('libreyolo26', top=70)
    make('yolo9', top=0)
    make('libreyolo26', top=70, name='fp16', number=TensorProto.FLOAT16)

"""A trained box detector as an ONNX file, run with ONNX Runtime. No ROS here.

A model is `<name>.onnx` and beside it `<name>.yaml` with `sha256` (of the ONNX file) and `confidence`.
The ONNX file says the rest itself: family, class names, input size and where the padding goes.
Pictures are prepared and boxes read as LibreYOLO 1.10.0 does it (MIT; its LibreYOLO26 code Apache-2.0):
preprocess/ and BaseBackend._parse_yolo9 and _parse_libreyolo26.
"""

import hashlib
import json
import os
import re
import sys
from pathlib import Path

import cv2
import numpy as np
import onnxruntime
import yaml

# The platform's YAML reader, which refuses a key that is there twice.
sys.path.append(os.path.join(os.environ.get('REFERENCE_PLATFORM_ROOT', '/opt/reference'), 'tools'))
import yamlio

CPU = 'CPUExecutionProvider'
THREADS = 1
OVERLAP = 0.45  # Of two boxes of one class that overlap more than this, the better one stays.
FILL = (114, 114, 114)  # The grey around the picture in the model's square.


def open_session(model, provider, threads):
    """A session that really runs on this provider. ONNX Runtime would quietly use the CPU instead."""
    available = onnxruntime.get_available_providers()
    if provider not in available:
        raise ValueError(f'provider {provider} is not in this ONNX Runtime, which has {", ".join(available)}')
    options = onnxruntime.SessionOptions()
    options.intra_op_num_threads, options.inter_op_num_threads = threads, 1
    options.add_session_config_entry('session.intra_op.allow_spinning', '0')  # Idle threads must not burn a core.
    session = onnxruntime.InferenceSession(model, options, providers=[provider])
    if session.get_providers()[0] != provider:
        raise ValueError(f'provider {provider} did not start; its libraries or device may be missing')
    return session


def read(path):
    """The model's bytes, checksum and confidence limit. Says what to do when the two files are not right."""
    path = Path(path)
    if path.suffix != '.onnx' or not path.is_file():
        raise ValueError(f'model: no ONNX file {str(path)!r}. Put it there and set the model parameter to it')
    described = path.with_suffix('.yaml')
    if not described.is_file():
        raise ValueError(f'model: {described} is missing. It holds `sha256:` and `confidence:` of {path.name}')
    try:
        told = yamlio.load_unique(described.read_text())
        checksum, confidence = told['sha256'], told['confidence']
        good = set(told) == {'sha256', 'confidence'} and re.fullmatch('[0-9a-f]{64}', checksum) and 0 < confidence < 1
    except (yaml.YAMLError, KeyError, TypeError):
        good = False
    if not good:
        raise ValueError(f'model: {described} must hold only `sha256:` (64 hex) and `confidence:` (between 0 and 1)')
    data = path.read_bytes()
    found = hashlib.sha256(data).hexdigest()
    if found != checksum:
        raise ValueError(f'model: {path} is damaged or another file: sha256 {found}, {described.name} says {checksum}')
    return data, checksum, float(confidence)


class Model:
    def __init__(self, model='', provider=CPU, threads=THREADS):
        if not isinstance(threads, int) or threads < 1:
            raise ValueError(f'threads must be 1 or more, not {threads!r}')
        data, self.checksum, self.confidence = read(model)
        self.name, self.provider, self.threads = Path(model).name, provider, threads
        try:
            self.session = open_session(data, provider, threads)
        except ValueError:
            raise
        except Exception as exc:  # ONNX Runtime's own errors share no narrower base.
            raise ValueError(f'model: ONNX Runtime cannot load {self.name}: {exc}') from exc
        cv2.setNumThreads(threads)
        try:
            self._read_metadata(self.session.get_modelmeta().custom_metadata_map)
        except (KeyError, ValueError, TypeError) as exc:
            raise ValueError(f'model: {self.name} does not suit box_node: {exc}') from exc

    def _read_metadata(self, told):
        self.family = told['model_family']
        names = json.loads(told['names'])
        self.names = [str(names[key]) for key in sorted(names, key=int)]
        if not names or sorted(map(int, names)) != list(range(len(names))) or told.get('task', 'detect') != 'detect':
            raise ValueError('it must be a detector with named classes, numbered from 0')
        (taken,), shapes = self.session.get_inputs(), [output.shape for output in self.session.get_outputs()]
        self.input, shape, classes = taken.name, taken.shape, len(self.names)
        sized = len(shape) == 4 and shape[:2] == [1, 3] and all(isinstance(n, int) and n > 0 for n in shape[2:])
        if taken.type != 'tensor(float)' or not sized:
            raise ValueError(f'its input must be float32 [1, 3, height, width], not {taken.type} {shape}')
        self.height, self.width = shape[2:]
        batch = all(len(found) == 3 and found[0] == 1 for found in shapes)  # one picture, two more axes
        if self.family == 'libreyolo26':
            self.pad = 'center'
            fits = batch and len(shapes) == 2 and shapes[0][2] == 4 and shapes[1][1:] == [shapes[0][1], classes]
        elif self.family == 'yolo9':
            self.pad = told.get('letterbox_pad', 'topleft')
            fits = batch and len(shapes) == 1 and shapes[0][1] == 4 + classes and self.pad in ('topleft', 'center')
        else:
            raise ValueError(f'model_family {self.family!r}; box_node reads libreyolo26 and yolo9')
        if not fits:
            raise ValueError(f'outputs {shapes} are not those of {self.family} with {classes} classes')

    def prepare(self, bgr):
        """The model's input for this picture, and (scale, left, top): where the picture lies in it."""
        height, width = bgr.shape[:2]
        scale = min(self.height / height, self.width / width)
        whole = round if self.family == 'libreyolo26' else int
        new_width, new_height = max(1, whole(width * scale)), max(1, whole(height * scale))
        left, top = (self.width - new_width) // 2, (self.height - new_height) // 2
        if self.pad == 'topleft':
            left = top = 0
        small = cv2.resize(bgr, (new_width, new_height), interpolation=cv2.INTER_LINEAR)
        below, right = self.height - new_height - top, self.width - new_width - left
        square = cv2.copyMakeBorder(small, top, below, left, right, cv2.BORDER_CONSTANT, value=FILL)
        return cv2.dnn.blobFromImage(square, 1 / 255, swapRB=True), (scale, left, top)

    def boxes(self, bgr):
        """[(class name, score, (left, top, right, bottom))] in the picture, from the outer edge of its first pixel."""
        blob, (scale, left, top) = self.prepare(bgr)
        outputs = self.session.run(None, {self.input: blob})
        if self.family == 'libreyolo26':
            found, scores = outputs[0][0], outputs[1][0]
        else:
            found, scores = outputs[0][0][:4].T, outputs[0][0][4:].T
        found = (found - np.float32([left, top, left, top])) / np.float32(scale)
        height, width = bgr.shape[:2]
        clipped = found.clip(0, np.float32([width, height, width, height]))
        rows, classes = np.nonzero(scores > self.confidence)  # One box may carry two classes.
        inside = (clipped[rows, 2:] > clipped[rows, :2]).all(axis=1)
        rows, classes = rows[inside], classes[inside]
        if not len(rows):
            return []
        # LibreYOLO26 compares the boxes before they are cut at the border, YOLO9 after.
        compared = (found if self.family == 'libreyolo26' else clipped)[rows].astype(float)
        compared[:, 2:] -= compared[:, :2]  # OpenCV takes left, top, width, height.
        best = scores[rows, classes]
        kept = cv2.dnn.NMSBoxesBatched(compared, best, classes.astype(np.int32), 0.0, OVERLAP)
        kept = sorted(np.ravel(kept), key=lambda i: -best[i])
        return [(self.names[classes[i]], float(best[i]), tuple(map(float, clipped[rows[i]]))) for i in kept]

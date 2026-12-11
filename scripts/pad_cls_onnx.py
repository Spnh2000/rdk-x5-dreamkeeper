#!/usr/bin/env python3
"""Pad the class outputs of a YOLOv8(-seg) BPU-export ONNX to a multiple of 8.

The BPU stores int32 outputs with the channel axis padded to a multiple of 8
(e.g. 5 classes -> aligned shape (1, 80, 80, 8)). The RDK Python API
(hobot_dnn.pyeasy_dnn) copies only "valid shape" bytes from that padded
memory, so with 5 classes it returns scrambled scores. With 80 COCO classes
this never shows, because 80 is already a multiple of 8.

This script widens the last conv of each class head (cv3.*.2) to the next
multiple of 8: the extra channels get zero weights and a bias of -20 (score
~0), so they never win and the decoder simply uses the first N channels.
Run on the ONNX from export_monkey_patch.py, before hb_mapper:

    <venv>/bin/python pad_cls_onnx.py model.onnx model_pad8.onnx
"""
import sys

import numpy as np
import onnx
from onnx import numpy_helper

ALIGN = 8
PAD_BIAS = -20.0


def main(src, dst):
    m = onnx.load(src)
    g = m.graph
    inits = {t.name: t for t in g.initializer}
    padded = 0
    for n in g.node:
        if n.op_type != "Conv" or "/cv3." not in n.name or not n.name.endswith("2/Conv"):
            continue
        w = numpy_helper.to_array(inits[n.input[1]])
        b = numpy_helper.to_array(inits[n.input[2]])
        c = w.shape[0]
        new_c = -(-c // ALIGN) * ALIGN
        if new_c == c:
            continue
        w2 = np.zeros((new_c,) + w.shape[1:], w.dtype)
        w2[:c] = w
        b2 = np.full((new_c,), PAD_BIAS, b.dtype)
        b2[:c] = b
        inits[n.input[1]].CopyFrom(numpy_helper.from_array(w2, n.input[1]))
        inits[n.input[2]].CopyFrom(numpy_helper.from_array(b2, n.input[2]))
        padded += 1
        print(f"{n.name}: {c} -> {new_c} channels")
    if not padded:
        print("nothing to pad")
    # drop stale shapes and infer them again
    del g.value_info[:]
    for o in g.output:
        o.type.tensor_type.ClearField("shape")
    m = onnx.shape_inference.infer_shapes(m)
    onnx.checker.check_model(m)
    onnx.save(m, dst)
    for o in m.graph.output:
        print(o.name, [d.dim_value for d in o.type.tensor_type.shape.dim])


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2])

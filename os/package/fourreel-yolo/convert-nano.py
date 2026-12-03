#!/usr/bin/env python3
"""Convert Rockchip's optimized YOLOv5n ONNX to the RV1103 INT8 model.

Use Python 3.11, ONNX 1.16.2, and RKNN Toolkit 2.3.2.
The model download and COCO calibration sample list are documented in the
Rockchip Model Zoo at revision 837db8e992815ff8647eadb709f07067f4bc3a71.

Usage: convert-nano.py yolov5n.onnx coco_subset_20.txt yolov5n-320.rknn
"""

from hashlib import sha256
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import onnx
from rknn.api import RKNN

# https://github.com/airockchip/rknn_model_zoo/blob/837db8e992815ff8647eadb709f07067f4bc3a71/examples/yolov5/README.md
SOURCE_SHA256 = "b3237d0f59a5d90ff6ecec3dca220e0ada8abd929f8a158b08b12e1a3bad7232"


def main():
    if len(sys.argv) != 4:
        raise SystemExit("Usage: convert-nano.py yolov5n.onnx coco_subset_20.txt yolov5n-320.rknn")
    source, samples, output = map(Path, sys.argv[1:])
    if sha256(source.read_bytes()).hexdigest() != SOURCE_SHA256:
        raise SystemExit("Unexpected Rockchip YOLOv5n ONNX checksum.")

    model = onnx.load(source)
    del model.graph.value_info[:]
    for dim in model.graph.input[0].type.tensor_type.shape.dim[2:]:
        dim.dim_value = 320
    for head in model.graph.output:
        for dim in head.type.tensor_type.shape.dim[2:]:
            dim.dim_value //= 2

    with TemporaryDirectory() as temporary:
        directory = Path(temporary)
        onnx_path = directory / "yolov5n-320.onnx"
        dataset = directory / "calibration.txt"
        onnx.save(onnx.shape_inference.infer_shapes(model, strict_mode=True), onnx_path)
        dataset.write_text("".join(
            f"{(samples.parent / line).resolve()}\n"
            for line in samples.read_text().splitlines() if line.strip()
        ))
        rknn = RKNN(verbose=False)
        try:
            if (
                rknn.config(
                    mean_values=[[0, 0, 0]], std_values=[[255, 255, 255]],
                    target_platform="rv1103",
                ) != 0
                or rknn.load_onnx(model=str(onnx_path)) != 0
                or rknn.build(do_quantization=True, dataset=str(dataset)) != 0
                or rknn.export_rknn(str(output)) != 0
            ):
                raise SystemExit("RKNN model conversion failed.")
        finally:
            rknn.release()


if __name__ == "__main__":
    main()

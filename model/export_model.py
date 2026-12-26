import argparse
import glob
import os
import shutil

import numpy as np

DATA_YAML = "dataset/data.yaml"
BEST_PT = "best.pt"
BASE_MODEL = "yolov8n.pt"
IMG_SIZE = 92
EPOCHS = 100
OUT_DIR = "tflm_out"
HEADER_NAME = "pigeon_model_data.h"
ARRAY_NAME = "g_pigeon_model"


def train():
    from ultralytics import YOLO
    model = YOLO(BASE_MODEL)
    model.train(data=DATA_YAML, epochs=EPOCHS, imgsz=IMG_SIZE, batch=16, patience=20)
    best = os.path.join(str(model.trainer.save_dir), "weights", "best.pt")
    shutil.copy(best, BEST_PT)
    print("Saved", BEST_PT)


def export_int8():
    from ultralytics import YOLO
    model = YOLO(BEST_PT)
    exported = model.export(format="tflite", imgsz=IMG_SIZE, int8=True, data=DATA_YAML)
    print("Ultralytics export returned:", exported)

    base = os.path.splitext(BEST_PT)[0]
    cands = []
    for pat in (f"{base}_saved_model/*int8*.tflite",
                f"{base}_saved_model/*full_integer_quant*.tflite",
                "**/*int8*.tflite"):
        cands += glob.glob(pat, recursive=True)

    if not cands:
        raise SystemExit("No int8 .tflite found - check the export log above.")

    os.makedirs(OUT_DIR, exist_ok=True)
    dst = os.path.join(OUT_DIR, "pigeon_int8.tflite")
    shutil.copy(cands[0], dst)
    print("Using", cands[0], "->", dst)
    return dst


def inspect(tflite_path):
    import tensorflow as tf

    size_kb = os.path.getsize(tflite_path) / 1024
    print(f"\nModel size: {size_kb:.0f} KB")

    if size_kb > 2500:
        print("WARNING: too big for comfortable use on ESP32-CAM (4 MB PSRAM). "
              "Lower IMG_SIZE or use a smaller model.")

    interp = tf.lite.Interpreter(model_path=tflite_path)
    interp.allocate_tensors()

    inp = interp.get_input_details()[0]
    out = interp.get_output_details()

    print("Input :", inp["shape"], inp["dtype"], "quant(scale, zero_point) =", inp["quantization"])

    for o in out:
        print("Output:", o["shape"], o["dtype"], "quant(scale, zero_point) =", o["quantization"])

    dummy = np.random.randint(-128, 127, size=inp["shape"]).astype(inp["dtype"])
    interp.set_tensor(inp["index"], dummy)
    interp.invoke()

    print("Smoke test invoke() OK, output shape:", interp.get_tensor(out[0]["index"]).shape)

    print("\n--- Operators used (compare with the ops you register in the sketch) ---")

    try:
        tf.lite.experimental.Analyzer.analyze(model_path=tflite_path)
    except Exception as e:
        print("Analyzer unavailable:", e)


def make_header(tflite_path):
    data = open(tflite_path, "rb").read()
    path = os.path.join(OUT_DIR, HEADER_NAME)

    with open(path, "w") as f:
        f.write("// Auto-generated from %s\n#pragma once\n#include <stdint.h>\n\n" % os.path.basename(tflite_path))
        f.write("alignas(16) const unsigned char %s[] = {\n" % ARRAY_NAME)

        for i in range(0, len(data), 12):
            f.write("  " + ", ".join("0x%02x" % b for b in data[i:i + 12]) + ",\n")

        f.write("};\nconst unsigned int %s_len = %d;\n" % (ARRAY_NAME, len(data)))

    print(f"\nWrote {path}  ({len(data)} bytes)")
    print("Copy it next to your .ino and #include \"%s\"." % HEADER_NAME)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--train", action="store_true", help="train before exporting")
    args = ap.parse_args()

    if args.train:
        train()

    tflite = export_int8()
    inspect(tflite)
    make_header(tflite)

    print("""
NEXT (on the ESP32-CAM):
  * Add the TFLite Micro library for ESP32 (e.g. 'TensorFlowLite_ESP32' / esp-tflite-micro).
  * Allocate the tensor arena in PSRAM:  heap_caps_malloc(ARENA, MALLOC_CAP_SPIRAM)
  * Register ONLY the ops printed above (MicroMutableOpResolver<N>).
  * Resize the camera frame to %dx%d, convert to RGB, then to int8:
        q = round(pixel/255 / input_scale) + input_zero_point
  * Decode the output box with the output scale/zero_point, then use box centre (cx, cy)
    -> yNorm = cy / %d -> SG90 140 deg if yNorm < 0.5 else 90 deg.
""" % (IMG_SIZE, IMG_SIZE, IMG_SIZE))
#!/usr/bin/env python3
"""Навчити свою модель перешкод (ями, рови, колоди, каміння...) і зробити з неї ONNX для Pi.

Запускати на ПК з відеокартою або в Google Colab — НЕ на Pi (там дуже довго).
  pip install ultralytics
  python tools/train_obstacles.py --data dataset/data.yaml --epochs 100
Результат: models/obstacles_custom.onnx (+ .txt з назвами класів) — скопіюйте на Pi в ~/road-follow-pi/models/
і на сторінці: Перешкоди -> Файл моделі = models/obstacles_custom.onnx, Класи-перешкоди = (порожньо).

Датасет у форматі YOLO (так експортують Roboflow, CVAT, Label Studio):
  dataset/data.yaml, dataset/images/{train,val}/*.jpg, dataset/labels/{train,val}/*.txt
Детально: TRAINING.md
"""
import argparse
import os
import shutil
import sys


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", required=True, help="data.yaml датасету")
    ap.add_argument("--model", default="yolo11n.pt", help="стартові ваги (yolo11n.pt — найшвидша для Pi 4)")
    ap.add_argument("--epochs", type=int, default=100)
    ap.add_argument("--imgsz", type=int, default=320, help="такий самий, як obstacles.input_size на Pi")
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--device", default=None, help="0 — відеокарта, cpu — процесор (за замовчуванням сам вибере)")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(__file__), "..", "models", "obstacles_custom.onnx"))
    a = ap.parse_args()
    try:
        from ultralytics import YOLO
    except ImportError:
        sys.exit("потрібно: pip install ultralytics")

    model = YOLO(a.model)
    kw = {} if a.device is None else {"device": a.device}
    model.train(data=a.data, epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, project="runs_obstacles",
                name="train", exist_ok=True, **kw)
    best = os.path.join(str(model.trainer.save_dir), "weights", "best.pt")
    print(f"\nнайкращі ваги: {best}")

    m = YOLO(best)
    metrics = m.val(data=a.data, imgsz=a.imgsz, **kw)
    print(f"точність на перевірочних кадрах: mAP50 = {metrics.box.map50:.3f} (0.5+ — придатно, 0.7+ — добре)")
    onnx = m.export(format="onnx", imgsz=a.imgsz, opset=12, simplify=True)
    out = os.path.abspath(a.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    shutil.copy(onnx, out)
    names = m.names
    with open(os.path.splitext(out)[0] + ".txt", "w", encoding="utf-8") as f:
        f.write("\n".join(names[i] for i in sorted(names)) + "\n")
    print(f"готово: {out}\nкласи: {', '.join(names[i] for i in sorted(names))}")


if __name__ == "__main__":
    main()

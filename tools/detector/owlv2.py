"""Open-vocabulary object detector for Efferent's vision mode: OWLv2 (google/owlv2-base-patch16-ensemble).

One JSON object per line on stdin, one answer per line on stdout:
  request  {"id": 7, "rgb": <pixels, base64>, "width": w, "height": h, "text": ["apple", ...]}   by name
           {"id": 7, "rgb": ..., "width": w, "height": h, "example": <JPEG, base64>}           like the example
  answer   {"id": 7, "boxes": [{"label": "apple", "score": 0.69, "box": [x1, y1, x2, y2]}, ...]}  pixels, best first
           {"id": 7, "error": "..."}   ("id": null if the request line could not be read)
The id is echoed so that the runtime can skip answers to requests it gave up on.
Prints {"ready": true} once the model is loaded. Needs torch, transformers, pillow; the weights come from the
Hugging Face hub (or a local path with --model).
"""

import argparse
import base64
import io
import json
import sys

import torch
from PIL import Image
from transformers import Owlv2ForObjectDetection, Owlv2Processor


def image(b64):
    return Image.open(io.BytesIO(base64.b64decode(b64))).convert("RGB")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default="google/owlv2-base-patch16-ensemble")
    ap.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    ap.add_argument("--threshold", type=float, default=0.1)
    args = ap.parse_args()
    proc = Owlv2Processor.from_pretrained(args.model)
    model = Owlv2ForObjectDetection.from_pretrained(args.model).to(args.device).eval()
    print(json.dumps({"ready": True}), flush=True)
    for line in sys.stdin:
        req = {}
        try:
            req = json.loads(line)
            img = Image.frombytes("RGB", (int(req["width"]), int(req["height"])), base64.b64decode(req["rgb"]))
            side = max(img.size)  # OWLv2 pads to a square
            size = torch.tensor([[side, side]])
            with torch.no_grad():
                if "example" in req:
                    inp = proc(images=img, query_images=image(req["example"]), return_tensors="pt").to(args.device)
                    out = model.image_guided_detection(**inp)
                    r = proc.post_process_image_guided_detection(out, threshold=max(args.threshold, 0.5),
                                                                 nms_threshold=0.3, target_sizes=size)[0]
                    labels = ["example"] * len(r["scores"])
                else:
                    text = [str(t) for t in req["text"]]
                    inp = proc(text=[[f"a photo of {t}" for t in text]], images=img, return_tensors="pt").to(args.device)
                    out = model(**inp)
                    r = proc.post_process_grounded_object_detection(out, threshold=args.threshold,
                                                                    target_sizes=size)[0]
                    labels = [text[int(i)] for i in r["labels"]]
            boxes = [{"label": l, "score": round(float(s), 4), "box": [round(float(v), 2) for v in b]}
                     for l, s, b in zip(labels, r["scores"], r["boxes"])]
            boxes.sort(key=lambda b: -b["score"])
            print(json.dumps({"id": req.get("id"), "boxes": boxes}), flush=True)
        except Exception as e:  # one bad request must not end the process
            print(json.dumps({"id": req.get("id") if isinstance(req, dict) else None,
                              "error": f"{type(e).__name__}: {e}"[:300]}), flush=True)


if __name__ == "__main__":
    main()

# models/ : YOLO weights

| File | Layer / config | Source | Licence | SHA-256 |
|---|---|---|---|---|
| `pothole_yolov8s.pt` (22.5 MB) | layer 1b `yolo.models.pothole`: class `0` (pothole) -> **crater** | https://huggingface.co/peterhdd/pothole-detection-yolov8 (`best.pt`), trained with https://github.com/PeterHdd/pothole-detection-yolo (YOLOv8s, 1 class, 640 px, 100 epochs) | **Apache-2.0** (repo LICENSE file, README badge and the Hugging Face model card agree). Training data: https://huggingface.co/datasets/Ryukijano/Pothole-detection-Yolov8 (OpenRAIL, a "use responsibly" licence). The network is a fine-tune of Ultralytics YOLOv8, see the AGPL note below. | `af2ac6ce7bfec72e71643659ac946caf80ced84869e526a60135c457abfbb200` |
| `yolov8n.pt` (6.5 MB) | layer 2 `yolo.models.objects`: COCO, 80 classes (person, chair, suitcase, ...) | https://github.com/ultralytics/assets/releases/download/v8.4.0/yolov8n.pt (the file `ultralytics` downloads by itself when you ask for `yolov8n.pt`) | **AGPL-3.0** (Ultralytics) | `f59b3d833e2ff32e194b5bb8e08d211dc7c5bdf144b90d2c8412c47ccfc83b36` |
| `rocks_craters.pt` (**not supplied**) | layer 1a `yolo.model` (classes `rock`, `crater`) | train your own, USAGE.md section 9 | yours | |

Downloaded 2026-11-29 for this project. The weights ARE in this folder (they are not in git history until you commit them: about 29 MB).
Things you might want to know before you publish the repository:

* The `ultralytics` package and the YOLOv8 architecture are AGPL-3.0. Ultralytics treats weights trained with it (including the pothole fine-tune)
  as covered by the same licence. Running them privately on your rover or in a competition is fine; if you distribute the repository or weights,
  check the AGPL terms (or Ultralytics' Enterprise licence). This is a note, not legal advice.
* The pothole model was trained on road photos (asphalt potholes). Lunar-sand craters look different: expect false negatives and some false
  positives until you fine-tune it on photos from your own arena (`yolo detect train model=models/pothole_yolov8s.pt data=... imgsz=640`).
  Keep its confidence (`Vision models` sliders) high enough that a shadow is not a crater. Its single class is named `0`: the config maps it with
  `class_map: {"*": crater}`.
* COCO knows people and everyday objects, not rocks or craters. People are always obstacles; any other class is an obstacle only when it is in the
  rover's path (`yolo.path_margin_m`, `yolo.path_max_m`), otherwise it is just a label on the camera view.

## Getting the files again

```
curl -L -o models/pothole_yolov8s.pt https://huggingface.co/peterhdd/pothole-detection-yolov8/resolve/main/best.pt
curl -L -o models/yolov8n.pt          https://github.com/ultralytics/assets/releases/download/v8.4.0/yolov8n.pt
```

Another file name or model: put it here and set `yolo.models.<name>.model` (a new `<name>` entry needs `class_map`, `conf`, `every_s`), or change
`yolo.model` for the rock / crater model. A model whose file is missing is reported on the dashboard (Vision tab > YOLO models, Connections tab >
problems) and skipped. `.onnx` files work too (`pip install onnxruntime`).

## Installing the Python side

```
pip install ultralytics                      # pulls torch (CPU build) when none is installed
# NVIDIA GPU (this laptop: RTX 4050, driver CUDA 13.x): replace the CPU torch by a CUDA build, about 2.5 GB
pip uninstall -y torch torchvision
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu130        # or .../cu126
python -c "import torch; print(torch.__version__, torch.cuda.is_available())"           # 2.x+cu130 True
```

Without a CUDA torch everything runs on the CPU at the smaller input size (`yolo.imgsz_cpu` 416): roughly 25 ms per image for YOLOv8n and 50 ms for
the pothole model when they run alone, 90-300 ms each when both and the tag detector run at once (see USAGE.md, "Vision models and multi-pass tags").

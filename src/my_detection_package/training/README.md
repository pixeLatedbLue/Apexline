# Perception model training

How to produce the `best.pt` the perception nodes need. Two data sources, two
targets:

| Target | Best data | Why |
|---|---|---|
| **Real car** (`cone_detection_node`, RealSense) | real cone photos | matches what the camera sees |
| **Simulator** (`yolo_node`) | sim frames from the auto-labeler | avoids the sim-vs-real domain gap |

## The dataset is already compiled

Every labelled source in the `All DRIVERLESS` archive (the `pascalvocojas1` ezgif
frames + the scattered `OJAS -1` scene-frame annotator batches) has been merged,
deduped, and class-normalised into one ready dataset:

    ~/Desktop/cone_dataset_compiled/   (210 images: train 168 / val 42, its own README)

Classes are **blue=0, yellow=1, orange=2** — exactly what
`cone_detection_node`/`yolo_node` expect. Just copy that folder to your training
box and go to step 2. (Note: orange is under-represented — 65 boxes — so the model
will be weak on orange start/finish cones.)

## 1. (Re)compile / add more sources

To rebuild it (or fold in new annotations) with the multi-source compiler:

```bash
python3 src/my_detection_package/training/pascalvoc_to_yolo.py \
  --ann-root ".../pascalvocojas1 (1)/Annotations" --ann-root ".../OJAS -1" \
  --img-root ".../pascalvocojas1 (1)/JPEGImages" --img-root ".../OJAS -1" \
  --out-dir ~/cone_dataset_compiled --val-split 0.2
```
It indexes every image, matches annotations by filename, **dedupes by image**, and
maps all class names to blue=0/yellow=1/orange=2 regardless of the source's
original ordering. Pass more `--ann-root`/`--img-root` to add sim-autolabeler or
freshly-captured data.

## 2. Train (ultralytics YOLOv8)

```bash
pip install --break-system-packages ultralytics
yolo detect train data=~/cone_dataset_yolo/data.yaml model=yolov8n.pt \
  epochs=100 imgsz=640 batch=16
# best weights land in runs/detect/train/weights/best.pt
```
(The old notebook used YOLOv5m; retraining on YOLOv8 gives a `.pt` that loads
cleanly in the current `ultralytics` API used by the nodes.)

## 3. Deploy

```bash
# on-car (depth pipeline)
ros2 launch fsd_bringup deploy.launch.py model_path:=/abs/runs/detect/train/weights/best.pt
# sim (mono pipeline) — prefer a sim-trained model
ros2 launch fsd_bringup sim_autonomy.launch.py model_path:=/abs/best.pt
```

## Notes
- 120 images is a small set — augment with fresh captures of *your* cones under
  the lighting you'll race in, and combine with the sim auto-labeler output for a
  more robust model.
- Confirm the class indices your trained model outputs match `blue_class` /
  `yellow_class` on the perception node (a swap silently mirrors the track).

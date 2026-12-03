# lane.onnx — source and license notes / 출처와 라이선스 메모

kova_laneguardfix_1203 (janpoo 2026-12-03 23:43: put the 13 MB model in git without LFS; 23:42 license: keep it in the
repository with the AGPL text and its source). No legal judgement is made here; this file only records what the files say.
kova_laneguardfix_1203(janpoo 2026-12-03 23:43 'LFS 없이 git에', 라이선스는 넣기로 함). 법률 판단은 하지 않았고 파일에 적힌 것만 옮겼다.

## File / 파일
- `openpilot/kovapilot/vision/assets/lane.onnx`, 13,194,895 bytes,
  sha256 `d3761c185daf33897ff3ff5edf28115c5dc829c06c538033accb616d6c67528c`.
- A plain git file (not Git LFS): `.gitattributes` takes this one path out of `*.onnx filter=lfs`.
  보통 git 파일(LFS 아님): `.gitattributes`에서 이 경로만 `*.onnx filter=lfs`에서 뺐다.

## Where it comes from / 어디서 왔나
- Copied unchanged from carrot (https://github.com/ajouatom/openpilot, commit 2c380c9b),
  `openpilot/selfdrive/carrot/xiaoge/assets/lane.onnx` (same sha256).
  carrot(ajouatom/openpilot 2c380c9b)의 위 경로에서 바꾸지 않고 옮겼다(sha256 같음).
- carrot `openpilot/selfdrive/carrot/xiaoge/lane_inference.py` (copied as `openpilot/kovapilot/vision/lane_inference.py`)
  says in its header: "Python/NumPy implementation of the ONNX lane segmentation inference engine migrated from the
  drivingassist Android application (LaneInferenceEngine.kt & LaneResultSelector.kt)".
  그 파일 머리말: 'drivingassist 안드로이드 앱(LaneInferenceEngine.kt·LaneResultSelector.kt)에서 옮김'.
- carrot `docs/lfs_to_git_20260928.md` lists the same file (13,194,895 bytes, same sha256) as an LFS file of carrot-wip
  70b1f568cb before 2026-09-28. The carrot xiaoge vision PR #559 names "navipilot / jixiexiaoge"
  (`docs/pr559_visual_bsd_20261020.md`). carrot has no text about the model's source or license (README, LICENSE).

## Metadata inside the onnx / onnx 안의 메타데이터 (read from the file)
- description: `Ultralytics YOLOv8n-seg model trained on /root/torch/yolov8train/data.yaml`
- author: `Ultralytics`
- license: `AGPL-3.0 License (https://ultralytics.com/license)`
- date `2026-01-08T22:34:25.765555`, version `8.3.246`, task `segment`, imgsz `[416, 416]`, stride 32, batch 1,
  channels 3, export args `{'batch': 1, 'half': False, 'dynamic': False, 'simplify': True, 'opset': 17, 'nms': False}`
- names `{0: 'divider-line', 1: 'dotted-line', 2: 'double-line', 3: 'random-line', 4: 'road-sign-line', 5: 'solid-line'}`
  (lane_inference.py: 0, 2, 5 solid; 1 dashed; 3, 4 ignored)

## License / 라이선스
- The author and license values above are what the Ultralytics export tool writes into every exported model. The person
  who trained the model has not stated a license that we know of: **the trainer's license is unknown.** What the
  training data (`/root/torch/yolov8train/data.yaml`) was is not stated either.
  위 author·license 값은 Ultralytics 내보내기 도구가 내보낸 모델마다 넣는 값이다. **학습한 사람이 밝힌 라이선스는 모른다.**
  학습 데이터가 무엇인지도 적혀 있지 않다.
- Because the file says AGPL-3.0, the full AGPL-3.0 text is kept next to it, unchanged: `LICENSE-AGPL-3.0.txt`
  (downloaded 2026-12-04 00:17 KST from https://www.gnu.org/licenses/agpl-3.0.txt, 34,523 bytes,
  sha256 `0d96a4ff68ad6d4b6f1f30f713b18d5184912ba8dd389f86aa7710db079abcb0`).
  파일이 AGPL-3.0이라 하므로 AGPL-3.0 전문을 원문 그대로 옆에 둔다.

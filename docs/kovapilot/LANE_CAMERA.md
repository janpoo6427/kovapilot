# Lane camera on the navigation outermost lane / 차선 카메라로 내비 끝 차로 확인

`steering.lane_camera_nav_edge` (kova_laneguardfix_1203; janpoo 2026-12-03 21:46 request, 22:40 plan A, 23:09 carrot frame,
23:35 plan approved, 23:42 record and release in one go, tuning after drives, 23:43 the model as a plain git file).
**Not checked on a car yet.** 차량 미검증.

## What it does / 하는 일
With lane change `2` (Automatic) the automatic lane change does not start towards the side where the connected
navigation app reports the leftmost (rightmost) lane (`nav_edge`, `kovapilot/navigation/nav_blinker.py`; the screen shows
'Outermost Lane', `modelV2.meta.kovaAutoLaneChange` `edgeLane`). The navigation `currentLane` follows the route guidance,
so this block also comes up while there is a lane on that side. This setting adds a front camera check of the line on the
blinker side:

- **Rule R** (fixed before counting, `kovapilot/vision/lane_camera.py`): the last 3 lane camera results of the blinker side
  are all dashed, neighbouring results at most 0.8 s apart, the last one at most 0.8 s old. A solid line, no candidate or
  an invalid result counts again from 0. Results come every 0.4 s, so R holds about 1 s after the line turned dashed.
- R only **lifts** the `nav_edge` block of that side. The blind-spot monitor, the model side lane, radar, rear cells,
  driver monitoring, the start delay and the speed check stay as they are. R never adds a block.
- Dashed / solid are carrot's: model class 1 (dotted-line) dashed; 0 divider-line, 2 double-line, 5 solid-line solid;
  3, 4 ignored. A solid+dashed double line is read as solid (carrot), so R does not lift there.

차선 변경 '자동'에서 내비가 맨 왼쪽(오른쪽) 차선이라 해 그쪽 자동 차선 변경을 차단할 때, 앞 카메라로 방향지시등 쪽 선을 0.4초마다 본다.
최근 3번(약 1초) 모두 점선이면 내비가 끝 차로라고 해도 그쪽 차선 변경을 허용한다(2일 때). 다른 차단은 그대로이고 새로 차단하는 일은 없다.

## Setting / 설정 (`openpilot/kovapilot/config/kova_params.json`)
| value | ko | en | what runs |
|---|---|---|---|
| 0 (default) | 끔 | Off | no process (`kovalaned` is not started), nothing changes |
| 1 | 기록만 | Record only | `kovalaned` runs and logs `kovaLaneLine`; the lane change only records `wouldRelease` |
| 2 | 점선이면 허용 | Allow when dashed | as 1, and R allows the lane change there (lifts the block: `released`) |

Title `차선 카메라로 내비 끝 차로 확인` / `Lane camera check for the navigation outermost lane`, steering group, right
after lane change, dependency `blindSpotMonitor` (the automatic lane change needs it), risk control, applies at once: the
manager starts or stops `kovalaned` within about a second (`process_config.lane_line_camera`, the setting read at most
once a second) and modeld reads the setting every second (`AutoLaneChange.poll_setting`).

## The process kovalaned / 프로세스 (`openpilot/kovapilot/vision/laned.py`)
**Now (kova_lanecam_1207, janpoo 2026-12-07 21:30:36 '7.A 8.A 9.A'; the lines after this list are the first version):**
- It infers only while the automatic lane change waits at the navigation outermost-lane block of the blinker side
  (`modelV2.meta.kovaAutoLaneChange` `edgeLane`: Automatic, engaged, that blinker, 30 km/h and more) or rule R holds there
  (`kovaLaneCameraRelease` `released` / `wouldRelease`). Otherwise it only publishes `valid=false` every 0.65 s, and R
  counts anew when inference starts (about 2 s to R after the block starts, see below). No `modelV2` for 0.5 s: no
  inference. With `1` (record only) `kovaLaneLine` therefore has results only at those blocks.
- The model runs on OpenCV DNN alone with one thread, a result every 0.65 s (onnxruntime is not loaded; measured on the
  comma 12/07 21:39: one inference on big core 6 took 428.6 ms with OpenCV, 563.7 ms with onnxruntime).
- At every inference start its threads go to big core 6 at nice 19; when core 6 cannot be taken they stay on cores 0-3
  (logged once) and the next inference start tries core 6 again. The start record `kovalaned engine` shows the path,
  threads, interval, cores, fallback cores and nice.

내비 끝 차로 쪽으로 자동 차선 변경이 차단돼 기다릴 때(시속 30 km 넘음)만 큰 코어 6번에서 가장 낮은 우선순위로 0.65초마다 본다(OpenCV 1스레드). 그 밖에는
계산하지 않고 valid=false 만 보내며, 차단이 시작된 뒤 점선 3번을 다시 센다(약 2초).

carrot `selfdrive/carrot/xiaoge/v_asm_server.py` `run_road_camera` / `create_server` (2c380c9b), same timing, cores and
threads:

- VisionIpc road camera (`VISION_STREAM_NARROW_ROAD`, stream 0, the one modeld reads = carrot `VISION_STREAM_ROAD`; conflated),
  `recv(timeout_ms=0)` and a 5 ms sleep without a frame.
- The Y plane only; one result every 0.4 s, frames that come sooner are skipped (a slower model makes the interval grow).
- `lane_inference.py` (carrot, unchanged): the centre square of the frame (1928x1208 on the comma: 1208x1208; qcamera
  526x330: 330x330) to 416, `lane.onnx` with `cv2.dnn`, NMS, nearest line on each side.
- `set_core_affinity([0, 1, 2, 3])` at start, then `cv2.setNumThreads(2)`; normal priority.
- Started only onroad, after the onroad start-up has settled (`system/manager/lane_camera_startup.py`, carrot
  `XiaogeStartupGate`: fresh deviceState / selfdriveState / modelV2 / carState / pandaStates, ControlsReady, CAN valid,
  panda safety matches, engageable, for 0.5 s), in a fresh interpreter (`PythonProcess(..., spawn=True)`, carrot).
- OpenCV: the wheel in this repository only (`vision/wheels/`, offline). The first start checks its sha256 and unpacks it
  into `/data/kovalaned/opencv-4.13.0.92/` (88,240,376 bytes of files; the only place this feature writes on the device),
  then that folder goes first on `sys.path` (`vision/opencv_wheel.py`). Later starts use it as it is.
- When OpenCV or the model does not load (no wheel, another sha256, a broken file, too little disk, cv2 that does not
  import, no model) it logs once and only publishes `valid=false` every 0.4 s; it does not exit and R never holds.

## Log fields / 기록 칸 (for tuning after drives)
`kovaLaneLine` (Event @156, rlog only, about 2.5 Hz; `openpilot/cereal/log.capnp`):

| field | type | meaning |
|---|---|---|
| frameId | UInt32 | road camera frame of the result |
| timestampSof | UInt64 | that frame's start of frame, ns |
| valid | Bool | OpenCV and the model loaded and this frame ran |
| leftType / rightType | Int8 | -1 no candidate, 0 dashed, 1 solid |
| leftConf / rightConf | Float32 | class score of the chosen line, 0 without one |
| leftDashedCount / rightDashedCount | UInt8 | dashed results in a row (rule R: 3 or more) |
| candidates | UInt8 | lines kept after the mask checks |
| inferenceMs | Float32 | wall time of one `infer()`, ms |
| threadCpuMs | Float32 | CPU time of the kovalaned thread for it, ms (OpenCV worker threads not included) |

`modelV2.meta.kovaLaneCameraRelease` (@17, enum `KovaLaneCameraRelease`): `released` (2: the `nav_edge` block of the
blinker side was lifted this frame), `wouldRelease` (1: it would have been; the block stayed), `none` otherwise. The
blinker side is `modelV2.meta.laneChangeDirection` / `carState`. `procLog` has the CPU of `kovalaned`.

## After a drive / 주행 뒤 셀 것
- kovaLaneLine per second: about 2.2-2.5 (results 0.40 or 0.45 s apart: a 20 Hz frame is taken when 0.4 s have passed
  since the last taken one, carrot's check; the worker smoke run measured 2.31), the share of valid results and of no
  candidate; when `kovalaned` started (managerState) and whether it restarted; no managerState gap when it started.
- `inferenceMs` and `threadCpuMs`: median, 95 % and max. `procLog` CPU of kovalaned; modeld, controlsd, camerad, encoderd,
  loggerd CPU and `deviceState` core use / temperature against a drive with the setting 0.
- `modelV2.frameDropPerc` and controlsd lag against a drive with the setting 0.
- Every `edgeLane` block: was it released / would it have been (`kovaLaneCameraRelease`), when after the blinker, and was
  the camera side lane seen and the blind spot clear then.
- Risk moments: the navigation outermost lane, above 30 km/h and R holding on that side (lever or not). With the owner's
  permission a few qcamera frames there show whether the line was a yellow centre line.
- qcamera results on the worker against the comma's own full-resolution results at the same times.

## When to set it back / 끌 기준 (설정을 0이나 1로)
Proposed from the plan (kova_laneguard_1203 PLAN 8); not tuned on a car.
- `inferenceMs` 95 % above **200 ms** → 1 (or 0).
- kovalaned CPU on average above **50 % of one core**, or cores 0-3 use more than **20 %p** above a setting-0 drive → 0.
- modeld `frameDropPerc` or controlsd lag higher than on a setting-0 drive, or a managerState gap when kovalaned starts
  (the carrot C3X case) → **0 at once**, then look for the cause.
- Fewer than **2.0 results per second** (90 % of the 2.2-2.5 the 0.4 s check gives at 20 Hz; the plan had 2.25 = 90 % of
  2.5, set lower on 12/04 after the worker smoke run measured 2.31) → 1.
- R held with the camera side lane seen at a yellow centre line or a real outermost lane even once → 1, and plan again.
  (In the recorded drives used for the plan: 0 times; the 2 solid-line moments had no camera side lane, so the existing
  camera block held.)

## Source and license / 출처·라이선스
- `openpilot/kovapilot/vision/assets/lane.onnx`: from carrot (https://github.com/ajouatom/openpilot 2c380c9b,
  `openpilot/selfdrive/carrot/xiaoge/assets/lane.onnx`), 13,194,895 bytes, sha256 `d3761c18...6c67528c`, a plain git
  file (not LFS: `.gitattributes` takes this path out of `*.onnx`). Its metadata: Ultralytics YOLOv8n-seg, license
  "AGPL-3.0 License (https://ultralytics.com/license)" (the Ultralytics export default); the trainer's license is unknown.
  Notes: `vision/assets/lane.onnx.SOURCE.md`; AGPL-3.0 text: `vision/assets/LICENSE-AGPL-3.0.txt`.
- `openpilot/kovapilot/vision/lane_inference.py`: carrot's file (MIT carrot repository), header kept: "migrated from the
  drivingassist Android application (LaneInferenceEngine.kt & LaneResultSelector.kt)".
- `openpilot/kovapilot/vision/wheels/opencv_python_headless-4.13.0.92-cp37-abi3-manylinux_2_28_aarch64.whl`: carrot's
  wheel = the PyPI file (35,010,236 bytes, sha256 `eb60e36b...e272ba7d`); MIT (opencv-python packaging), Apache 2.0
  (OpenCV), bundled third-party licenses: `vision/wheels/SOURCE.md`.
- No legal judgement is made in these notes. 법률 판단은 하지 않았다.

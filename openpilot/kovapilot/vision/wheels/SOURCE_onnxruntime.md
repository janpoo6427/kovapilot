# onnxruntime wheel for kovalaned — source, sha256 and license / 출처·sha256·라이선스

kova_cpuopt_1207 (janpoo 2026-12-07 10:17:31 '1. A 2. A 3. A 4. A'). kovapilot's runtime has no onnxruntime (comma
uv.lock: only in the `testing` extra; the device's `/usr/local/venv` site-packages has none [read 12/07 10:4x]), so the
lane line camera process (`openpilot/kovapilot/vision/laned.py`, `lane_onnxruntime.py`) brings the PyPI wheel, as it does
for OpenCV (`SOURCE.md`). kovapilot 실행 환경에는 onnxruntime 이 없어(comma 잠금 목록엔 testing extra 에만, 콤마에도 없음)
OpenCV 와 같은 꼴로 PyPI wheel 을 둔다.

## File / 파일
- `onnxruntime-1.19.2-cp312-cp312-manylinux_2_27_aarch64.manylinux_2_28_aarch64.whl`, 11,486,028 bytes,
  sha256 `d2d366fbcc205ce68a8a3bde2185fd15c604d9645888703785b61ef174265168`.
- Downloaded 2026-12-07 10:44 KST on the worker with `pip download --no-deps --only-binary=:all: --platform
  manylinux_2_28_aarch64 --python-version 3.12 onnxruntime==1.19.2` (`--platform manylinux2014_aarch64` finds no 1.19.2
  file: its aarch64 files are manylinux_2_27 / 2_28, like the OpenCV wheel's manylinux_2_28).
- Checked 2026-12-07 10:44 KST against PyPI (https://pypi.org/pypi/onnxruntime/1.19.2/json): the same file name, size
  and sha256 as PyPI's file
  (https://files.pythonhosted.org/packages/47/64/da42254ec14452cad2cdd4cf407094841c0a378c0d08944e9a36172197e9/onnxruntime-1.19.2-cp312-cp312-manylinux_2_27_aarch64.manylinux_2_28_aarch64.whl,
  uploaded 2024-09-04). 이름·크기·sha256 이 PyPI 와 같다.
- Why 1.19.2: the version measured on the worker for this change (kova_cpu50plan_1207: one thread 36.7 ms against OpenCV
  4.13 73.5 ms on the same model). It is built for numpy 2 (the device has numpy 2.5.4); its only runtime dependency is
  numpy (the others in its metadata - coloredlogs, flatbuffers, packaging, protobuf, sympy - are for its tools).
- A plain git file (no `*.whl` line in `.gitattributes`). 보통 git 파일.

## How it is used / 쓰는 길 (`openpilot/kovapilot/vision/lane_onnxruntime.py`)
- Nothing installs it at boot. On the device (aarch64, CPython 3.12) kovalaned unpacks it once, offline, into
  `/data/kovalaned/onnxruntime-1.19.2/` (31,419,638 bytes of files) after checking this sha256 and puts that folder first
  on `sys.path`; the folder holds a `KOVA_WHEEL_SHA256` file written last. On any other machine or python it is not
  unpacked and kovalaned stays on OpenCV DNN, as also when it does not import or its session does not start.
- 부팅 때 까는 곳은 없다. 콤마(aarch64·파이썬 3.12)에서만 kovalaned 가 sha256 을 보고 `/data/kovalaned/onnxruntime-1.19.2/` 에
  한 번 풀고(약 31 MB) `sys.path` 맨 앞에 넣는다. 다른 기계·파이썬이거나 못 불러오면 OpenCV 길 그대로.

## License (from the files inside the wheel) / wheel 안 파일에 적힌 라이선스
- `onnxruntime/LICENSE` (1,073 bytes): MIT License, "Copyright (c) Microsoft Corporation".
- `onnxruntime-1.19.2.dist-info/METADATA`: `License: MIT License`, Home-page https://onnxruntime.ai.
- `onnxruntime/ThirdPartyNotices.txt` (338,538 bytes): the notices of the third-party code in onnxruntime. These files
  stay inside the wheel and inside the unpacked folder.
- No legal judgement is made here. 법률 판단은 하지 않았다.

# OpenCV wheel for kovalaned — source, sha256 and license / 출처·sha256·라이선스

kova_laneguardfix_1203. kovapilot's runtime has no OpenCV (pyproject.toml / uv.lock: opencv only in the `testing`
extra), so the lane line camera process (`openpilot/kovapilot/vision/laned.py`) brings the same wheel carrot uses.
kovapilot 실행 환경에는 OpenCV가 없어(pyproject·uv.lock에선 testing extra에만) carrot과 같은 wheel을 둔다.

## File / 파일
- `opencv_python_headless-4.13.0.92-cp37-abi3-manylinux_2_28_aarch64.whl`, 35,010,236 bytes,
  sha256 `eb60e36b237b1ebd40a912da5384b348df8ed534f6f644d8e0b4f103e272ba7d`.
- Copied from carrot (https://github.com/ajouatom/openpilot, commit 2c380c9b) `third_party/wheels/` (carrot
  `openpilot/selfdrive/carrot/xiaoge/requirements.txt`: `opencv-python-headless==4.13.0.92`).
- Checked 2026-12-04 00:17 KST against PyPI (https://pypi.org/pypi/opencv-python-headless/4.13.0.92/json): same file
  name, same size and the same sha256 as PyPI's file
  (https://files.pythonhosted.org/packages/8f/b4/b7bcbf7c874665825a8c8e1097e93ea25d1f1d210a3e20d4451d01da30aa/opencv_python_headless-4.13.0.92-cp37-abi3-manylinux_2_28_aarch64.whl,
  uploaded 2026-02-05). So this is the PyPI original. 이름·크기·sha256이 PyPI와 같아 carrot 사본을 그대로 넣었다.
- A plain git file (no `*.whl` line in `.gitattributes`). 보통 git 파일.

## How it is used / 쓰는 길 (`openpilot/kovapilot/vision/opencv_wheel.py`)
- Nothing installs it at boot. kovalaned unpacks it once, offline, into `/data/kovalaned/opencv-4.13.0.92/` (about
  88 MB of files) after checking this sha256, and puts that folder first on `sys.path`. The folder holds a
  `KOVA_WHEEL_SHA256` file written last; while it is there with this sha256 the wheel is not unpacked again.
- 부팅 때 까는 곳은 없다. kovalaned가 처음 뜰 때 sha256을 보고 `/data/kovalaned/opencv-4.13.0.92/`에 한 번 풀고(약 88 MB)
  `sys.path` 맨 앞에 넣는다. 다시 뜰 때는 표시 파일(`KOVA_WHEEL_SHA256`)이 같으면 다시 풀지 않는다.

## License (from the files inside the wheel) / wheel 안 파일에 적힌 라이선스
- `opencv_python_headless-4.13.0.92.dist-info/LICENSE.txt` (also `cv2/LICENSE.txt`, 1,070 bytes): MIT License,
  "Copyright (c) Olli-Pekka Heinisuo" (the opencv-python packaging).
- `opencv_python_headless-4.13.0.92.dist-info/METADATA`: `License: Apache 2.0`, classifier
  `License :: OSI Approved :: Apache Software License` (OpenCV), Home-page https://github.com/opencv/opencv-python.
- `opencv_python_headless-4.13.0.92.dist-info/LICENSE-3RD-PARTY.txt` (also `cv2/LICENSE-3RD-PARTY.txt`, 177,835 bytes):
  the licenses of the third-party libraries bundled in the wheel (it includes LGPL texts). These license files stay
  inside the wheel and inside the unpacked folder.
- No legal judgement is made here. 법률 판단은 하지 않았다.

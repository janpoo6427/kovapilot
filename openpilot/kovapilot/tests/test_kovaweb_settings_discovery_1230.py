"""kovaweb settings discovery (코바웹 1단계: 설정 검색·즐겨찾기·원래 위치로 이동) — kovaweb_ux1_1230 인계 새 시험(settings-discovery)
가운데 행동 시험 12개 + kovaweb_ux1b_1230 에서 더한 것(F2 안내 글·F3 원래 위치 목록 접기·F4 옛 index.html·D2 지우기 하나·비슷한 말 한 줄·B8 이동 때만 포커스)
+ kovaweb_ux1c_1230 D4(저장·예약 취소 실패: 확실한 거절은 그 행만 되돌림 · 끊김·5xx 는 다시 읽음 · 다시 읽기도 못 하면 되돌림).

The page parts run the real kovaweb.js in node on a fake page (as test_kovaweb_ui_contract_1217 / test_kovaweb_compact_help_1220);
the cases are node:test cases in test_kovaweb_settings_discovery_1230.cjs next to this file, run here with `node --test`. The only
fixture is fixtures/kovaweb_index_no_search_tools_1230.html (an older index.html without the search tools, for the F4 case). The
handover's 13th test (a text comparison with the eb97f3b4a script) is a review check outside the repository. Without node it is
skipped as there.
KOVA: node 로 실제 kovaweb.js 를 가짜 화면에서 돌림 · 행동 시험만(13번 글자 비교는 저장소 밖 검토용) · node 없으면 건너뜀.
"""
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
STATIC = HERE.parents[0] / "gateway/kovaweb/static"
CASES = HERE / "test_kovaweb_settings_discovery_1230.cjs"
NODE = shutil.which("node")


@pytest.mark.skipif(NODE is None, reason="node is not installed; run this case on the worker host")
def test_settings_discovery_cases_pass_in_node(tmp_path):
  env = {k: v for k, v in os.environ.items() if not k.startswith("KOVAWEB_")}
  env["KOVAWEB_STATIC"] = str(STATIC)
  done = subprocess.run([NODE, "--test", str(CASES)], capture_output=True, text=True, timeout=120, check=False, env=env, cwd=tmp_path)
  report = done.stdout[-6000:] + done.stderr[-2000:]
  assert done.returncode == 0, report
  counts = dict(re.findall(r"^# (tests|pass|fail) (\d+)$", done.stdout, re.M))
  cases = len(re.findall(r"^test\('", CASES.read_text(encoding="utf-8"), re.M))
  assert counts.get("fail") == "0", report
  assert counts.get("tests") == counts.get("pass") == str(cases), (counts, cases, report)  # every case ran and passed

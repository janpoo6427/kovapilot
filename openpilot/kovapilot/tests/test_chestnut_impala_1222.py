"""KOVA kova_chestnut_1222 (janpoo 12/22 11:34:08 글 1584760926484046007 'openpilot 1.0 이후 Impala 모델과 Chestnut eGPU 변경 적용'):
comma #39613 (Impala) + #39712 (tinygrad e63b7b7e, models rebuilt) + #39715 (QCOM:IR3, warmup clear without a compile) on master-jh.
- the bundled big model is Impala 783a9875 (762,157,906 B), the list's builtin, named in the names table, built for the pinned tinygrad;
- Springbock and Fairy Tale (built for 9ae5c0bd; measured 12/22 on the worker: they do not unpickle on e63b7b7e) are runtime
  'mismatch': chosen before, modeld loads the bundled Impala; the app shows why they cannot be chosen;
- the child's memory clear is the stock #39715 form on a real tensor (no assign, so no kernel to compile at the hand-over);
- a dev checkout (the big model a Git LFS pointer) or no eGPU: the small on-device model, as before.
KOVA: 판에 든 큰 모델 = Impala(이 판 tinygrad 로 구운 것) · 옛 tinygrad 모델(Springbock·Fairy Tale)은 못 고름·골랐던 차는 Impala 로 ·
자식 기억칸 0 은 순정 #39715 꼴 · 포인터·eGPU 없음이면 작은 모델 그대로.
"""
import ast
import json
import subprocess
from pathlib import Path

import numpy as np
import pytest

from openpilot.kovapilot.models import big_model_worker as bmw
from openpilot.kovapilot.models import model_library as library
from openpilot.kovapilot.models.catalog import load_catalog
from openpilot.kovapilot.vehicle import model_names
from openpilot.selfdrive.modeld import helpers

ROOT = Path(helpers.__file__).resolve().parents[3]
IMPALA = "783a98750558ec313a4896833210c2f0c836facf594c6a08f5d8d030266a4ce1"
IMPALA_SIZE = 762157906
IMPALA_CKPT = "817790d4-5c07-4489-93d1-d96f3608f42d/56320/7b28765f-05db-4829-9f83-ad42645e1906/24576"
SPRINGBOCK = "165e00a350b6361bf8fb06c296fb8e5f1f5b65464b48836bb88080f32d2b1ed0"
FAIRY = "8891809d3904cdce68359235bfeea8ac853fae4758e20d08a75ccb02c035ab8d"
TG_NEW = "e63b7b7e353daf37c7532b7f80067b5c1f33bb15"
TG_10 = "9ae5c0bd3d41b172e156ad3298b7be17d9321afe"
BIG = "openpilot/selfdrive/modeld/models/big_driving_tinygrad.pkl"


def _git(*args):
  return subprocess.run(["git", "-C", str(ROOT), *args], capture_output=True, text=True, check=True).stdout


def test_the_bundled_pointer_and_the_tinygrad_pin_are_comma_91a66769c():
  pointer = _git("show", f"HEAD:{BIG}")
  assert pointer == f"version https://git-lfs.github.com/spec/v1\noid sha256:{IMPALA}\nsize {IMPALA_SIZE}\n"
  assert _git("rev-parse", "HEAD:tinygrad_repo").strip() == TG_NEW
  modules = (ROOT / ".gitmodules").read_text()
  block = "\n".join(('[submodule "tinygrad"]', '  path = tinygrad_repo', '  url = https://github.com/commaai/tinygrad.git',
                       '  branch = amd-no-invalidate-mid-dispatch', ''))
  assert block in modules


def test_the_list_builtin_is_impala_on_the_pinned_tinygrad():
  catalog = load_catalog()
  builtin = catalog.builtin
  assert (builtin["modelId"], builtin["sha256"], builtin["sizeBytes"]) == ("impala-783a9875", IMPALA, IMPALA_SIZE)
  assert builtin["runtime"] == {"status": "builtin", "tinygrad": TG_NEW}
  assert builtin["checkpoint"] == IMPALA_CKPT and builtin["warp"] == "same"
  assert builtin["evidence"]["commit"].startswith("91a66769c")
  assert catalog.models[0] is builtin  # first, as the bundled model was
  assert [m for m in catalog.models if m["source"]["kind"] == "builtin"] == [builtin]


@pytest.mark.parametrize("sha, model_id", [(SPRINGBOCK, "springbock-165e00a3"), (FAIRY, "fairy-tale-8891809d")])
def test_the_9ae5c0bd_models_are_mismatch_and_run_the_bundled_model(tmp_path, sha, model_id):
  entry = load_catalog().by_id[model_id]
  assert entry["runtime"] == {"status": "mismatch", "tinygrad": TG_10} and entry["warp"] == "mismatch"
  assert entry["source"]["kind"] == "comma-lfs" and entry["source"]["url"].endswith("/resolve/sha256/" + sha)
  assert library.runtime_mismatch(sha)
  library.write_active(tmp_path, sha, model_id)  # chosen in KovaLink before this release
  assert library.selected_big_model(tmp_path / "bundled.pkl", tmp_path) == (tmp_path / "bundled.pkl", None)


def test_impala_is_named_in_place_of_springbock_and_springbock_from_the_list():
  table = json.loads(model_names.TABLE_PATH.read_text())["models"]
  impala = [e for e in table if e["sha256"] == IMPALA]
  assert len(impala) == 1 and impala[0]["displayName"] == "Impala Model" and impala[0]["size"] == IMPALA_SIZE
  assert impala[0]["file"] == "big_driving_tinygrad.pkl" and impala[0]["source"] == "egpu-release"
  assert impala[0]["modelId"] == IMPALA_CKPT and impala[0]["evidence"]["commit"].startswith("91a66769c")
  assert [e for e in table if e["sha256"] == SPRINGBOCK] == []  # the table names the files of this checkout
  found = model_names.lookup(model_names.EGPU_RELEASE, SPRINGBOCK)  # the records of before: named from the model list
  assert found["displayName"] == "Springbock Model" and found["evidence"]["catalogModelId"] == "springbock-165e00a3"
  assert model_names.lookup(model_names.EGPU_RELEASE, IMPALA)["displayName"] == "Impala Model"


def test_stock_compile_and_load_flags_are_ir3_on_the_comma():
  sconscript = (ROOT / "openpilot/selfdrive/modeld/SConscript").read_text()
  assert "  tg_flags = 'DEV=QCOM:IR3 IMAGE=1 FLOAT16=1 NOLOCALS=1 JIT_BATCH_SIZE=0 OPENPILOT_HACKS=1'\n" in sconscript
  source = Path(helpers.__file__).read_text()
  assert "  device = 'USB+AMD:LLVM' if chestnut else 'QCOM:IR3' if AGNOS else 'METAL' if sys.platform == 'darwin' else 'CPU:LLVM'\n" in source


def test_the_stock_warmup_clear_and_the_childs_clear_are_the_same_form():
  tree = ast.parse((ROOT / "openpilot/selfdrive/modeld/modeld.py").read_text(encoding="utf-8"))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "ModelState")
  warmup = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "warmup")
  stock = [ast.unparse(s) for s in warmup.body]
  loop = next(s for s in stock if s.startswith("for key in self.state_pairs:"))
  assert "assign(0)" not in loop
  assert "buf.copy_from(Tensor(np.zeros(buf.nbytes, dtype=np.uint8), device='NPY')._buffer())" in loop
  child = ast.unparse(next(n for n in ast.parse(Path(bmw.__file__).read_text(encoding="utf-8")).body
                           if isinstance(n, ast.FunctionDef) and n.name == "reset_memory"))
  assert "buf.copy_from(Tensor(np.zeros(buf.nbytes, dtype=np.uint8), device='NPY')._buffer())" in child


def test_the_childs_clear_zeroes_a_real_tensor_without_assign(monkeypatch):
  from types import SimpleNamespace
  from tinygrad.tensor import Tensor
  queues = {"a": Tensor(np.full((2, 3), 7, np.float32)).realize(), "b": Tensor(np.full(4, 9, np.uint8)).realize(),
            "c": Tensor(np.full(2, 5, np.float32)).realize()}

  def no_assign(self, *_a, **_k):
    raise AssertionError("assign would compile a kernel")
  monkeypatch.setattr(Tensor, "assign", no_assign)
  m = SimpleNamespace(packed_input=np.full(16, 9, np.uint8), state_pairs={"a": "next_a", "b": "next_b"}, input_queues=queues,
                      prev_desire=np.ones(8, np.float32))
  bmw.reset_memory(m)
  assert not m.packed_input.any() and not m.prev_desire.any()
  assert not queues["a"].numpy().any() and not queues["b"].numpy().any()
  assert (queues["c"].numpy() == 5).all()  # not a state pair: untouched


def test_a_pointer_checkout_or_no_egpu_runs_the_small_model(tmp_path, monkeypatch):
  # a dev checkout: the big model is the Git LFS pointer (134 B) - chestnut_compiled() is false, modeld runs the small model
  for name in ("big_driving_tinygrad.pkl", "big_driving_warp_1344x760_tinygrad.pkl", "big_driving_warp_1928x1208_tinygrad.pkl"):
    (tmp_path / name).write_bytes(b"x" * 2048)
  (tmp_path / "big_driving_tinygrad.pkl").write_text(_git("show", f"HEAD:{BIG}"))
  monkeypatch.setattr(helpers, "MODELS_DIR", tmp_path)
  monkeypatch.setattr(helpers, "BUNDLED_BIG_PKL", tmp_path / "big_driving_tinygrad.pkl")
  monkeypatch.setattr(helpers, "selected_big_model", lambda: (tmp_path / "big_driving_tinygrad.pkl", None))
  assert not helpers.chestnut_compiled()
  # the real file there: the big model when the eGPU is there (modeld's own chestnut_present() check is not changed)
  (tmp_path / "big_driving_tinygrad.pkl").write_bytes(b"x" * 4096)
  assert helpers.chestnut_compiled()

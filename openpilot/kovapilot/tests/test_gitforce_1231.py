"""A branch change, the latest update and an older commit always go to that commit by force (kova_gitforce_1231, janpoo 12/31
18:28:50 '코바웹에서 깃의 브랜치를 바꾸거나 최신 커밋으로 업데이트할 때 ff로 하지 않고 항상 강제로 해당 커밋을 force 로') - any commit on
origin (GitHub), of any branch, also one this folder never had (kova_gitforceb_1231, janpoo 12/31 19:23:56 '1.B 2.B 승인').

Real repositories (origin bare - like GitHub it gives a commit by its number and filters -, the running clone, a pusher that pushes
and force-pushes), on both ways a version changes:
- link: KovaLink's preview (git_maintenance.plan) then its change in place (link_switch.switch, the job apply enqueues);
- stage: kovaweb's preparation outside the running folder (git_stage.prepare, the next boot's candidate).
Cases that go: the folder behind origin (fast-forward possible) · origin force-pushed (the running commit is not in its history
any more) · local commits ahead and diverged (with an edit and a new file) · another branch · an older commit whose submodule pin
goes back · the old commit a force push removed (also one force-pushed after the preview) · another branch's head, and an older
commit of a branch this folder never fetched, under the picked branch's name · an old commit a force push removed that this folder
never had (fetched by its number).
Still refused, nothing changed: a commit only this folder has (on its branch, on none, or made by the folder an earlier kovaweb
stage came from) · one nobody has · origin not giving it, its fetch failing or taking too long · a shortened number.
After each: HEAD is the commit, on the branch, nothing changed or new in the tree, every submodule on its gitlink, pinned only when
it is not the branch head.
KOVA: ff 아님 — 깃허브에 있는 커밋이면 어느 가지 것이든(안 받아 둔 옛 커밋은 번호로 받아서) 그 커밋으로 · 콤마에만 있는 커밋·없는 번호·
원격이 안 줌/받기 실패/시간 넘김·줄인 번호는 거절(아무것도 안 바뀜).
"""
import subprocess
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.common.basedir import BASEDIR
from openpilot.kovapilot.config.git_update_request import PLAN_FIELDS
from openpilot.kovapilot.gateway import git_maintenance, git_stage, link_switch
from openpilot.kovapilot.gateway.git_maintenance import GitRepository

NOBODY = "0123456789abcdef0123456789abcdef01234567"


def g(cwd, *args):
  return subprocess.run(["git", "-c", "user.name=t", "-c", "user.email=t@t", "-c", "protocol.file.allow=always", *args], cwd=cwd,
                        check=True, capture_output=True, text=True).stdout.strip()


def commit(repo, name, text, sub=None, message=None):
  (repo / name).write_text(text)
  if sub is not None:
    g(repo / "sub", "checkout", "-q", sub)
  g(repo, "add", "-A")
  g(repo, "commit", "-q", "-m", message or name)
  return g(repo, "rev-parse", "HEAD")


@pytest.fixture
def w(tmp_path, monkeypatch):
  """origin master: A (sub s1) -> B (sub s2); dev: A -> D (sub s2). running = clone on master at B, pusher = another clone."""
  monkeypatch.setenv("UPDATER_STAGING_ROOT", str(tmp_path / "safe_staging"))
  monkeypatch.setenv("GIT_CONFIG_COUNT", "1")
  monkeypatch.setenv("GIT_CONFIG_KEY_0", "protocol.file.allow")
  monkeypatch.setenv("GIT_CONFIG_VALUE_0", "always")
  sub = tmp_path / "subwork"
  sub.mkdir()
  g(sub, "init", "-q", "-b", "master")
  s1 = commit(sub, "s.txt", "s1\n")
  s2 = commit(sub, "s.txt", "s2\n")
  g(tmp_path, "clone", "-q", "--bare", str(sub), "sub.git")
  work = tmp_path / "work"
  work.mkdir()
  g(work, "init", "-q", "-b", "master")
  for name in ("launch_chffrplus.sh", "launch_openpilot.sh"):  # the guard the stage asks for (guard_gap)
    (work / name).write_bytes(Path(BASEDIR, name).read_bytes())
    (work / name).chmod(0o755)
  g(work, "submodule", "add", "-q", str(tmp_path / "sub.git"), "sub")
  a = commit(work, "a.txt", "1\n", sub=s1, message="A")
  b = commit(work, "a.txt", "2\n", sub=s2, message="B")
  g(work, "checkout", "-q", "-b", "dev", a)
  g(work, "submodule", "update", "-q")
  d = commit(work, "d.txt", "d\n", sub=s2, message="D")
  g(work, "checkout", "-q", "master")
  g(tmp_path, "clone", "-q", "--bare", str(work), "origin.git")
  origin = tmp_path / "origin.git"
  # like GitHub: any commit it holds by its number (also one no branch has any more), filtered fetches
  g(origin, "config", "uploadpack.allowAnySHA1InWant", "true")
  g(origin, "config", "uploadpack.allowFilter", "true")
  running = tmp_path / "running"
  g(tmp_path, "clone", "-q", "--branch", "master", str(origin), str(running))
  g(running, "submodule", "update", "-q", "--init")
  pusher = tmp_path / "pusher"
  g(tmp_path, "clone", "-q", "--branch", "master", str(origin), str(pusher))
  g(pusher, "submodule", "update", "-q", "--init")
  return SimpleNamespace(tmp=tmp_path, origin=origin, running=running, pusher=pusher, stage=tmp_path / "stage",
                         s1=s1, s2=s2, a=a, b=b, d=d)


def push(w, name, text, sub, *, base=None, force=False):
  """A new origin master commit from the pusher; base: on that commit (a force push when origin's head is not in its history)."""
  if base is not None:
    g(w.pusher, "reset", "-q", "--hard", base)
    g(w.pusher, "submodule", "update", "-q", "--force")
  new = commit(w.pusher, name, text, sub=sub)
  g(w.pusher, "push", "-q", *(["--force"] if force else []), "origin", "HEAD:master")
  return new


def side(w, branch, base, *, keep):
  """One pusher commit on ``branch`` from base, pushed to origin (keep False: the branch deleted again - origin holds it on no
  branch). The pusher is back on master."""
  g(w.pusher, "checkout", "-q", "-B", branch, base)
  g(w.pusher, "submodule", "update", "-q", "--force")
  new = commit(w.pusher, f"{branch}.txt", f"{branch}\n")
  g(w.pusher, "push", "-q", "origin", branch)
  if not keep:
    g(w.pusher, "push", "-q", "origin", f":{branch}")
  g(w.pusher, "checkout", "-q", "master")
  g(w.pusher, "submodule", "update", "-q", "--force")
  return new


def local_ahead(w):
  """A commit of the running folder only, an edit and a new file."""
  ahead = commit(w.running, "l.txt", "local\n")
  (w.running / "a.txt").write_text("edited\n")
  (w.running / "new.txt").write_text("new\n")
  return ahead


def scenario(w, case):
  """(operation, branch, commit picked or None for the head, commit expected, its submodule)."""
  if case == "behind":
    c = push(w, "c.txt", "c\n", w.s2)
    return "switch", "master", None, c, w.s2
  if case == "forced":
    x = push(w, "x.txt", "x\n", w.s1, base=w.a, force=True)
    assert subprocess.run(["git", "merge-base", "--is-ancestor", w.b, x], cwd=w.pusher).returncode == 1
    return "switch", "master", None, x, w.s1
  if case == "ahead":
    local_ahead(w)
    return "switch", "master", None, w.b, w.s2
  if case == "diverged":
    local_ahead(w)
    c = push(w, "c.txt", "c\n", w.s1)
    return "switch", "master", None, c, w.s1
  if case == "branch":
    return "switch", "dev", None, w.d, w.s2
  if case == "submodule back":
    return "reset", "master", w.a, w.a, w.s1
  if case == "force-pushed old":
    push(w, "x.txt", "x\n", w.s1, base=w.a, force=True)
    return "reset", "master", w.b, w.b, w.s2
  if case == "force-pushed old, fetched since":
    push(w, "x.txt", "x\n", w.s1, base=w.a, force=True)
    g(w.running, "fetch", "-q", "origin")  # the running folder's origin ref already moved: the old head only in its reflog
    return "reset", "master", w.b, w.b, w.s2
  # KOVA kova_gitforceb_1231 (janpoo 12/31 19:23:56 '1.B 2.B 승인' — 다른 가지·안 받은 옛 커밋도 그 커밋으로)
  if case == "another branch's head":  # ②B (kova_gitforce_1231 refused it)
    return "reset", "master", w.d, w.d, w.s2
  if case == "another branch's old, never fetched":  # ②B: origin feat A -> F1 -> F2, the running folder never fetched feat
    f1 = side(w, "feat", w.a, keep=True)
    g(w.pusher, "checkout", "-q", "feat")
    g(w.pusher, "submodule", "update", "-q", "--force")
    commit(w.pusher, "feat.txt", "f2\n")
    g(w.pusher, "push", "-q", "origin", "feat")
    return "reset", "master", f1, f1, w.s1
  if case == "force-pushed old, never had":  # ①B: origin master B -> C (never fetched here), then force-pushed (C out of it)
    c = push(w, "c.txt", "c\n", w.s2)
    push(w, "x.txt", "x\n", w.s1, base=w.a, force=True)
    assert subprocess.run(["git", "cat-file", "-e", c], cwd=w.running).returncode != 0
    return "reset", "master", c, c, w.s2
  raise AssertionError(case)


CASES = ["behind", "forced", "ahead", "diverged", "branch", "submodule back", "force-pushed old", "force-pushed old, fetched since",
         "another branch's head", "another branch's old, never fetched", "force-pushed old, never had"]


def refused(w, case):
  """(branch, commit) not on origin: only this folder's (on its branch, on no branch), nobody's."""
  if case == "this folder only":
    return "master", commit(w.running, "l.txt", "local\n")
  if case == "this folder, on no branch":
    lone = commit(w.running, "l.txt", "local\n")
    g(w.running, "reset", "-q", "--hard", "HEAD~1")
    return "master", lone
  return "master", NOBODY


REFUSED = ["this folder only", "this folder, on no branch", "nobody's"]


def exact(folder, want, branch, sub):
  assert g(folder, "rev-parse", "HEAD") == want
  assert g(folder, "symbolic-ref", "--short", "HEAD") == branch
  assert g(folder, "status", "--porcelain=v1", "--untracked-files=all", "--ignore-submodules=none") == ""
  assert g(folder / "sub", "rev-parse", "HEAD") == sub
  assert g(folder, "ls-tree", want, "sub").split()[2] == sub


def still(folder):
  """What a refusal leaves as it was: HEAD, branch, the tree (also new files), the submodule, the pin, the in-place change record."""
  return (g(folder, "rev-parse", "HEAD"), g(folder, "symbolic-ref", "--short", "HEAD"),
          g(folder, "status", "--porcelain=v1", "--untracked-files=all", "--ignore-submodules=none"),
          g(folder / "sub", "rev-parse", "HEAD"), link_switch.read_pin(folder), link_switch.read_previous(folder))


def link_change(w, operation, branch, picked):
  plan = GitRepository(str(w.running)).plan(operation, branch, picked)
  return plan, link_switch.switch(w.running, {key: plan[key] for key in PLAN_FIELDS})


def refused_everywhere(w, folder, picked, stage, *, plan_error=None):
  """KovaLink's preview, its change and kovaweb's preparation all refuse ``picked`` on master; nothing of ``folder`` changes."""
  before = still(folder)
  with pytest.raises(ValueError, match=plan_error):
    GitRepository(str(folder)).plan("reset", "master", picked)
  job = {"operation": "reset", "branch": "master", "commit": picked, "branchHead": w.b, "beforeHead": before[0], "beforeBranch": "master"}
  state = link_switch.switch(folder, job)
  assert (state["phase"], state["reason"]) == ("failed", "targetMissing"), state
  assert link_switch.read_state(folder)["reason"] == "targetMissing"
  state = git_stage.prepare(folder, {"branch": "master", "commit": picked}, r=stage)
  assert (state["phase"], state["reason"]) == ("failed", "targetMissing"), state
  assert git_stage.read_state(stage)["reason"] == "targetMissing"
  assert not (stage / git_stage.NEXT).exists() and not (stage / git_stage.TMP).exists()
  assert still(folder) == before


@pytest.mark.parametrize("case", CASES)
def test_kovalink_change_goes_to_that_commit_by_force(w, case):
  operation, branch, picked, want, sub = scenario(w, case)
  plan, state = link_change(w, operation, branch, picked)
  assert plan["commit"] == want
  assert state["phase"] == "staged", state
  exact(w.running, want, branch, sub)
  # pinned (no automatic update) only for a commit that is not the branch head, as before
  assert (link_switch.read_pin(w.running) is not None) == (want != g(w.origin, "rev-parse", f"refs/heads/{branch}"))


@pytest.mark.parametrize("case", CASES)
def test_kovaweb_prepare_goes_to_that_commit_by_force(w, case):
  _operation, branch, picked, want, sub = scenario(w, case)
  state = git_stage.prepare(w.running, {"branch": branch, "commit": picked}, r=w.stage)
  assert (state["phase"], state["commit"]) == ("ready", want), state
  exact(w.stage / git_stage.NEXT, want, branch, sub)
  assert state["pinned"] is (want != g(w.origin, "rev-parse", f"refs/heads/{branch}"))


@pytest.mark.parametrize("case", REFUSED)
def test_a_commit_not_on_origin_is_still_refused(w, case):
  branch, picked = refused(w, case)
  assert branch == "master"
  refused_everywhere(w, w.running, picked, w.stage)


def test_a_commit_of_the_folder_an_earlier_stage_came_from_is_refused(w):
  # kovaweb prepares from a clone of the running folder: the new folder's origin refs and reflog carry that folder's local values
  # (its own master commit as the old value of the fetch line, its own branch as an origin ref) - not fetched from origin
  local = commit(w.running, "l.txt", "local\n")
  g(w.running, "checkout", "-q", "-b", "mywork")
  mine = commit(w.running, "m.txt", "mine\n")
  g(w.running, "checkout", "-q", "master")
  state = git_stage.prepare(w.running, {"branch": "master", "commit": None}, r=w.stage)
  assert (state["phase"], state["commit"]) == ("ready", w.b), state
  booted = w.stage / git_stage.NEXT  # the folder the next boot runs
  assert local in (booted / ".git" / "logs" / "refs" / "remotes" / "origin" / "master").read_text()
  assert g(booted, "rev-parse", "refs/remotes/origin/mywork") == mine
  for n, picked in enumerate((local, mine)):
    refused_everywhere(w, booted, picked, w.tmp / f"stage{n}")


def unseen(w):
  """Two commits origin holds on no branch: fresh - never in the running folder (pushed on a branch since deleted) - and old - the
  running folder's head a force push removed (here by its clone; the fetch since wrote it as the old value only). The running folder
  runs a local commit."""
  fresh = side(w, "gone", w.b, keep=False)
  push(w, "x.txt", "x\n", w.s1, base=w.a, force=True)
  g(w.running, "fetch", "-q", "origin")
  commit(w.running, "l.txt", "local\n")
  assert subprocess.run(["git", "cat-file", "-e", fresh], cwd=w.running).returncode != 0
  return fresh, w.b


def test_refused_when_origin_does_not_give_it_by_its_number(w, monkeypatch):
  fresh, old = unseen(w)
  g(w.origin, "config", "uploadpack.allowAnySHA1InWant", "false")
  # protocol v2 gives any object the server holds; v0 asks that setting (unadvertised object: no)
  monkeypatch.setenv("GIT_CONFIG_COUNT", "2")
  monkeypatch.setenv("GIT_CONFIG_KEY_1", "protocol.version")
  monkeypatch.setenv("GIT_CONFIG_VALUE_1", "0")
  refused_everywhere(w, w.running, fresh, w.tmp / "stage0", plan_error="invalid reset commit")
  refused_everywhere(w, w.running, old, w.tmp / "stage1", plan_error="outside the selected origin history")


def test_refused_when_fetching_it_by_its_number_fails(w, monkeypatch):
  fresh, old = unseen(w)
  # origin's upload-pack cannot pack (a protected global setting the local upload-pack reads); the branch fetches need no pack
  config = w.tmp / "gitconfig"
  config.write_text("[uploadpack]\n\tpackObjectsHook = false\n")
  home = Path.home() / ".gitconfig"
  if home.is_file():
    config.write_text(config.read_text() + f"[include]\n\tpath = {home}\n")
  monkeypatch.setenv("GIT_CONFIG_GLOBAL", str(config))
  refused_everywhere(w, w.running, fresh, w.tmp / "stage0", plan_error="invalid reset commit")
  refused_everywhere(w, w.running, old, w.tmp / "stage1", plan_error="outside the selected origin history")


def test_refused_when_fetching_it_by_its_number_takes_too_long(w, monkeypatch):
  fresh, old = unseen(w)
  real, limits = link_switch.git, []

  def slow(repo, *args, timeout=link_switch.STEP_TIMEOUT, check=True):
    if args and args[0] == "fetch" and (fresh in args or old in args):
      limits.append(timeout)
      raise subprocess.TimeoutExpired(["git", *args], timeout)
    return real(repo, *args, timeout=timeout, check=check)
  monkeypatch.setattr(link_switch, "git", slow)
  for n, picked in enumerate((fresh, old)):
    del limits[:]
    refused_everywhere(w, w.running, picked, w.tmp / f"stage{n}")
    # within each way's own time: what is left of the preview, the fetch time of the change and of the preparation
    assert len(limits) == 3 and 0 < limits[0] <= git_maintenance.PREVIEW_TIMEOUT, limits
    assert all(0 < t <= link_switch.FETCH_TIMEOUT for t in limits[1:]), limits


def test_a_shortened_number_is_refused_as_before(w):
  # KovaLink and kovaweb send the 40-hex commit (git_maintenance.plan, link_switch.switch, kovaweb git.py and its page): a shorter
  # one is refused at the door - also one this folder resolves - and nothing is fetched by it
  never = push(w, "c.txt", "c\n", w.s2)
  for n, short in enumerate((w.d[:12], never[:12])):
    before = still(w.running)
    with pytest.raises(ValueError, match="invalid switch/reset request"):
      GitRepository(str(w.running)).plan("reset", "master", short)
    job = {"operation": "reset", "branch": "master", "commit": short, "branchHead": w.b, "beforeHead": w.b, "beforeBranch": "master"}
    assert link_switch.switch(w.running, job)["reason"] == "invalidTarget"
    stage = w.tmp / f"stage{n}"
    assert git_stage.prepare(w.running, {"branch": "master", "commit": short}, r=stage)["reason"] == "invalidTarget"
    assert still(w.running) == before and not (stage / git_stage.NEXT).exists()
  assert subprocess.run(["git", "cat-file", "-e", never], cwd=w.running).returncode != 0


def test_a_head_force_pushed_after_the_preview_still_goes_to_the_previewed_commit(w):
  # KovaLink previewed (and its digest holds) the head B; origin is force-pushed (B out of its history) before the change runs:
  # the change still goes to B, the commit that was shown
  local_ahead(w)
  plan = GitRepository(str(w.running)).plan("switch", "master", None)
  assert plan["commit"] == w.b
  push(w, "x.txt", "x\n", w.s1, base=w.a, force=True)
  state = link_switch.switch(w.running, {key: plan[key] for key in PLAN_FIELDS})
  assert state["phase"] == "staged", state
  exact(w.running, w.b, "master", w.s2)

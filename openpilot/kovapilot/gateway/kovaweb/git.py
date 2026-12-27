"""kovaweb Git (kova_kovaweb_1216 [전달 ③], janpoo 12/16 09:06 'git의 경우는 교체 후 재부팅해야 적용되니, 이것도 주행중에 가능하게 해도되').

The page lists origin's branches (git ls-remote: nothing written in the running folder), shows the running commit and the
stage (gateway/git_stage.py), and starts a preparation of the picked branch head or an older commit of it - at any vehicle
state, outside the running folder, for the next boot. Nothing here restarts or reboots; the restart button is its own part.
KOVA: 웹 Git = 고른 판을 밖에 준비(주행 중 됨), 다음 재부팅 때 바뀜.
"""
from __future__ import annotations

import asyncio
import os
import re
import subprocess
from pathlib import Path

from aiohttp import web

from openpilot.kovapilot.gateway import git_stage, link_switch
from openpilot.kovapilot.gateway.kovaweb.app import answer, error, read_json, session_secret

BRANCH = re.compile(r"[A-Za-z0-9][A-Za-z0-9._/-]{0,199}")
LS_REMOTE_TIMEOUT = 10


def remote_branches(repo) -> list[dict]:
  out = subprocess.run(["git", "--no-optional-locks", "ls-remote", "--heads", "origin"], cwd=repo, capture_output=True, text=True,
                       timeout=LS_REMOTE_TIMEOUT, check=True, env={**os.environ, "GIT_TERMINAL_PROMPT": "0"}).stdout
  rows = []
  for line in out.splitlines():
    sha, _, ref = line.partition("\t")
    if ref.startswith("refs/heads/") and link_switch.SHA.fullmatch(sha):
      rows.append({"name": ref[len("refs/heads/"):], "commit": sha})
  return rows[:256]


def local_branches(repo) -> list[dict]:
  """Already-fetched refs only: no network, fetch or credential helper for anonymous reads."""
  try:
    out = subprocess.run(["git", "--no-optional-locks", "for-each-ref", "--count=256",
                          "--format=%(refname:strip=3)%09%(objectname)%09%(symref)", "refs/remotes/origin/"],
                         cwd=repo, capture_output=True, text=True, timeout=LS_REMOTE_TIMEOUT, check=True).stdout
  except (OSError, subprocess.SubprocessError):
    return []
  rows = []
  for line in out.splitlines():
    fields = line.split("\t")
    if len(fields) == 3 and not fields[2] and link_switch.SHA.fullmatch(fields[1]):
      rows.append({"name": fields[0], "commit": fields[1]})
  return rows


def git_part(repo, *, stage_root=None, spawn=git_stage.spawn, ls_remote=None):
  repo = Path(repo)
  stage = Path(stage_root) if stage_root is not None else git_stage.root()
  cache: dict = {"branches": None, "error": None}

  def document(refresh: bool) -> dict:
    if refresh or cache["branches"] is None:
      try:
        cache["branches"], cache["error"] = (ls_remote or (lambda: remote_branches(repo)))(), None
      except (subprocess.SubprocessError, OSError) as exc:
        cache["error"] = type(exc).__name__
    try:
      commit, branch = link_switch.checkout(repo)
    except (subprocess.SubprocessError, OSError):
      commit = branch = None
    return {"current": {"commit": commit, "branch": branch, "pinned": link_switch.read_pin(repo) is not None},
            "stage": git_stage.status(stage), "branches": cache["branches"] or [], "branchesError": cache["error"]}

  async def get_git(request: web.Request) -> web.Response:
    if session_secret(request) is None:
      # No anonymous remote requests or credential-helper execution, even with ?branches=1.
      def local_document():
        try:
          commit, branch = link_switch.checkout(repo)
        except (subprocess.SubprocessError, OSError):
          commit = branch = None
        state = git_stage.status(stage)
        return {"current": {"commit": commit, "branch": branch},
                "stage": {k: state[k] for k in ("phase", "reason", "branch", "commit") if k in state},
                "branches": local_branches(repo), "branchesError": None}
      return answer(await asyncio.to_thread(local_document))
    return answer(await asyncio.to_thread(document, request.query.get("branches") == "1"))

  async def prepare(request: web.Request) -> web.Response:
    body = await read_json(request)
    branch, commit = body.get("branch"), body.get("commit")
    if (set(body) - {"branch", "commit"} or not isinstance(branch, str) or BRANCH.fullmatch(branch) is None or ".." in branch or
        (commit is not None and (not isinstance(commit, str) or link_switch.SHA.fullmatch(commit) is None))):
      return error(400, "invalid_git_request", "expected an origin branch and, for an older version, its 40-hex commit")
    if git_stage.status(stage).get("phase") == "preparing":
      return error(409, "git_busy", "a version is being prepared")
    started = await asyncio.to_thread(spawn, repo, {"branch": branch, "commit": commit}, r=stage)
    if started is None:
      return error(409, "git_busy", "a version is being prepared")
    return answer(await asyncio.to_thread(document, False))

  async def cancel(request: web.Request) -> web.Response:
    await read_json(request)
    # KOVA kovaweb_1216 Git 통합(부모 12/16): 취소 답을 그대로 넘김 — 받았는지는 git_stage.cancel 만 앎(상태를 다시 읽으면 준비 중 취소도
    # 'preparing' 으로만 보임). cancelRequested: 준비 중 취소를 받음(그 판은 다음 부팅에 안 들어감) · cancelDeferred 'busy': 못 받음(다시).
    reply = await asyncio.to_thread(git_stage.cancel, stage) or {}
    doc = await asyncio.to_thread(document, False)
    doc["cancel"] = {"cancelRequested": reply.get("cancelRequested") is True, "cancelDeferred": reply.get("cancelDeferred")}
    return answer(doc)

  def attach(app: web.Application):
    app.router.add_get("/api/git", get_git)
    app.router.add_post("/api/git/prepare", prepare)
    app.router.add_post("/api/git/cancel", cancel)
    return "git", None
  return attach

import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import notes


class ReleaseNotesTest(unittest.TestCase):
  def test_summary(self):
    titles = ["fix: 부팅 오류 수정\n\nFix boot issues", "부팅 오류 수정", "화면 표시 변경 @everyone"]
    text, _ = notes.render(titles, 5, "", "a"*40, "b"*40)
    self.assertEqual(text.count("부팅 오류 수정"), 1)
    self.assertIn("화면과 알림", text)
    self.assertIn("커밋 5개", text)
    self.assertNotIn("@", text)

  def test_limit(self):
    changes = [f"{topic} {i} " + "🚗"*200 for topic in notes.TOPICS for i in range(10)]
    text, detail = notes.render(changes, 60, "", "a"*40, "b"*40)
    self.assertLessEqual(len(text.encode("utf-16-le")), 4000)
    self.assertIn("기타 변경 9", detail)

  def test_no_silent_omissions(self):
    titles = [f"화면 표시 변경 {i}" for i in range(7)]
    text, file = notes.render(titles, 7, "", "a"*40, "b"*40)
    self.assertIsNone(file)
    for title in titles:
      self.assertIn(title, text)

  @patch("notes.github")
  def test_cursor(self, api):
    api.return_value = []
    with self.assertRaises(SystemExit):
      notes.baseline()
    api.return_value = [{"ref": "refs/heads/" + notes.CURSOR, "object": {"sha": "d"*40}}]
    self.assertEqual(notes.baseline(), "d"*40)

  @patch("notes.baseline", return_value="b"*40)
  @patch("notes.summarize", return_value=("preview", None))
  @patch("notes.git", return_value="b"*40)
  def test_failed_previous_push_and_retry(self, git, summary, base):
    with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, GITHUB_EVENT_NAME="push", GITHUB_RUN_ATTEMPT="1",
        GITHUB_SHA="d"*40, BEFORE="c"*40, GITHUB_STEP_SUMMARY=tmp+"/summary", GITHUB_ENV=tmp+"/env", RUNNER_TEMP=tmp):
      notes.prepare()
      summary.assert_called_once_with("b"*40, "d"*40)
      base.return_value = "d"*40
      notes.prepare()
      summary.assert_called_once()
      os.environ["GITHUB_EVENT_NAME"] = "workflow_dispatch"
      os.environ["AFTER"] = "e"*40
      notes.prepare()
      self.assertEqual(Path(tmp, "env").read_text(), "PUBLISH_NOTES=yes\n")

  @patch("notes.record_success")
  @patch("notes.baseline", return_value="a"*40)
  @patch("notes.request")
  def test_delivery(self, api, baseline, record):
    with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, GITHUB_EVENT_NAME="workflow_dispatch",
        DISCORD_WEBHOOK="https://discord.com/api/webhooks/123/test", GITHUB_REF="refs/heads/release", RUNNER_TEMP=tmp, GITHUB_OUTPUT=tmp+"/output", GITHUB_SHA="b"*40):
      hook = {"type": 1, "channel_id": notes.CHANNEL, "id": "1", "name": notes.PRODUCT + " Release"}
      api.return_value = hook
      notes.discord(False)
      with self.assertRaises(SystemExit):
        notes.discord(True)
      os.environ["GITHUB_EVENT_NAME"] = "push"
      Path(tmp, "notes.json").write_text(notes.json.dumps(dict(before="a"*40, after="b"*40, content="test", attachment=None)))
      api.side_effect = [dict(hook, channel_id="wrong"), hook, dict(hook, id=""), hook, hook]
      for _ in range(2):
        with self.assertRaises(SystemExit):
          notes.discord(True)
        record.assert_not_called()
      notes.discord(True)
      self.assertIn("delivered=" + "b"*40, Path(tmp, "output").read_text())
      with patch("notes.git", return_value="a"*40):
        notes.checkpoint_for("b"*40)
      record.assert_called_once_with("b"*40)
      self.assertEqual(api.call_args.kwargs["payload"], {"content": "test", "allowed_mentions": {"parse": []}})
      self.assertTrue(api.call_args.args[0].endswith("?wait=true"))

  @patch("notes.request")
  def test_dependency(self, api):
    with patch("notes.modules", side_effect=[{"dbc": "1"*40}, {"dbc": "2"*40}]), \
         patch("notes.module_repo", return_value="janpoo6427/kovapilot-opendbc"), \
         patch("notes.git", side_effect=["", "", "1"*40, "팰리세이드 카메라 펌웨어 인식 추가\n조향 경고 수정"]):
      changes, links = notes.dependency_changes("a"*40, "b"*40)
    self.assertEqual(len(changes), 2)
    self.assertIn("kovapilot-opendbc/compare/", links[0])
    api.assert_not_called()

  @patch("notes.github")
  def test_forward_only(self, api):
    target = {"object": {"sha": "e"*40}}
    api.return_value = target
    notes.record_success("e"*40)
    self.assertEqual(api.call_args.args[0], "git/refs/heads/" + notes.CURSOR)
    self.assertEqual(api.call_args.args[2], "PATCH")
    self.assertFalse(api.call_args.args[1]["force"])

  @patch("notes.github")
  def test_confirmed_before_checkpoint_failure(self, api):
    with patch.dict(os.environ, GITHUB_RUN_ATTEMPT="2", GITHUB_RUN_ID="11"):
      for state in ("failure", "success"):
        api.return_value = {"jobs": [{"steps": [{"name": "Post release notes", "conclusion": state}]}]}
        self.assertEqual(notes.confirmed_on_retry(), state == "success")

  @patch("notes.urlopen")
  def test_long_discord_attachment(self, send):
    send.return_value.__enter__.return_value.read.return_value = b'{"id":"1"}'
    notes.request("https://discord.com/api/webhooks/123/test", payload={"content": "summary"}, attachment="full list")
    req = send.call_args.args[0]
    self.assertIn("multipart/form-data", req.get_header("Content-type"))
    self.assertIn(b"\r\n\r\nfull list\r\n", req.data)

  @patch("notes.git")
  def test_new_and_removed_modules(self, git):
    with patch("notes.modules", side_effect=[{"old": "1"*40}, {"new": "2"*40}]), patch("notes.module_repo", return_value="owner/lib"):
      titles, links = notes.dependency_changes("a"*40, "b"*40)
    self.assertEqual(len(links), 2)
    self.assertEqual(set(titles), {"lib 의존성 추가", "lib 의존성 제거"})
    git.assert_not_called()

  @patch("notes.baseline", return_value="d"*40)
  @patch("notes.git", return_value="b"*40)
  @patch("notes.summarize")
  def test_out_of_order(self, summary, git, base):
    with patch.dict(os.environ, GITHUB_EVENT_NAME="push", GITHUB_SHA="b"*40):
      notes.prepare()
      summary.assert_not_called()

  @patch("notes.git", return_value="a"*40)
  @patch("notes.module_repo", return_value="owner/lib")
  @patch("notes.modules", side_effect=[{"module": "1"*40}, {"module": "2"*40}])
  def test_submodule_failure_blocks_delivery(self, modules, repo, git):
    git.side_effect = ["", notes.subprocess.CalledProcessError(1, "git fetch")]
    with self.assertRaises(notes.subprocess.CalledProcessError):
      notes.dependency_changes("a"*40, "b"*40)

  def test_same_prefix_distinct_changes(self):
    changes = ["화면 표시 방식 개선", "화면 표시 방식 복구", "화면 표시 방식 추가", "화면 표시 방식 개선"]
    text, _ = notes.render(changes, 4, "", "a"*40, "b"*40)
    for title in set(changes):
      self.assertEqual(text.count(title), 1)

  @patch("notes.baseline", return_value="a"*40)
  @patch("notes.record_success")
  @patch("notes.confirmed_on_retry", return_value=True)
  @patch("notes.git", return_value="a"*40)
  @patch("notes.summarize")
  def test_repair_only(self, summary, git, confirmed, record, baseline):
    with patch.dict(os.environ, GITHUB_EVENT_NAME="push", GITHUB_SHA="b"*40, GITHUB_REF="refs/heads/release"):
      notes.prepare()
      record.assert_called_once_with("b"*40)
      summary.assert_not_called()

  @patch("notes.git", return_value="a"*40)
  @patch("notes.module_repo", side_effect=["fork/lib", "upstream/lib"])
  @patch("notes.modules", side_effect=[{"lib": "1"*40}, {"lib": "2"*40}])
  def test_module_fork(self, modules, repo, git):
    git.side_effect = ["", "", "", "1"*40, "화면 표시 개선"]
    titles, links = notes.dependency_changes("a"*40, "b"*40)
    self.assertIn("https://github.com/upstream/lib.git", git.call_args_list[1].args)
    self.assertIn("https://github.com/fork/lib.git", git.call_args_list[2].args)
    self.assertIn("화면 표시 개선", titles[-1])
    self.assertIn("fork/lib/compare", links[0])

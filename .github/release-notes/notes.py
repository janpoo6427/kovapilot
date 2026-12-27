"""Publish changes since the last confirmed Discord message. Manual runs only preview."""
import json
import os
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

REPO = "janpoo6427/kovapilot"
CHANNEL = "1583796266242932896"
PRODUCT = "KovaPilot"
CURSOR = "automation/discord-last-published"
TOPICS = {
  "차량 인식과 레이더": r"레이더|차량 인식|차량 모델|카메라 펌웨어|radar|fingerprint|firmware",
  "모델과 주행 경로": r"모델(?:로|을| 넘| 전환| 교체| 경로| 실행| 전환| 준비| 일꾼)|modeld|경로 계획|모델 로딩",
  "원격 연결과 영상": r"원격|스트리밍|영상|WebRTC|조감|게이트웨이|kovaweb|코바웹|Tailscale|VPN",
  "출발과 정지": r"따라 출발|정차|재출발|앞차 출발|다가감|standstill|stop.?go",
  "개발과 검증": r"^(?:시험|테스트|문서|lint|ruff|ci|docs?|tests?|fixup!|squash!)\b|^Discord 공지",
  "설치와 업데이트": r"부팅|설치|업데이트|플래시|\b(?:agnos|lfs|install|boot|updater)\b",
  "조향과 차로 유지": r"조향|차로 변경|차선|LKA|LFA|steer|lane.keep",
  "크루즈와 가감속": r"크루즈|추종|가속|감속|방지턱|제한속도|정차|재출발|cruise|accel|brak",
  "연결과 설정": r"kovaweb|kovalink|코바링크|등록|연결|로그인|설정 메뉴|페어링",
  "차량별 지원": r"테슬라|기아|현대|팰리세이드|아이오닉|폭스바겐|모델 Y|tesla|hyundai|volkswagen|kia\b",
  "화면과 알림": r"화면|표시|아이콘|경고|알림|계기판|\b(?:hud|ui|display)\b",
  "주행 보조": r"조향|차선|감속|가속|주행|레이더|속도|크루즈|내비|추종|radar|cruise|steer",
  "기타 변경": r".",
}


def request(url, headers=None, payload=None, *, method=None, attachment=None):
  body = json.dumps(payload).encode() if payload else None
  content_type = "application/json"
  if attachment:
    boundary = os.urandom(20).hex()
    content_type = "multipart/form-data; boundary=" + boundary
    body = (f'--{boundary}\r\nContent-Disposition: form-data; name="payload_json"\r\nContent-Type: application/json\r\n\r\n'.encode()
            + body + f'\r\n--{boundary}\r\nContent-Disposition: form-data; name="files[0]"; filename="release-notes.txt"\r\n'
            'Content-Type: text/plain; charset=utf-8\r\n\r\n'.encode() + attachment.encode() + f'\r\n--{boundary}--\r\n'.encode())
  req = Request(url, data=body, method=method, headers={"User-Agent": "KovaPilot-Release/1.0", "Content-Type": content_type, **(headers or {})})
  for attempt in range(3):
    try:
      with urlopen(req, timeout=25) as result:
        return json.load(result)
    except HTTPError as exc:
      if exc.code == 429 and attempt < 2:
        time.sleep(min(30, float(exc.headers.get("Retry-After", "3"))))
        continue
      raise SystemExit(f"Request to {req.host} failed (HTTP {exc.code})") from None
    except (OSError, ValueError):
      raise SystemExit(f"Request to {req.host} failed. Check the destination before retrying.") from None


def github(path, payload=None, method=None):
  return request(f"https://api.github.com/repos/{REPO}/{path}", {"Authorization": "Bearer " + os.environ["GH_TOKEN"]},
                 payload, method=method)


def subjects(before, after):
  titles = git("log", "--reverse", "--no-merges", "--format=%s", f"{before}..{after}", "--", ".", ":!.github/release-notes/**",
               ":!.github/workflows/discord-release-notes.yml").splitlines()
  return titles, ""


def git(*args, cwd=None):
  return subprocess.check_output(["git", *args], cwd=cwd, text=True).strip()


def modules(ref):
  # Read gitlinks from each snapshot, including paths outside the sparse checkout.
  links = {}
  for record in git("ls-tree", "-rz", ref).split("\0"):
    if record.startswith("160000 "):
      meta, path = record.split("\t", 1)
      links[path] = meta.split()[2]
  return links


def module_repo(ref, path):
  config = git("config", "--blob", f"{ref}:.gitmodules", "--get-regexp", r"^submodule\..*\.path$")
  key = next(line.split(" ", 1)[0] for line in config.splitlines() if line.partition(" ")[2] == path)
  url = git("config", "--blob", f"{ref}:.gitmodules", "--get", key[:-4] + "url")
  url = re.sub(r"^(?:https://github\.com/|\.\./\.\./)", "", url).removesuffix(".git")
  if not re.fullmatch(r"[\w-]+/[\w.-]+", url) or ".." in url:
    raise SystemExit("Unsupported submodule URL")
  return url


def dependency_changes(before, after):
  old, new = modules(before), modules(after)
  titles, links = [], []
  for path in sorted(old.keys() | new.keys()):
    start, end = old.get(path), new.get(path)
    if start == end:
      continue
    repo = module_repo(after if end else before, path)
    name = repo.split("/")[-1].removeprefix("kovapilot-")
    web = f"https://github.com/{repo}"
    previous_repo = module_repo(before, path) if start else None
    if not start or not end:
      action = "추가" if not start else "제거"
      titles.append(f"{name} 의존성 {action}")
      links.append(f"[{name} {action}](<{web}/tree/{end or start}>)")
      continue
    # Fetch only the two pinned histories, without checking out or running third-party code.
    with tempfile.TemporaryDirectory() as tmp:
      git("init", "-q", tmp)
      if previous_repo != repo:
        titles.append(f"{name} 소스 저장소 변경 ({previous_repo} → {repo})")
        git("fetch", "--quiet", "--no-tags", "--filter=tree:0", f"https://github.com/{previous_repo}.git", start, cwd=tmp)
      pins = [start, end] if previous_repo == repo else [end]
      git("fetch", "--quiet", "--no-tags", "--filter=tree:0", web + ".git", *pins, cwd=tmp)
      span = f"{start}..{end}"
      if git("merge-base", start, end, cwd=tmp) != start:
        titles.append(f"{name} 기준 버전 변경 · 되돌린 변경 포함")
      changes = git("log", "--no-merges", "--reverse", "--format=%s", span, cwd=tmp).splitlines()
      if not changes:
        titles.append(f"{name} 버전 변경 ({start[:8]} → {end[:8]})")
      for subject in changes:
        titles.append(f"{name} · {subject}")
      links.append(f"[{name} 변경 보기](<{web}/compare/{start}...{end}>)")
  return titles, links


def summarize(before, after):
  if not all(re.fullmatch("[a-f0-9]{40}", sha) for sha in (before, after)):
    raise SystemExit("Expected two full commit hashes")
  if before == after or git("merge-base", before, after) != before:
    raise SystemExit("Expected a forward release update")
  span = f"{before}..{after}"
  count = int(git("rev-list", "--count", span))
  titles, version = subjects(before, after)
  internal, links = dependency_changes(before, after)
  if not titles and not internal and not links:
    return "", None
  return render(internal + titles, count, version, before, after, links)


def headline(message):
  title = message.strip().split("\n", 1)[0]
  title = re.split(r"\s*(?:장푸님|janpoo(?:6427)?\b|[가-힣]{2,6}님\s*\d{1,2}/\d{1,2})", title, maxsplit=1, flags=re.I)[0].rstrip(" (·—-")
  title = re.sub(r"\((?:release|master)[^)]{0,30}(?:얹음|반영|적용)\)$", "", title)
  title = re.sub(r"[:：]\s*opendbc(?:_repo)?\s*(?:올림|갱신|핀).*$", "", title, flags=re.I)
  title = re.sub(r"\s+\(\d{1,2}/\d{1,2}\s+\d{1,2}:\d{2}.*$", "", title)
  title = re.sub(r"\s*\([^()]*(?:님|\d{1,2}/\d{1,2} \d{1,2}:)[^()]*\)", "", title)
  title = re.sub(r"\s*(?:\(?(?:master|release)(?:·master)? (?:얹음|반영)\)?)$", "", title)
  title = re.sub(r"\s*\(\s*\d{3,6}\s*\)$", "", title)
  title = re.sub(r"^(?:feat|fix|refactor|perf|chore)(?:\([^)]*\))?!?:\s*", "", title, flags=re.IGNORECASE)
  title = re.sub(r"\s*\(release[^)]*(?:얹음|반영|적용)\)\s*$", "", title, flags=re.I)
  title = re.sub(r"[^\s@]+@[^\s@]+\.[^\s@]+", "", title)
  title = re.sub(r"https?://\S+|[a-f0-9]{8,40}|\b\d{15,}\b", "", title)
  title = re.sub(r"[@<>\x00-\x1f\x7f*\x60|\\\[\]#]|~{2,}", " ", title)
  title = re.sub(r"\s*\((?:release|master)[^)]*\)$", "", title)
  if "조향" in title and "차로 변경 보조 점검" in title and "현대" in title and "기아" in title:
    if re.search("고침|고쳤|수정|해결", title) or ("CAN-FD" in title and "MDPS" in title and "요청대로" in title):
      return "현대·기아 일부 차량에서 콤마 조향 중 뜨던 ‘차로 변경 보조 점검’ 경고를 수정했습니다."
  title = re.sub(r"^(.+?) (국내|해외) (전방 |후방 )?카메라 펌웨어 (?:인식 )?(?:한 줄 )?더함.*$",
                 r"\1 \2 \3카메라 펌웨어 인식 추가", title)
  title = re.sub(r"\s*\((?:kova_[a-zA-Z0-9_]+|(?:master|release)[^)]*|[①-⑳][^)]*)\)", "", title)
  title = re.sub(r"\b[A-HJ-NPR-Z0-9]{17}\b", "", title)
  return " ".join(title.split())


def render(changes, count, version, before, after, links=()):
  groups = {topic: [] for topic in TOPICS}
  seen = set()
  module_titles = set()
  for change in changes:
    source, sep, subject = change.partition(" · ")
    module = bool(sep and re.fullmatch(r"[\w.-]+", source) and any(link.startswith(f"[{source} 변경 보기]") for link in links))
    change_text = subject if module else change
    title = headline(change_text.removesuffix(f" ({version})") if version else change_text)
    if module and source == "tinygrad" and re.search("[가-힣]", title) is None:
      title = "tinygrad 연산 라이브러리 변경 반영"
    if not title or title in seen:
      continue
    # Keep the more specific module wording when a parent just repeats the same feature.
    if not module and "카메라 펌웨어" in title and re.sub(r"^(?:현대|기아) |(?:전방|전면) ", "", title) in module_titles:
      continue
    seen.add(title)
    if module:
      module_titles.add(re.sub(r"^(?:현대|기아) |(?:전방|전면) ", "", title))
    if re.search(r"^(?:시험|테스트|문서|lint|ruff|ci|docs?|tests?)\b|^옛 시험|^시험 핀|^검증:", title, re.I):
      topic = "개발과 검증"
    else:
      topic = next(name for name, pattern in TOPICS.items() if re.search(pattern, title, re.I))
    groups[topic].append(f"{title} ({source})" if module else title)

  label = f" {version}" if version else ""
  header = f"## {PRODUCT}{label} 업데이트 · {after[:8]}"
  footer = [*links, f"[전체 변경 보기 · 커밋 {count}개](<https://github.com/{REPO}/compare/{before}...{after}>)"]
  sections = [header]
  for topic, items in groups.items():
    if items:
      sections.append(f"**{topic}**\n" + "\n".join("- " + line for line in items))
  if not seen:
    sections.append("브랜치 병합 내용을 전체 변경 내역에서 확인하세요.")
  content = "\n\n".join([*sections, *footer])
  if len(content.encode("utf-16-le")) <= 4000:
    return content, None
  # One webhook message even for large releases. Keep all feature lines in the attachment.
  counts = [f"- {topic} · {len(items)}건" for topic, items in groups.items() if items]
  short = "\n".join([header, "", *counts, "", "기능별 상세 변경은 첨부 파일에서 확인하세요.", *footer])
  for topic, items in groups.items():
    if not items or topic == "개발과 검증":
      continue
    examples = [item for item in reversed(items) if re.search("[가-힣]", item)]
    example = min(examples or items, key=lambda s: (not re.search("추가|개선|고침|수정|복구|지원|최저 속도|변경|완화", s), len(s) > 90))
    candidate = short.replace(f"- {topic} · {len(items)}건", f"**{topic}** ({len(items)}건)\n- {example}", 1)
    if len(candidate.encode("utf-16-le")) <= 4000:
      short = candidate
  if len(short.encode("utf-16-le")) > 4000:
    short = "\n".join([header, *counts, footer[-1]])
  return short, content


def baseline():
  ref = github("git/matching-refs/heads/" + CURSOR)
  for item in ref:
    if item["ref"] == "refs/heads/" + CURSOR:
      return item["object"]["sha"]
  raise SystemExit("Missing publication checkpoint. Restore it from the last confirmed Discord comparison link.")


def confirmed_on_retry():
  if os.environ["GITHUB_RUN_ATTEMPT"] == "1":
    return False
  path = f"actions/runs/{os.environ['GITHUB_RUN_ID']}/jobs?filter=all&per_page=100"
  return any(step["name"] == "Post release notes" and step["conclusion"] == "success"
             for job in github(path)["jobs"] for step in job.get("steps", []))


def prepare():
  push = os.environ["GITHUB_EVENT_NAME"] == "push"
  before = baseline() if push else (os.getenv("BEFORE") or baseline())
  after = os.environ["GITHUB_SHA"] if push else (os.getenv("AFTER") or os.environ["GITHUB_SHA"])
  if before == after:
    print("Already published")
    return
  if not all(re.fullmatch("[0-9a-f]{40}", sha) for sha in (before, after)):
    raise SystemExit("Invalid release SHA")
  if push and git("merge-base", before, after) == after:
    print("Superseded by a published release")
    return
  if push and confirmed_on_retry():
    checkpoint_for(after)
    return
  content, attachment = summarize(before, after)
  if not content:
    print("No reportable changes")
    return
  Path(os.environ["GITHUB_STEP_SUMMARY"]).write_text((attachment or content) + "\n", encoding="utf-8")
  if push:
    packet = dict(before=before, after=after, content=content, attachment=attachment)
    Path(os.environ["RUNNER_TEMP"], "notes.json").write_text(json.dumps(packet), encoding="utf-8")
    with open(os.environ["GITHUB_ENV"], "a", encoding="utf-8") as env:
      env.write("PUBLISH_NOTES=yes\n")


def record_success(after):
  ref = "heads/" + CURSOR
  result = github("git/refs/" + ref, {"sha": after, "force": False}, "PATCH")
  if result["object"]["sha"] != after:
    raise SystemExit("Check Discord delivery before retrying the cursor update")


def discord(publish):
  url = os.environ["DISCORD_WEBHOOK"].strip()
  if not re.fullmatch(r"https://discord\.com/api/(?:v\d+/)?webhooks/\d+/[\w-]+", url):
    raise SystemExit("Missing or malformed Discord webhook")
  hook = request(url)
  if hook["channel_id"] != CHANNEL or hook["type"] != 1 or hook["name"] != PRODUCT + " Release":
    raise SystemExit("Unexpected Discord webhook destination")
  print("Verified #updates")
  if not publish:
    return
  if os.environ["GITHUB_EVENT_NAME"] != "push" or os.environ["GITHUB_REF"] != "refs/heads/release":
    raise SystemExit("Publishing requires a release push")
  packet = json.loads(Path(os.environ["RUNNER_TEMP"], "notes.json").read_text())
  before, after = packet["before"], packet["after"]
  if after != os.environ["GITHUB_SHA"] or before != baseline():
    raise SystemExit("Publication range changed")
  payload = {"content": packet["content"], "allowed_mentions": {"parse": []}}
  message = request(url + "?wait=true", payload=payload, attachment=packet["attachment"])
  if message["channel_id"] != CHANNEL or not message["id"] or (packet["attachment"] and not message.get("attachments")):
    raise SystemExit("Discord did not confirm delivery")
  print("Delivered to #updates", message["id"], after)
  # The caller can retry the checkpoint independently if GitHub is unavailable.
  with open(os.environ["GITHUB_OUTPUT"], "a", encoding="utf-8") as output:
    output.write(f"delivered={after}\n")


def checkpoint_for(after):
  if os.environ["GITHUB_EVENT_NAME"] != "push" or os.environ["GITHUB_REF"] != "refs/heads/release":
    raise SystemExit("Recording requires a release push")
  if after != os.environ["GITHUB_SHA"]:
    raise SystemExit("Unexpected delivered commit")
  before = baseline()
  if before == after:
    return
  if git("merge-base", before, after) != before:
    raise SystemExit("Refusing a backwards checkpoint")
  record_success(after)


if __name__ == "__main__":
  if sys.argv[1] == "prepare":
    prepare()
  elif sys.argv[1] == "checkpoint":
    checkpoint_for(os.environ["DELIVERED"])
  elif sys.argv[1] in ("verify", "publish"):
    discord(sys.argv[1] == "publish")
  else:
    raise SystemExit("Expected prepare, verify or publish")

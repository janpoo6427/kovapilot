// kovaweb (kova_kovaweb_1216): the comma's settings page. Plain script, no build step; text goes in with textContent only.
"use strict";

const kw = { session: null, tab: "settings", settings: null, git: null };
const $ = (id) => document.getElementById(id);

function show(el, on) { el.classList.toggle("kw-hidden", !on); }

function message(text, kind) {
  const box = $("kw-message");
  box.textContent = text || "";
  box.className = "kw-state " + (kind || "waiting");
  show(box, Boolean(text));
}

async function api(path, body) {
  const options = { credentials: "same-origin", headers: {} };
  if (body !== undefined) {
    if ((!kw.session || !kw.session.loggedIn) && !path.startsWith("/api/pair/")) {
      throw new Error("설정 변경은 소유자 등록 후 가능합니다.");
    }
    options.method = "POST";
    options.headers["Content-Type"] = "application/json";
    if (kw.session && kw.session.csrf) options.headers["X-Kovaweb-Csrf"] = kw.session.csrf;
    options.body = JSON.stringify(body);
  }
  const response = await fetch(path, options);
  let data = null;
  try { data = await response.json(); } catch (e) { data = null; }
  if (!response.ok) {
    const err = new Error((data && data.error && data.error.message) || ("HTTP " + response.status));
    err.status = response.status;
    err.code = data && data.error && data.error.code;
    err.data = data;
    throw err;
  }
  return data;
}

function title(obj) {
  if (!obj) return "";
  return obj.ko || obj["ko-KR"] || obj.en || Object.values(obj)[0] || "";
}

function optionText(setting, value) {
  const titles = setting.optionTitles || {};
  const t = titles[String(value)];
  if (t) return title(t);
  if (setting.type === "enum" && setting.control === "switch") return value === 1 ? "켬" : "끔";
  return String(value);
}

// ---- the words the comma sends -> their Korean line (one place: fix2 [전달 화면 글]; a new word gets its line here, the
// tests test_git_stage_guard_1216 / test_kovaweb_screen_text_1216 read the words from the code and check each has one) ----
// the phase of a Git stage (git_stage.PHASES)
const STAGE_TEXT = {
  none: "준비한 판 없음", preparing: "준비 중(받는 중) — 지금 판 그대로", ready: "준비 끝 — 다음 재부팅 때 바뀜",
  failed: "준비 실패 — 지금 판 그대로", cancelled: "취소함 — 지금 판 그대로", swapped: "바꿔 넣음 — 확인 중",
  installed: "새 판으로 켜짐", rolledBack: "새 판이 안 켜져 직전 판으로 돌아감",
};
// the reason of a stage state (git_stage.REASONS - test_git_stage_guard_1216 keeps one line for each)
const STAGE_REASON = {
  busy: "다른 준비가 도는 중입니다",
  invalidTarget: "가지나 커밋 요청이 틀렸습니다",
  previousPending: "직전에 바꾼 판이 아직 확인 전입니다(잘 켜지면 다시 할 수 있습니다)",
  noSpace: "저장 공간이 부족합니다. 여유 공간을 확보한 뒤 다시 시도하세요",
  fetchFailed: "브랜치를 받지 못했습니다. 콤마의 인터넷 연결과 원격 브랜치 이름을 확인하세요",
  targetMissing: "깃허브에서 이 커밋을 받을 수 없습니다(이 콤마에서 만든 커밋·없는 번호, 또는 인터넷 연결). 커밋 번호와 연결을 확인하세요",
  guardUnsupported: "이 판은 켜지지 않을 때 되돌리는 보호 코드가 없어 준비하지 않았습니다",
  submoduleFetchFailed: "하위 저장소를 받지 못했습니다",
  lfsFailed: "큰 파일(LFS)을 받지 못했습니다",
  integrityFailed: "준비한 파일이 커밋과 달라 쓰지 않았습니다",
  cancelled: "취소했습니다",
  prepareFailed: "준비 중 오류가 났습니다",
  interrupted: "준비가 중간에 끊겼습니다",
  candidateMissing: "준비한 판이 없어졌습니다",
  swapFailed: "바꿔 넣지 못했습니다",
  buildFailed: "새 판이 빌드되지 않았습니다",
  startTimeout: "새 판이 3분 안에 켜지지 않았습니다",
  rollback: "되돌렸습니다",
};
// the detail of a failed candidate check (git_stage.check_candidate: integrityFailed) and of a large-file failure (lfsFailed)
// - test_kovaweb_screen_text_1216. KOVA kovaweb_1216 Git 통합(부모 12/16): 비서실장님 Git 고침 d6ca64075·e9b257a45·2b5900996 의
// 새 낱말(trackedMode·trackedType·symlinkContent·trustedClientMissing·trustedClientFailed·payloadMissing) 더함. 부팅이 바빠 미룬
// 기록(bootDeferred)은 이제 안 써서(다음 부팅이 조용히 다시 봄) 그 글은 뺌.
const STAGE_DETAIL = {
  head: "준비한 판의 커밋이 기록과 다릅니다",
  tree: "준비한 판의 파일 목록(트리)이 커밋과 다릅니다",
  trackedContent: "커밋에 있는 파일의 내용이 바뀌었습니다",
  trackedMode: "커밋에 있는 파일의 실행 권한이 다릅니다",
  trackedType: "커밋에 있는 파일의 종류(파일·링크·폴더)가 다릅니다",
  symlinkContent: "링크가 가리키는 곳이 커밋과 다릅니다",
  untrackedFile: "커밋에 없는 파일이 더해져 있습니다",
  ignoredFile: "무시 목록에 든 파일이 더해져 있습니다",
  lfsContent: "큰 파일(LFS)의 내용이 커밋과 다릅니다",
  submoduleMissing: "하위 저장소가 없습니다",
  submoduleHead: "하위 저장소의 커밋이 다릅니다",
  gitError: "검사하다 Git 오류가 났습니다",
  timeout: "검사가 5분 안에 끝나지 않았습니다",
  runningHead: "지금 판의 커밋을 읽지 못했습니다",
  trustedClientMissing: "큰 파일 받기 도구(지금 판의 lfs.py)가 없거나 믿을 수 없습니다",
  trustedClientFailed: "큰 파일 받기 도구(지금 판의 lfs.py)가 실패했습니다(연결·시간 초과 등)",
  payloadMissing: "꼭 필요한 큰 파일을 받지 못해 포인터만 남았습니다",
};
// the gap of a version without the rollback guard (git_stage.guard_gap: "<스크립트>:<낱말>", reason guardUnsupported)
// - test_kovaweb_screen_text_1216
const GUARD_GAP = {
  missing: "파일이 없습니다",
  notExecutable: "실행 권한이 없습니다",
  dir: "보호 코드가 쓸 폴더 줄이 없거나 여러 번입니다",
  guardBlock: "되돌림 보호 코드가 알려진 꼴과 다르거나 여러 번입니다",
  order: "보호 코드의 줄 순서가 다릅니다(폴더 줄 → 보호 코드 → manager 차례여야 함)",
  manager: "manager.py 를 켜는 줄이 없습니다",
  chain: "launch_chffrplus.sh 를 부르지 않습니다",
};
// the answer of a cancel that was not taken (git_stage.cancel cancelDeferred) - test_kovaweb_screen_text_1216
const CANCEL_DEFERRED = {
  busy: "지금은 취소를 받지 못했습니다 — 잠시 뒤 다시 눌러 주세요",
};
// the boot apply of reserved values that did not finish (KovaParamsStore.apply_problem, settings document reservedApply)
const RESERVED_APPLY = {
  unfinished: "예약한 설정을 이번 부팅에 반영하지 못했습니다(다음 부팅에 다시 반영합니다)",
  mixed: "일부 설정만 바뀐 채입니다 — 재부팅해 주세요",
  // KOVA kova_kovaweb_1216_fix3 [검토 고침 S3]: a journal that cannot be read, a store that cannot be read back (kova_params._problem)
  journalUnreadable: "예약 반영 기록을 읽지 못했습니다 — 재부팅해 주세요(다음 부팅에 예약값으로 다시 맞춥니다)",
  unverified: "예약 반영 결과를 다시 읽지 못했습니다 — 재부팅해 주세요",
};
// KOVA kova_kovaweb_1216_fix3 [검토 고침 S4]: a save that did not read back (settings save/cancel 503 save_failed - the reason is
// kova_params.WRITE_FAILED_REASONS; storage_failed: the comma storage raised)
const SAVE_FAILED = {
  notSaved: "저장하지 못했습니다 — 콤마 저장소에 써지지 않았습니다(바뀐 것 없음). 다시 해 주세요.",
  notReadBack: "저장했는지 다시 읽지 못했습니다 — 지금 값을 다시 읽었습니다.",
  putBackFailed: "저장하지 못했고 바꾸던 값을 되돌리지도 못했습니다 — 지금 값을 다시 읽었습니다.",
  storageFailed: "콤마 저장소를 읽거나 쓰지 못했습니다 — 다시 해 주세요.",
};

// ---- owner registration (KOVA kova_kovaweb_1216_webfix W3: no kovaweb 'login' - a right code registers this browser and the
// page goes straight on; a registered browser that comes back works without a code) ----
async function pairStart() {
  try {
    const r = await api("/api/pair/start", {});
    show($("kw-pair-entry"), true);
    message("콤마 화면의 코드를 " + Math.round(r.expiresIn / 60) + "분 안에 넣어 주세요.", "waiting");
    $("kw-code").focus();
  } catch (e) {
    if (e.code === "owner_pairing_not_stopped") message("코드는 멈췄을 때(P 또는 D+브레이크)나 시동을 끈 때만 콤마 화면에 나옵니다.", "warning");
    else message(e.message, "error");
  }
}

async function pairConfirm(mode) {
  const code = $("kw-code").value.trim();
  if (!/^[0-9]{6}$/.test(code)) { message("여섯 자리 숫자를 넣어 주세요.", "warning"); return; }
  if (mode === "recover" && !window.confirm("등록된 KovaLink 와 다른 브라우저 등록을 모두 지우고 이 휴대폰만 남깁니다. 계속할까요?")) return;
  try {
    await api("/api/pair/confirm", { code: code, mode: mode });
    $("kw-code").value = "";
    await refreshSession();
    message(mode === "recover" ? "새로 등록했습니다. 예전 등록은 모두 지웠습니다." : "등록했습니다. 이 브라우저는 다시 와도 코드 없이 씁니다.", "success");
  } catch (e) {
    const left = e.data && e.data.error && e.data.error.remainingAttempts;
    message(left !== undefined ? "코드가 틀렸습니다. 남은 횟수 " + left : e.message, "error");
  }
}

// ---- settings ----
// KOVA kova_kovawebcompact_1220 (장푸님 12/20 11:08:42 '세로로 너무 영역을 많이 차지 · 각 설정별 설명 아이콘'): one setting = one
// line on a wide screen (name ⓘ · badges · control), two lines on a phone; 'ⓘ' opens the catalog description, a web-only example
// (HELP_EXAMPLE below) and the apply line. A choice of up to SEGMENTED_MAX short options is a row of buttons (radio inputs),
// the rest stay a select. KOVA: 한 줄(넓은 화면)·두 줄(휴대폰) · ⓘ = 카탈로그 설명 + 웹 예시 + 적용 시점 · 짧은 2~3개는 버튼 묶음.
const SEGMENTED_MAX = 3;
const SEGMENTED_TEXT_MAX = 14;  // the options' names together (characters) - longer ones stay a select
const helpOpen = new Set();  // the settings whose ⓘ box is open (kept through save/cancel re-renders)
// KOVA kova_kovawebcompact_1220: the example line of each ⓘ box (web only; the catalog description is not repeated or changed
// here). Every number is the code's (RESULT.md 4 table: file:line). A setting without a line shows no example.
const HELP_EXAMPLE = {
  "steering.always_on": "켬: 크루즈로 달리다 브레이크를 밟아 크루즈가 꺼져도 핸들은 콤마가 계속 잡습니다. 현대·기아 CAN 순정 크루즈 차는 시동 뒤 D에서 20초 지나고 첫 가속 페달부터 조향합니다.",
  "steering.always_on_min_speed": "30: 크루즈가 꺼진 채 항시 조향만 켜져 있으면 시속 30 밑에서 조향을 조용히 쉬고(경고 없음), 시속 33부터 다시 잡습니다(짧은 소리). 크루즈가 켜져 있으면 속도와 상관없이 그대로 조향합니다.",
  "steering.stock_hands_off_clear": "켬: 콤마가 조향하는 동안에는 계기판의 순정 손 놓음 경고(소리·표시)가 나오지 않습니다. 콤마 화면의 운전자 감시 경고는 그대로 나옵니다.",
  "steering.lane_centering": "켬: 시속 60 곧은 길에서 차가 차로 한쪽으로 치우쳐 달리면, 1초에 걸쳐 가운데 쪽으로 살짝(옆 가속 최대 0.15 m/s²) 당깁니다. 핸들을 직접 돌리면 그동안과 놓은 뒤 1초는 쉽니다.",
  "steering.lane_centering_low": "켬: 시속 20으로 막히는 길에서 차가 늘 가운데보다 10 cm 오른쪽에 있으면, 그만큼을 천천히 배워 목표를 1초에 1 cm씩 가운데로 옮깁니다(최대 30 cm). 시속 25~30에서 줄어 시속 30부터는 0입니다.",
  "steering.lane_change_mode": "자동(주행 성향 표준): 시속 30 넘게 달리며 방향지시등을 켜면 1.0초 뒤 핸들을 밀지 않아도 옆 차로로 옮깁니다. 그쪽 후측방 경고가 3초 동안 없어야 시작합니다.",
  "steering.lane_change_one_touch_hold": "켬: 레버를 살짝 눌러 방향지시등을 켰는데 옆 차로가 막혀 있으면, 순정 깜빡임(약 5초)이 끝나도 콤마가 방향지시등을 이어 켜고 누른 때부터 20초까지 빈 틈을 기다립니다.",
  "steering.auto_blinker": "시속 40에서 TMAP이 앞 우회전을 안내하면 지점 약 78 m 앞(40 km/h × 7초)에서 오른쪽 방향지시등이 켜지고, 돌고 나서 핸들이 20도 안으로 돌아오면 꺼집니다.",
  "steering.lateral_delay": "자동: 시속 80 넘게 달리는 동안 배운 값을 씁니다. 0.35초로 고르면 재부팅 뒤 첫 시동부터 배운 값 대신 0.35초를 조향 늦음으로 넘깁니다(배우기는 계속).",
  "steering.torque_limit": "288(+13%)을 고르면 급커브에서 핸들을 지금(255)보다 13% 세게 돌릴 수 있습니다. 계기판에 조향 장치 경고가 뜨면 255로 되돌리세요.",
  "steering.low_speed_gain": "75%를 고르면 시속 30까지는 차로를 되잡는 힘이 75%, 시속 40에서는 약 85%, 시속 55부터는 100%입니다.",
  "engagement.auto_cruise": "켬: D에서 가속 페달을 밟으면 크루즈가 저절로 켜지고, 브레이크로 꺼진 뒤 다시 밟으면 다시 켜집니다. 테슬라 모델 Y HW4.5는 가속 페달을 뗄 때와 달리다 브레이크를 뗄 때 켜집니다('앞차 없이 켜는 속도' 이상이거나 앞차가 보일 때).",
  "engagement.auto_cruise_no_lead_speed": "25(기본): 시속 25 밑에서는 콤마가 앞차를 볼 때만 크루즈를 켭니다(서 있어도 앞차가 보이면 켬). 시속 25부터는 앞차가 없어도 지금처럼 켭니다. 0이면 속도·앞차와 상관없이 켭니다. 서서 0.6초 넘게 밟았다 뗀 언덕 멈춤은 그대로입니다.",
  "engagement.auto_cruise_min_speed_lead": "켬 + '앞차 없이 켜는 속도' 25: 시속 15에서 앞차가 보여도 크루즈를 스스로 켜지 않고, 시속 25부터 켭니다. 서서 0.6초 넘게 밟았다 뗀 언덕 멈춤은 그대로 켜집니다.",
  "engagement.lane_departure_haptic": "켬: 시속 60에서 방향지시등 없이 선을 넘으려 하면 핸들이 1초 떨리고, 3초 쉰 뒤에도 계속 넘으려 하면 다시 떨립니다. 방향지시등을 끈 뒤 5초 동안은 떨리지 않습니다.",
  "navigation.speed_camera_profile": "목표 60 km/h 카메라 안내를 600 m 앞에서 받으면 여유는 450 m 앞, 균형은 300 m 앞, 근접은 100 m 앞에서 60이 됩니다(늦어도 100 m 앞). 지난 뒤 빨라지는 세기는 여유 0.35·균형 0.55·근접 0.8 m/s²입니다.",
  "navigation.mobile_camera_slowdown": "켬(카메라 감속 프로필 균형): TMAP이 이동식 카메라를 알려 주면 고정식 카메라와 같은 지점에서 줄입니다. 끔: 이동식 카메라에서는 속도를 줄이지 않습니다.",
  "navigation.road_speed_limit_lower": "설정 100으로 달리다 제한 80이 3초 이어지면 설정이 80으로 내려갑니다. 그 뒤 제한 100이 3초 이어지면 다시 100으로 올라가고, 제한 110이어도 운전자가 정한 100 위로는 올리지 않습니다.",
  "navigation.speed_bump_profile": "과속방지턱 안내를 200 m 앞에서 받으면 여유는 150 m 앞, 균형은 100 m 앞, 근접은 20 m 앞에서 시속 35가 됩니다. 지난 뒤 빨라지는 세기는 여유 0.35·균형 0.55·근접 0.8 m/s²입니다.",
  "display.onroad_screen_mode": "시계: 주행 중 카메라 화면 자리에 시·분·초와 날짜가 크게 보입니다. 길 안내가 시작되면 그 자리에 길 안내가 나옵니다. 차 제어는 같습니다.",
  "display.clock_timezone": "한국: 콤마가 세계 표준시 08:00이어도 시계는 한국 시각 17:00으로, 세계 표준시 15:30이면 다음 날 00:30(요일도 다음 날)으로 보입니다. 콤마 시스템 시간대: 콤마에 설정된 시간대를 그대로 따릅니다.",
  "display.onroad_brightness_mode": "자동(어둡게): 밤처럼 주변이 어두우면 기본 자동보다 더 어둡게, 최저 10%까지 낮춥니다. 고정: 아래 '화면 밝기' 값을 그대로 씁니다.",
  "display.onroad_brightness_fixed": "고정 + 60: 밤낮 상관없이 늘 60%. 자동 + 60: 주변 밝기에 따라 바뀌지만 60%를 넘지 않습니다.",
  "cruise.accelerator_sync": "설정 80에서 가속 페달로 95까지 밟으면 밟는 동안 설정 속도가 따라 올라 95가 되고, 페달을 놓아도 95로 이어 갑니다. 0.15초보다 짧게 밟거나 1 km/h도 안 빨라지면 그대로입니다.",
  "cruise.curve_slowdown": "켬: 앞에 반경 200 m 커브가 보이면 약 72 km/h(옆 가속 2 m/s² 기준)로 미리 줄이고, 벗어나면 0.5 m/s²로 설정 속도까지 다시 올립니다.",
  "cruise.nav_turn_slowdown": "켬: TMAP이 앞 우회전을 안내하면 그 지점에서 약 20 km/h(유턴은 약 12 km/h)가 되게 미리 줄이고, 지나면 설정 속도로 돌아옵니다.",
  "cruise.lane_change_speed": "시속 80에서 방향지시등을 켜고 기다리는데 옆 차로 앞차가 가까우면 그 뒤로 들어가게 줄이되 60까지만(켤 때보다 20 아래, 시속 35 밑으로는 안 감), 뒤차가 빠르게 다가오면 95까지만 높입니다(설정 속도는 넘지 않음).",
  "cruise.front_green_go": "켬: 아이오닉 9 크루즈로 신호 맨 앞(25 m 안 앞차 없음)에 서 있다가 그 빨간불이 꺼지고 같은 신호등의 둥근 초록이 켜진 뒤 모델 경로가 길어지면 콤마가 출발합니다. 초록 1초 전부터 깜빡이가 켜져 있으면 출발하지 않습니다.",
  "cruise.lead_go_one": "켬: 아이오닉 9 크루즈로 서 있을 때 옆으로 1.3 m 비켜 선 앞차가 선 자리에서 1.5 m 떠나면(초속 1 m 넘게) 0.25초 뒤 따라 출발합니다(끔: 3 m 갈 때까지 기다림). 따라가던 앞차가 레이더 번호에서 순정 카메라 앞차 점으로 바뀌어도 이어 따라갑니다.",
  "cruise.car_stop_form": "켬(재부팅 뒤 첫 시동부터): 아이오닉 9 크루즈로 서기 직전 시속 2.5 km 밑에서는 콤마가 감속 요청을 0으로 두고 마지막 정차를 차에 맡깁니다(그 위는 정차 요청 없이 감속 그대로). 가속을 올리는 빠르기 한도는 고정 3 대신 콤마 계획의 두 배입니다.",
  "labs.enabled": "켬: 이 칸 밑에 '순정 ACC 동기화 진단' 같은 시험 기능이 보입니다. 끄면 숨고 차에서도 꺼지며, 다시 켜면 전에 고른 값 그대로입니다.",
  "cruise.accelerator_sync_stock_shadow": "켬: 순정 크루즈로 달리다 가속 페달을 놓을 때마다 그때의 동기화 후보 속도와 차의 설정 속도가 주행 기록에 남습니다. 기록만 하고 설정 속도는 바꾸지 않습니다.",
  "steering.lane_change_one_touch_tap_off": "끔: 유지 중 같은 쪽을 다시 살짝 누르면 그때부터 20초를 다시 기다립니다. 켬: 같은 누름이면 기다림이 끝나고, 차가 깜빡이는 동안(최대 7초) 자동 차선 변경을 하지 않습니다.",
  "steering.low_speed_curvature": "켬: 시속 7 km 밑 굽은 램프에서는 핸들을 지금의 1.5배까지 돌립니다(시속 7~9 km 는 차츰 줄어듦). 느릴수록 0.1~0.4초 다듬어 튀지 않게 하고, 시속 9 km 위는 지금과 같습니다.",
  "steering.lane_turn_desire": "켬: 시속 20 km 로 교차로에 다가가며 TMAP 이 80 m 앞 좌회전을 안내하고 왼쪽 깜빡이를 켜면 모델에 좌회전 의도를 넣습니다. 신호에 서거나 브레이크로 잠깐 대기하는 동안(뗀 뒤 0.5초)에도 이어 가고, 깜빡이를 끄거나 시속 28 km 를 넘으면 바로 끝납니다.",
  "engagement.hill_rollback_hold": "켬: 크루즈를 끈 채 D 로 3° 오르막에서 브레이크를 떼어 차가 뒤로 구르기 시작하면(시속 0.18 km 넘게) 콤마가 그 자리에서 브레이크를 잡습니다. 브레이크·기어 바꿈·오토 홀드는 바로, 가속 페달은 1초 뒤 놓습니다.",
  "power.auto_power_off_minutes": "2시간을 고르면 시동을 끄고 2시간 뒤 콤마가 꺼집니다. 30분을 골라도 시동을 끈 뒤 5분 안에는 꺼지지 않습니다.",
  "cruise.openpilot_longitudinal": "켬: 앞차 따라가기·멈춤·출발의 가속과 감속을 콤마가 맡습니다. 끔: 차의 순정 크루즈가 맡고, 콤마는 조향만 돕습니다.",
  "software.auto_update": "켬: 저녁에 시동을 끄면 그동안 새 판을 받아 두고, 다음에 켤 때 새 판으로 바뀝니다. 끔: 받던 것과 받아 둔 판을 버려 다음에 켜도 지금 판 그대로입니다.",
};

function applyText(setting) {
  const offAtOnce = setting.applyTiming === "reboot" && (setting.immediateValues || []).length > 0;
  return setting.applyTiming === "reboot" ? (offAtOnce ? "재부팅 후 · 끄기는 바로" : "재부팅 후") : "즉시";
}

function applyHelpText(setting) {
  if (setting.applyTiming !== "reboot") return "저장하면 바로 적용됩니다(즉시).";
  if ((setting.immediateValues || []).length > 0) {
    return "끄기는 저장하면 바로, 켜기는 다음 재부팅 때 적용됩니다(그때까지 예약).";
  }
  return "다음 재부팅 때 적용됩니다(그때까지 예약, 지금 값은 그대로).";
}

function segmented(setting) {
  if (setting.type !== "enum" || !(setting.options || []).length || setting.options.length > SEGMENTED_MAX) return false;
  return setting.options.map((option) => optionText(setting, option)).join("").length <= SEGMENTED_TEXT_MAX;
}

function helpBox(setting, id) {
  const box = document.createElement("div");
  box.className = "kw-help";
  box.id = id;
  box.setAttribute("role", "region");
  box.setAttribute("aria-label", title(setting.title) + " 설명");
  const parts = [["하는 일", title(setting.description)], ["예시", HELP_EXAMPLE[setting.key] || ""],
                 ["언제 적용", applyHelpText(setting)]];
  for (const [label, body] of parts) {
    if (!body) continue;
    const p = document.createElement("p");
    const b = document.createElement("strong");
    b.textContent = label;
    p.append(b, document.createTextNode(" " + body));
    box.appendChild(p);
  }
  box.hidden = !helpOpen.has(setting.key);
  return box;
}

function settingControl(setting, picked) {
  const save = async (raw) => {
    const value = setting.type === "number" ? Number(raw) : parseInt(raw, 10);
    await saveSetting(setting.key, value);
  };
  if (segmented(setting)) {
    const group = document.createElement("div");
    group.className = "kw-seg";
    group.setAttribute("role", "radiogroup");
    group.setAttribute("aria-label", title(setting.title));
    for (const option of setting.options) {
      const label = document.createElement("label");
      const radio = document.createElement("input");
      radio.type = "radio";
      radio.name = "kw-seg-" + setting.key;
      radio.value = String(option);
      radio.checked = option === picked;
      radio.addEventListener("change", () => { if (radio.checked) save(radio.value); });
      const text = document.createElement("span");
      text.textContent = optionText(setting, option);
      label.append(radio, text);
      group.appendChild(label);
    }
    return group;
  }
  let input;
  if (setting.type === "enum") {
    input = document.createElement("select");
    for (const option of setting.options) {
      const o = document.createElement("option");
      o.value = String(option);
      o.textContent = optionText(setting, option);
      if (option === picked) o.selected = true;
      input.appendChild(o);
    }
  } else {
    input = document.createElement("input");
    input.type = "number";
    if (setting.minimum !== undefined) input.min = setting.minimum;
    if (setting.maximum !== undefined) input.max = setting.maximum;
    if (setting.step !== undefined) input.step = setting.step;
    input.value = picked;
  }
  input.setAttribute("aria-label", title(setting.title));
  input.addEventListener("change", () => save(input.value));
  return input;
}

function settingRow(setting, revision) {
  const row = document.createElement("div");
  const reservedNow = setting.reserved !== null && setting.reserved !== undefined;
  const readOnly = setting.access !== "readWrite";
  row.className = "kw-row kw-setting" + (reservedNow ? " kw-reserved" : "") + (readOnly ? " kw-readonly" : "");
  row.dataset.key = setting.key;
  row.id = settingRowId(setting.key);
  row.setAttribute("role", "group");
  row.setAttribute("aria-label", title(setting.title));
  const head = document.createElement("div");
  head.className = "kw-head";
  const name = document.createElement("span");
  name.className = "kw-name";
  name.textContent = title(setting.title);
  const helpId = "kw-help-" + setting.key.replace(/[^\w-]/g, "-");
  const info = document.createElement("button");
  info.type = "button";
  info.className = "kw-info";
  info.textContent = "ⓘ";
  info.setAttribute("aria-label", title(setting.title) + " 설명");
  info.setAttribute("aria-controls", helpId);
  info.setAttribute("aria-expanded", String(helpOpen.has(setting.key)));
  head.append(name, info, favoriteButton(setting));
  const meta = document.createElement("div");
  meta.className = "kw-meta";
  const timing = document.createElement("span");
  timing.className = "kw-badge" + (setting.applyTiming === "reboot" ? " reboot" : "");
  timing.textContent = applyText(setting);
  meta.appendChild(timing);
  if (reservedNow) {
    const reserved = document.createElement("span");
    reserved.className = "kw-badge reserved";
    reserved.textContent = "예약: " + optionText(setting, setting.reserved) + " (재부팅 후)";
    meta.appendChild(reserved);
  }
  // the value in effect: its own line only when the control does not show it (a reservation, a read-only setting)
  if (reservedNow || readOnly) {
    const now = document.createElement("span");
    now.className = "kw-small kw-muted kw-now";
    now.textContent = "지금: " + optionText(setting, setting.current);
    meta.appendChild(now);
  }
  const control = document.createElement("div");
  control.className = "kw-control";
  if (readOnly) {
    const ro = document.createElement("span");
    ro.className = "kw-badge kw-ro";
    ro.textContent = setting.availability === "unsupported" ? "이 차 미지원" : "읽기만";
    meta.appendChild(ro);
  } else {
    control.appendChild(settingControl(setting, reservedNow ? setting.reserved : setting.current));
    if (setting.unit && setting.type !== "enum") {
      const unit = document.createElement("span");
      unit.className = "kw-small kw-muted";
      unit.textContent = title(setting.unit);
      control.appendChild(unit);
    }
    if (reservedNow) {
      const cancel = document.createElement("button");
      cancel.type = "button";
      cancel.className = "kw-cancel";
      cancel.textContent = "예약 취소";
      cancel.addEventListener("click", () => cancelSetting(setting.key));
      control.appendChild(cancel);
    }
  }
  const help = helpBox(setting, helpId);
  info.addEventListener("click", () => {
    const open = help.hidden;
    help.hidden = !open;
    info.setAttribute("aria-expanded", String(open));
    if (open) helpOpen.add(setting.key); else helpOpen.delete(setting.key);
  });
  row.append(head, meta);
  if (!readOnly) row.appendChild(control);
  row.appendChild(help);
  return row;
}

// KOVA kova_kovaweb_1216_fix2 [전달 화면 글]: reservedApply (RESERVED_APPLY above), mixed with the names of the settings that hold the
// new value
function reservedApplyText(doc) {
  const problem = doc.reservedApply;
  if (!problem) return "";
  let text = RESERVED_APPLY[problem.state] || problem.state;
  if (problem.state === "mixed" && (problem.keys || []).length) {
    const names = problem.keys.map((key) => {
      const setting = (doc.settings || []).find((s) => s.key === key);
      return setting ? title(setting.title) : key;
    });
    text += " · 새 값인 것: " + names.join(", ");
  }
  return text;
}

function renderSettings(doc) {
  loadFavorites();
  kw.settings = doc;
  const apply = $("kw-settings-apply");
  apply.textContent = reservedApplyText(doc);
  // KOVA kova_kovaweb_1216_fix3: only 'unfinished' (old values in effect, the next boot tries again) is a warning
  apply.className = "kw-state " + (doc.reservedApply && doc.reservedApply.state !== "unfinished" ? "error" : "warning");
  show(apply, Boolean(doc.reservedApply));
  const list = $("kw-settings-list");
  const expanded = new Set(Array.from(list.querySelectorAll("details[open]")).map((node) => node.dataset.group));
  list.replaceChildren();
  const groups = new Map();
  for (const group of doc.groups) groups.set(group.id, { group: group, items: [] });
  for (const s of doc.settings) {
    if (!groups.has(s.groupId)) groups.set(s.groupId, { group: { id: s.groupId, title: { ko: s.groupId } }, items: [] });
    groups.get(s.groupId).items.push(s);
  }
  for (const { group, items } of groups.values()) {
    if (!items.length) continue;
    // Category disclosure is local presentation: no extra reads or writes.
    // Preserve expansion through save/cancel refreshes; never filter unknown groups.
    const card = document.createElement("details");
    card.className = "kw-card kw-category";
    card.dataset.group = group.id;
    card.open = (settingsView.filtered ? settingsView.expanded : expanded).has(group.id);
    const summary = document.createElement("summary");
    const label = document.createElement("span");
    const h = document.createElement("span");
    h.className = "kw-category-title";
    h.textContent = ({ engagement: "주행 보조", steering: "조향·차선", cruise: "속도·감속", display: "화면·표시", power: "전원", software: "업데이트", labs: "실험실" })[group.id] || title(group.title);
    label.appendChild(h);
    const description = document.createElement("span");
    description.className = "kw-category-description";
    description.textContent = title(group.description) || items.map((item) => title(item.title)).slice(0, 3).join(" · ");
    label.appendChild(description);
    summary.appendChild(label);
    card.appendChild(summary);
    for (const s of items) card.appendChild(settingRow(s, doc.revision));
    list.appendChild(card);
  }
  filterSettings();
}

// Presentation only: search never creates settings absent from the server document.
// KOVA kovaweb_ux1_1230: kept right after renderSettings - test_kovaweb_ui_contract_1217 runs that span on its own.
// The pinned session exposes offroad/parked, not a stable device ID. Origin is the
// namespace; LAN/VPN addresses intentionally have independent favorites.
const settingsView = { favorites: new Set(), storageKey: null, storageFailed: false,
  favoritesOnly: false, filtered: false, expanded: new Set(), highlighted: null, jumpsOpen: null };
const SETTINGS_ALIASES = { "핸들": "조향", "깜빡이": "방향지시등", "차선": "차로", "브레이크": "감속" };
// KOVA kovaweb_ux1b_1230 F3: more results than this (+1) fold on a phone behind one '나머지 N개 보기' button
const SETTINGS_JUMPS_SHORT = 4;

function searchText(text) {
  return String(text || "").normalize("NFKC").toLowerCase().replace(/\s+/g, " ").trim();
}

function settingMatches(setting, query) {
  const words = searchText(query).split(" ");
  const text = searchText([title(setting.title), title(setting.description), setting.key].join(" "));
  return words.every((word) => text.includes(word) ||
    Object.entries(SETTINGS_ALIASES).some(([alias, canonical]) =>
      (word.includes(alias) && text.includes(word.replace(alias, canonical))) ||
      (word.includes(canonical) && text.includes(word.replace(canonical, alias)))));
}

function loadFavorites() {
  if (settingsView.storageKey !== null) return;
  try {
    // no window or storage (blocked storage, a page without them) = favorites kept in this screen only
    settingsView.storageKey = "kovaweb:favorites:v1:" + window.location.origin;
    const saved = JSON.parse(window.localStorage.getItem(settingsView.storageKey) || "[]");
    if (!Array.isArray(saved)) throw new Error("invalid favorites");
    settingsView.favorites = new Set(saved.filter((key) => typeof key === "string" &&
      /^[a-z0-9][a-z0-9_.-]{0,127}$/i.test(key)).slice(0, 512));
  } catch (e) { settingsView.storageFailed = true; }
}

function favoriteButton(setting) {
  const button = document.createElement("button");
  button.type = "button";
  button.className = "kw-favorite";
  function update() {
    const selected = settingsView.favorites.has(setting.key);
    button.textContent = selected ? "★" : "☆";
    button.setAttribute("aria-pressed", String(selected));
    button.setAttribute("aria-label", title(setting.title) + " 즐겨찾기");
    button.title = selected ? "즐겨찾기 해제" : "즐겨찾기 추가";
  }
  update();
  button.addEventListener("click", () => {
    if (settingsView.favorites.has(setting.key)) settingsView.favorites.delete(setting.key);
    else settingsView.favorites.add(setting.key);
    try {
      // Store identifiers only: never values, session data, credentials, or search text.
      window.localStorage.setItem(settingsView.storageKey, JSON.stringify(Array.from(settingsView.favorites)));
      settingsView.storageFailed = false;
    } catch (e) { settingsView.storageFailed = true; }
    update();
    filterSettings();
    if (settingsView.favoritesOnly && !settingsView.favorites.has(setting.key)) $("kw-settings-favorites").focus();
  });
  return button;
}

function settingRowId(key) { return "kw-setting-" + encodeURIComponent(key); }

function jumpToSetting(key) {
  const setting = kw.settings && kw.settings.settings.find((s) => s.key === key);
  if (!setting) return;
  $("kw-settings-search").value = "";
  settingsView.favoritesOnly = false;
  settingsView.highlighted = key;
  filterSettings();
  const row = $(settingRowId(key));
  const card = row.closest("details");
  card.open = true;
  // KOVA (B8): the row is focusable only for this move and only until focus leaves it, so a mouse press on a setting name
  // focuses nothing and draws no ring, as in eb97f3b4a; the move highlight stays.
  row.setAttribute("tabindex", "-1");
  row.addEventListener("blur", () => row.removeAttribute("tabindex"), { once: true });
  row.focus({ preventScroll: true });
  row.scrollIntoView({ block: "center", behavior: "auto" });
}

function filterSettings() {
  const search = $("kw-settings-search");
  if (!kw.settings || !search) return;  // a page without the search tools lists every setting as before
  const query = searchText(search.value);
  const searching = Array.from(query).length >= 2;
  const filtered = searching || settingsView.favoritesOnly;
  const cards = Array.from($("kw-settings-list").querySelectorAll("details"));
  if (filtered && !settingsView.filtered) settingsView.expanded = new Set(cards.filter((c) => c.open).map((c) => c.dataset.group));
  if (!filtered && settingsView.filtered) for (const card of cards) card.open = settingsView.expanded.has(card.dataset.group);
  settingsView.filtered = filtered;
  const visible = kw.settings.settings.filter((s) => (!searching || settingMatches(s, query)) &&
    (!settingsView.favoritesOnly || settingsView.favorites.has(s.key)));
  const keys = new Set(visible.map((s) => s.key));
  for (const setting of kw.settings.settings) {
    const row = $(settingRowId(setting.key));
    row.hidden = !keys.has(setting.key);
    row.classList.toggle("kw-setting-highlight", settingsView.highlighted === setting.key);
  }
  for (const card of cards) {
    card.hidden = !visible.some((s) => s.groupId === card.dataset.group);
    if (filtered && !card.hidden) card.open = true;
  }
  $("kw-settings-all").setAttribute("aria-pressed", String(!settingsView.favoritesOnly));
  $("kw-settings-favorites").setAttribute("aria-pressed", String(settingsView.favoritesOnly));
  $("kw-settings-clear").disabled = !$("kw-settings-search").value;
  $("kw-settings-count").textContent = (query && !searching ? "2글자 이상 입력해 주세요. · " : "") +
    (searching ? "검색 결과 " : settingsView.favoritesOnly ? "즐겨찾기 " : "전체 ") + visible.length + "개";
  $("kw-settings-empty").textContent = searching ? "일치하는 설정이 없습니다. 검색어를 바꾸거나 전체에서 찾아보세요." :
    settingsView.favoritesOnly ? "즐겨찾기가 없습니다. 전체에서 설정 옆 ☆ 단추를 눌러 추가하세요." : "표시할 설정이 없습니다.";
  show($("kw-settings-empty"), visible.length === 0);
  $("kw-settings-storage").textContent = "브라우저 보관함을 사용할 수 없습니다. 즐겨찾기는 이 화면을 닫기 전까지만 유지됩니다.";
  show($("kw-settings-storage"), settingsView.storageFailed);
  // KOVA kovaweb_ux1b_1230 D2 ②: results found only through a similar word (SETTINGS_ALIASES) - one short line under the count
  const alias = $("kw-settings-alias");
  if (alias) {
    const similar = searching ? similarWords(visible, query) : [];
    alias.textContent = similar.length ? "비슷한 말 " + similar.map((word) => "‘" + word + "’").join("·") + "도 찾음" : "";
    show(alias, similar.length > 0);
  }
  const jumps = $("kw-settings-jumps");
  jumps.replaceChildren();
  // KOVA kovaweb_ux1b_1230 F3: many results - the ones after the first SETTINGS_JUMPS_SHORT are marked; under 600px the CSS
  // hides them until '나머지 N개 보기' opens the list (the same words keep it open through a redraw, new words fold it again)
  const many = searching && visible.length > SETTINGS_JUMPS_SHORT + 1;
  const open = many && settingsView.jumpsOpen === query;
  jumps.classList.toggle("kw-jumps-open", open);
  if (searching) visible.forEach((setting, index) => {
    const button = document.createElement("button");
    button.type = "button";
    if (many && index >= SETTINGS_JUMPS_SHORT) button.className = "kw-jump-extra";
    button.textContent = title(setting.title) + " → 원래 위치";
    button.addEventListener("click", () => jumpToSetting(setting.key));
    jumps.appendChild(button);
  });
  if (many) jumps.appendChild(jumpsMoreButton(jumps, query, visible.length - SETTINGS_JUMPS_SHORT, open));
}

// KOVA kovaweb_ux1b_1230 F3: the one button that opens/closes the folded results in place (aria-expanded); opening moves the
// focus to the first result that was folded away, closing keeps it on this button
function jumpsMoreButton(jumps, query, rest, open) {
  const more = document.createElement("button");
  more.type = "button";
  more.className = "kw-jumps-more";
  more.setAttribute("aria-controls", "kw-settings-jumps");
  function update(isOpen) {
    more.textContent = "나머지 " + rest + "개 " + (isOpen ? "접기" : "보기");
    more.setAttribute("aria-expanded", String(isOpen));
  }
  update(open);
  more.addEventListener("click", () => {
    const opening = !jumps.classList.contains("kw-jumps-open");
    settingsView.jumpsOpen = opening ? query : null;
    jumps.classList.toggle("kw-jumps-open", opening);
    update(opening);
    if (opening) jumps.children[SETTINGS_JUMPS_SHORT].focus();
  });
  return more;
}

// KOVA kovaweb_ux1b_1230 D2 ②: the similar words a shown result needed (its text has the other word, not the typed one)
function similarWords(visible, query) {
  const found = new Set();
  for (const word of searchText(query).split(" ")) {
    for (const [alias, canonical] of Object.entries(SETTINGS_ALIASES)) {
      for (const [from, to] of [[alias, canonical], [canonical, alias]]) {
        if (!word.includes(from)) continue;
        const other = word.replace(from, to);
        if (visible.some((s) => {
          const text = searchText([title(s.title), title(s.description), s.key].join(" "));
          return !text.includes(word) && text.includes(other);
        })) found.add(to);
      }
    }
  }
  return Array.from(found);
}

function bindSettingsTools() {
  const search = $("kw-settings-search");
  const clearButton = $("kw-settings-clear");
  const views = [["kw-settings-all", false], ["kw-settings-favorites", true]];
  // KOVA kovaweb_ux1b_1230 F4: an older index.html without the search tools (a cached page) with this script - nothing to bind
  // here, so the rest of DOMContentLoaded (pairing, Git, VPN, tabs) still binds and the page starts as before
  if (!search || !clearButton || views.some(([id]) => !$(id))) return;
  // Outside the recreated list: focus, caret and Korean IME composition survive refreshes.
  search.addEventListener("input", (event) => { if (!event.isComposing) { settingsView.highlighted = null; filterSettings(); } });
  search.addEventListener("compositionend", () => { settingsView.highlighted = null; filterSettings(); });
  function clear() { search.value = ""; settingsView.highlighted = null; filterSettings(); search.focus(); }
  search.addEventListener("keydown", (event) => { if (event.key === "Escape" && !event.isComposing) { event.preventDefault(); clear(); } });
  clearButton.addEventListener("click", clear);
  for (const [id, favoritesOnly] of views) {
    $(id).addEventListener("click", () => { settingsView.favoritesOnly = favoritesOnly; settingsView.highlighted = null; filterSettings(); });
  }
}

// KOVA kovaweb_ux1c_1230 D4 (부모 12/30 12:37·14:12; 장푸님 11:50 '이미 구현된 기능들은 모두 잘 동작'): a save or a reservation cancel the
// comma surely did not take (a 4xx but 409, or one never sent) redraws only that row from the last document the comma confirmed
// (kw.settings), with one short line in it; the other rows' unsent input, open help and the search stay. No answer, or a 5xx but 503:
// it may have been written, so the page is read again as for 409 (the whole list - a row-only redraw with a new revision would skip
// the other rows' 409 check), then a line in that row; only when that read fails too, the row goes back to the last confirmed
// document (so the same choice can be sent again). 409 and 503 read the page again, as before.
// KOVA: 거절이 확실한 것만 그 행 되돌림 · 끊김·5xx 는 409 처럼 다시 읽고 그 행에 글 · 다시 읽기도 못 하면 그때만 되돌림 · 보내는 요청 손 0.
function lostConnection(e) { return !e.status && e.name === "TypeError"; }  // the request itself failed: no answer came back
function resultUnknown(e) { return lostConnection(e) || e.status >= 500; }  // written or not, unknown (409 and 503 are taken before)

function rowLine(row, text, kind, focused) {
  const line = document.createElement("p");
  line.className = "kw-small " + kind;
  line.setAttribute("role", "status");
  line.textContent = text;
  row.appendChild(line);
  if (focused) {  // keyboard place kept on the redrawn row, focusable only until focus leaves it (as the B8 move)
    row.setAttribute("tabindex", "-1");
    row.addEventListener("blur", () => row.removeAttribute("tabindex"), { once: true });
    row.focus({ preventScroll: true });
  }
}

function restoreFailedRow(key, text) {
  const old = $(settingRowId(key));
  const setting = kw.settings && kw.settings.settings.find((s) => s.key === key);
  if (!old || !setting) return;
  const fresh = settingRow(setting, kw.settings.revision);
  fresh.hidden = old.hidden;
  fresh.classList.toggle("kw-setting-highlight", old.classList.contains("kw-setting-highlight"));
  const focused = old.contains(document.activeElement);
  old.replaceWith(fresh);
  rowLine(fresh, text, "kw-row-failed", focused);
}

const UNKNOWN_TEXT = {  // [top line, row line] while reading again / once read again / when that read failed too
  save: {
    wait: "저장됐는지 몰라 다시 읽는 중입니다…",
    read: ["저장됐는지 몰라 다시 읽었습니다. 지금 보이는 값이 저장된 값입니다.", "다시 읽었습니다 — 지금 값이 저장된 값"],
    unread: ["저장됐는지 확인하지 못했습니다.", "저장됐는지 확인 못 함"],
  },
  cancel: {
    wait: "예약이 취소됐는지 몰라 다시 읽는 중입니다…",
    read: ["예약이 취소됐는지 몰라 다시 읽었습니다. 지금 보이는 것이 실제 예약 상태입니다.", "다시 읽었습니다 — 지금 보이는 것이 실제 예약 상태"],
    unread: ["예약이 취소됐는지 확인하지 못했습니다.", "취소됐는지 확인 못 함"],
  },
};

async function readAgain(key, e, what) {
  const text = UNKNOWN_TEXT[what];
  const cause = lostConnection(e) ? "연결이 끊겨 " : e.message + " — ";
  const old = $(settingRowId(key));
  const focused = Boolean(old && old.contains(document.activeElement));
  const top = old ? old.getBoundingClientRect().top : null;  // that row's place on the screen
  message(cause + text.wait, "waiting");
  try {
    await loadSettings();
  } catch (err) {  // not read either: only now that row goes back to the last confirmed document
    const lost = lostConnection(err);
    message((lost ? "연결이 끊겨 " : err.message + " — ") + text.unread[0] + (lost ? " 연결되면 다시 해 주세요." : " 잠시 뒤 다시 해 주세요."), "error");
    restoreFailedRow(key, (lost ? "연결이 끊겨 " : "") + text.unread[1] + (lost ? " — 연결되면 다시 해 주세요" : " — 잠시 뒤 다시 해 주세요"));
    return;
  }
  message(cause + text.read[0], "warning");
  const row = $(settingRowId(key));
  if (!row) return;
  rowLine(row, (lostConnection(e) ? "연결이 끊겨 " : "서버 오류로 ") + text.read[1], "kw-row-reread", focused);
  // the whole list was drawn again (the page may have jumped): that row back to its place, its line in sight
  if (top !== null) window.scrollBy(0, row.getBoundingClientRect().top - top);
}

async function loadSettings() { renderSettings(await api("/api/settings")); }

// KOVA kova_kovaweb_1216_fix3 [검토 고침 S4]: a save the comma did not write (503) - its line, then the page reads what is saved now
async function saveFailed(e) {
  const reason = e.code === "save_failed" ? e.data && e.data.error && e.data.error.reason : "storageFailed";
  message(SAVE_FAILED[reason] || SAVE_FAILED.storageFailed, "error");
  try { await loadSettings(); } catch (err) { /* the line above stays */ }
}

async function saveSetting(key, value) {
  try {
    const doc = await api("/api/settings/save", { key: key, value: value, expectedRevision: kw.settings.revision });
    renderSettings(doc.document);
    message(doc.applied === "reboot" ? "예약했습니다. 다음 재부팅 때 적용됩니다." : "저장했습니다. 바로 적용됩니다.", "success");
  } catch (e) {
    if (e.status === 409) { message("다른 곳에서 먼저 바뀌었습니다. 다시 읽었습니다.", "warning"); await loadSettings(); }
    else if (e.status === 503) await saveFailed(e);
    else if (resultUnknown(e)) await readAgain(key, e, "save");  // no answer or a 5xx: read what is saved now
    else { message(e.message, "error"); restoreFailedRow(key, "저장 못 함 — 이전 값으로 돌렸습니다"); }  // surely not taken
  }
}

async function cancelSetting(key) {
  try {
    const doc = await api("/api/settings/cancel", { key: key, expectedRevision: kw.settings.revision });
    renderSettings(doc.document);
    message("예약을 취소했습니다.", "success");
  } catch (e) {
    if (e.status === 409) { message("다른 곳에서 먼저 바뀌었습니다. 다시 읽었습니다.", "warning"); await loadSettings(); }
    else if (e.status === 503) await saveFailed(e);
    else if (resultUnknown(e)) await readAgain(key, e, "cancel");  // no answer or a 5xx: read what is reserved now
    else { message(e.message, "error"); restoreFailedRow(key, "예약 취소 못 함 — 예약은 그대로입니다"); }  // surely not taken
  }
}

// ---- git ----
function renderGit(doc) {
  kw.git = doc;
  const cur = doc.current || {};
  $("kw-git-current").textContent = "지금: " + (cur.branch || "(가지 없음)") + " " + (cur.commit || "").slice(0, 12);
  const stage = doc.stage || { phase: "none" };
  const box = $("kw-git-stage");
  let text = STAGE_TEXT[stage.phase] || stage.phase;
  if (stage.branch) text += " · " + stage.branch + " " + (stage.commit || "").slice(0, 12);
  if (stage.reason) text += " · " + (STAGE_REASON[stage.reason] || stage.reason);
  if (stage.detail) text += " (" + stageDetail(stage) + (stage.path ? " · " + stage.path : "") + ")";
  if (stage.checkedAt === "boot") text += " · 부팅 직전 검사에서 지금 판 그대로 둠";
  if (doc.branchesError) text += " · 최신 브랜치 목록을 받지 못했습니다. 콤마의 인터넷 연결을 확인하고 목록을 새로 고치세요.";
  box.textContent = text;
  box.className = "kw-state " + (stage.phase === "failed" || stage.phase === "rolledBack" ? "error" :
    stage.phase === "ready" || stage.phase === "installed" ? "success" : "waiting");
  show($("kw-git-cancel"), stage.phase === "ready" || stage.phase === "preparing");
  // KOVA kova_kovawebreboot_1220: '지금 재부팅' only while a version is ready (whoever prepared it), where the device tab's restart is
  show($("kw-git-reboot"), stage.phase === "ready" && restartPart());
  const select = $("kw-git-branch");
  const keep = select.value;
  select.replaceChildren();
  for (const b of doc.branches || []) {
    const o = document.createElement("option");
    o.value = b.name;
    o.textContent = b.name + " " + b.commit.slice(0, 9);
    if (b.name === (keep || cur.branch)) o.selected = true;
    select.appendChild(o);
  }
  askRebootOnce(stage);  // KOVA kova_kovawebreboot_1220: after the stage is drawn
}

// a guard gap reads "<스크립트> — <글>"; every other detail is one word of STAGE_DETAIL
function stageDetail(stage) {
  const gap = stage.reason === "guardUnsupported" ? /^([\w.]+):(\w+)$/.exec(stage.detail) : null;
  if (gap) return gap[1] + " — " + (GUARD_GAP[gap[2]] || gap[2]);
  return STAGE_DETAIL[stage.detail] || stage.detail;
}

async function loadGit(refresh) {
  stopGitWatch();
  const doc = await gitCall("/api/git" + (refresh ? "?branches=1" : ""));
  knownGit();
  renderGit(doc);
  watchGit(doc);
}

// KOVA kovaweb_1216 Git 통합(부모 12/16, 비서실장님 '웹은 비동기 구분 유지'): 준비와 받은 취소는 뒤에서 이어짐(git_stage 자식
// 프로세스) — 취소 답은 cancelRequested 로 '멈추는 중'을 말하고, 끝(cancelled·ready·failed)은 다시 읽어야 보임. 상태가
// preparing 이면 GIT_POLL.everyMs 마다 최대 GIT_POLL.limitMs 다시 읽음(가지 목록 안 받음) — 다른 상태·오류·다른 탭·로그아웃이면 멈춤,
// 페이지에 돌아오면(visibilitychange·focus) 바로 읽음. KOVA: 준비 중이면 3초마다 최대 30분 다시 읽음.
// KOVA 웹 층 3(비서실장님 12/16 22:5x 재현: 다시 읽기가 GET 을 기다리는 동안 다시 걸면 예약이 둘, 멈춘 뒤에도 하나가 남고
// 옛 preparing 답이 끝을 덮을 수 있었음): Git 요청은 한 번에 하나, 보낸 차례대로(gitCall) — 나중에 그리는 답이 앞서 그린 답보다 옛지 않음.
// 다시 읽기에는 세대(gen)가 있어 멈추거나 다시 걸면(읽기·준비·취소·다른 탭·로그아웃) 세대가 바뀌고, 그 전에 보낸 읽기의 답은
// 그리지도 다시 걸지도 않음 → 예약은 늘 하나 이하, 다른 요청이 길에 있으면 다시 읽기는 보내지 않음(그 답이 다시 걸음).
const GIT_POLL = { everyMs: 3000, limitMs: 1800000 };
const gitWatch = { timer: null, until: 0, reading: false, gen: 0, pending: 0, chain: Promise.resolve() };

// every Git request goes one at a time, in the order sent (a later one waits for the one on its way)
function gitCall(path, body) {
  gitWatch.pending += 1;
  const run = gitWatch.chain.then(() => api(path, body));
  gitWatch.chain = run.then(() => {}, () => {}).then(() => { gitWatch.pending -= 1; });
  return run;
}

function stopGitWatch() {
  gitWatch.gen += 1;  // a read of an older watch is neither drawn nor scheduled again
  if (gitWatch.timer !== null) clearTimeout(gitWatch.timer);
  gitWatch.timer = null;
}

function gitPreparing(doc) {
  return Boolean(doc && doc.stage && doc.stage.phase === "preparing");
}

// A lost POST response is not a failed operation. Reconcile using reads only.
let preparePending = false;
let gitUnknown = false;
function unknownGit() {
  gitUnknown = true;
  message("판 변경 결과 미확인 — 다시 연결하면 콤마의 상태만 확인합니다. 변경 요청을 다시 보내지 마세요.", "warning");
}
function knownGit() {
  if (gitUnknown) message("");
  gitUnknown = false;
}
function watchGit(doc) {
  stopGitWatch();
  if ((!gitUnknown && !gitPreparing(doc)) || kw.tab !== "git" || !kw.session || !kw.session.loggedIn) return;
  gitWatch.until = Date.now() + GIT_POLL.limitMs;
  gitWatch.timer = setTimeout(gitTick, GIT_POLL.everyMs);
}

async function gitTick() {
  gitWatch.timer = null;
  const gen = gitWatch.gen;
  if (kw.tab !== "git" || !kw.session || !kw.session.loggedIn || gitWatch.pending > 0) return;
  if (Date.now() >= gitWatch.until) { unknownGit(); return; }
  let doc;
  try {
    doc = await gitCall("/api/git");
  } catch (e) {
    if (gen !== gitWatch.gen) return;
    if (e.status === 401) await refreshSession().catch(() => {});
    else if (!e.status || e.status >= 500) {
      unknownGit();
      if (Date.now() < gitWatch.until) gitWatch.timer = setTimeout(gitTick, GIT_POLL.everyMs);
    } else message(e.message, "error");
    return;
  }
  if (gen !== gitWatch.gen || kw.tab !== "git") return;  // stopped or started again meanwhile: this answer is not drawn
  knownGit();
  renderGit(doc);
  if (gitPreparing(doc)) {
    if (Date.now() < gitWatch.until) gitWatch.timer = setTimeout(gitTick, GIT_POLL.everyMs);
    else unknownGit();
  }
}

async function gitBack() {
  if (document.visibilityState !== "visible" || kw.tab !== "git" || !kw.session || !kw.session.loggedIn || gitWatch.reading) return;
  gitWatch.reading = true;
  try { await loadGit(false); }
  catch (e) { if (e.status === 401) await refreshSession().catch(() => {}); else if (!e.status || e.status >= 500) { unknownGit(); watchGit(kw.git); } else message(e.message, "error"); }
  finally { gitWatch.reading = false; }
}

async function gitPrepare() {
  if (preparePending || gitUnknown || gitPreparing(kw.git)) return;
  const branch = $("kw-git-branch").value;
  const commit = $("kw-git-commit").value.trim() || null;
  if (!branch) { message("가지를 골라 주세요.", "warning"); return; }
  if (commit !== null && !/^[0-9a-f]{40}$/.test(commit)) { message("커밋은 40자리 소문자 16진수입니다.", "warning"); return; }
  preparePending = true;
  stopGitWatch();
  gitReboot.mine = null;  // KOVA kova_kovawebreboot_1220: only the answer of this preparation names the version to ask about
  try {
    const doc = await gitCall("/api/git/prepare", { branch: branch, commit: commit });
    rememberPrepared(doc);
    renderGit(doc);
    watchGit(doc);
    if (gitPreparing(doc)) message("준비를 시작했습니다. 지금 판은 그대로입니다.", "waiting");
    else message("");  // renderGit already displays the actual result, including an immediate failure.
  } catch (e) {
    if (!e.status || e.status >= 500) unknownGit();
    else if (e.code === "git_busy") message("다른 판을 준비 중입니다. 상태를 확인한 뒤 다시 시도하세요.", "warning");
    else message(e.message, "error");
    watchGit(kw.git);
  } finally { preparePending = false; }
}

// KOVA kovaweb_1216 Git 통합(부모 12/16): 취소 답이 받았는지를 말함 — 못 받음(cancelDeferred)이면 다시 누르라고, 준비 중 취소를
// 받았으면(cancelRequested) 멈추는 중이며 다음 부팅에 안 들어감을, 그 밖에는 취소함을. 요청 수락(cancelRequested)과 취소 완료
// (다시 읽은 cancelled)는 따로 말함.
async function gitCancel() {
  stopGitWatch();
  try {
    const doc = await gitCall("/api/git/cancel", {});
    renderGit(doc);
    watchGit(doc);
    const answer = doc.cancel || {};
    if (answer.cancelDeferred) message(CANCEL_DEFERRED[answer.cancelDeferred] || answer.cancelDeferred, "warning");
    else if (answer.cancelRequested) message("취소를 받았습니다 — 준비를 멈추는 중이며, 이 판은 다음 부팅에 들어가지 않습니다.", "success");
    else message("준비한 판을 취소했습니다.", "success");
  } catch (e) { message(e.message, "error"); watchGit(kw.git); }
}

// KOVA kova_kovawebreboot_1220 (janpoo 12/20 13:43:03 글 1584068596424904816 '코바웹에서 판 바꾸기를 하면 재부팅 바로 할꺼냐고, 기기의
// 재시작 기능에 붙여놓은걸 바로 호출' · 14:42:05 글 1584083450988859434 'A' = 주행 중이어도 똑같이 물음): a version this page
// prepared asks once, right after its 'ready' is drawn, whether to reboot now. Yes reads /api/git once more (gitCall) and only
// while that same version is still ready sends the request of the device tab's restart button (/api/device/restart
// {confirm: true}) once; no sends nothing (it goes in at the next reboot, as before) and that version is not asked again. The
// version is told by the stage's jobId (git_stage.spawn writes it with 'preparing', the ready record keeps it). A version read
// first after a reload or prepared elsewhere, a lost prepare answer (unknownGit), not registered or no device part: not asked.
// The '지금 재부팅' button (ready only, whoever prepared it) asks the same and goes the same way.
// KOVA: 이 화면이 준비한 판(jobId)이 준비 끝으로 그려지면 한 번 물음 → 확인 = 다시 읽어 같은 판이 준비 끝일 때만 기기 재시작과
// 같은 요청 한 번 · 취소 = 요청 0(다음 재부팅 때 바뀜), 같은 판 다시 안 물음 · 새로 고침·다른 기기 준비·결과 미확인·등록 안 함·기기 칸 없음 = 안 물음.
const gitReboot = { mine: null, asked: new Set(), waiting: null, busy: false };

// the device tab's restart: the comma has the device part (its route), and this browser is registered
function restartPart() {
  return Boolean(kw.session && (kw.session.parts || []).includes("device"));
}

function canRestart() {
  return Boolean(kw.session && kw.session.loggedIn) && restartPart();
}

// the version a stage names: its preparation (jobId), else its branch and commit
function stageKey(stage) {
  return stage.jobId ? "job " + stage.jobId : "at " + (stage.branch || "") + " " + (stage.commit || "");
}

// the answer of this page's own '이 판 준비' (a lost answer is unknownGit and names nothing)
function rememberPrepared(doc) {
  const stage = (doc && doc.stage) || {};
  if (stage.jobId) gitReboot.mine = stage.jobId;
}

function rebootQuestion(stage) {
  return "새 판 준비가 끝났습니다(" + (stage.branch || "(가지 없음)") + " " + (stage.commit || "").slice(0, 12) + ").\n" +
    "지금 재부팅해서 새 판으로 바꿀까요?\n주행 중이면 조향·가감속이 곧바로 끝납니다.\n취소하면 다음 재부팅 때 바뀝니다.";
}

// asked once the stage line is on the screen: after a frame, in the next task (setTimeout 0 where there are no frames)
function afterPaint(fn) {
  if (typeof window !== "undefined" && typeof window.requestAnimationFrame === "function") window.requestAnimationFrame(() => setTimeout(fn, 0));
  else setTimeout(fn, 0);
}

function askRebootOnce(stage) {
  const job = stage.jobId;
  if (stage.phase !== "ready" || !job || job !== gitReboot.mine || gitReboot.asked.has(job) || gitReboot.waiting === job || !canRestart()) return;
  gitReboot.waiting = job;
  afterPaint(() => {
    gitReboot.waiting = null;
    const now = (kw.git && kw.git.stage) || {};
    // not on the screen now (another tab, the page hidden, no longer ready): asked when it is drawn ready on the screen again
    if (gitReboot.asked.has(job) || now.phase !== "ready" || now.jobId !== job || kw.tab !== "git" || !canRestart() ||
        document.visibilityState !== "visible") return;
    rebootNow(now);
  });
}

async function rebootNow(stage) {
  if (gitReboot.busy || stage.phase !== "ready" || !canRestart()) return;
  if (stage.jobId) gitReboot.asked.add(stage.jobId);
  if (!window.confirm(rebootQuestion(stage))) return;  // no: nothing is sent, the version goes in at the next reboot
  gitReboot.busy = true;
  try {
    stopGitWatch();
    let doc;
    try { doc = await gitCall("/api/git"); }
    catch (e) { message("준비 상태를 다시 읽지 못해 재부팅하지 않았습니다 — " + e.message, "error"); watchGit(kw.git); return; }
    knownGit();
    renderGit(doc);
    watchGit(doc);
    const now = doc.stage || { phase: "none" };
    if (now.phase !== "ready" || stageKey(now) !== stageKey(stage)) {
      message("준비한 판이 바뀌어 재부팅하지 않았습니다 — 지금 준비 상태를 다시 그렸습니다.", "warning");
      return;
    }
    // the same request as the device tab's restart button (restart())
    try { await api("/api/device/restart", { confirm: true }); message("재시작을 요청했습니다.", "success"); }
    catch (e) { message(e.message, "error"); }
  } finally { gitReboot.busy = false; }
}

function gitRebootClick() {
  rebootNow((kw.git && kw.git.stage) || { phase: "none" });
}

// ---- network ----
const VPN_TEXT = {
  notInstalled: "설치 안 됨", installing: "설치 중", installFailed: "설치 실패", starting: "켜는 중", authorizing: "로그인 기다림",
  approvalRequired: "관리 화면 승인 기다림", connected: "연결됨", stopped: "꺼짐", needsLogin: "등록 안 됨",
  daemonUnavailable: "쓸 수 없음", gatewayUnavailable: "쓸 수 없음",
};

function renderNetwork(doc) {
  $("kw-wifi").textContent = doc.wifi && doc.wifi.address ? "콤마 Wi-Fi 주소 " + doc.wifi.address : "Wi-Fi 주소 없음";
  const vpn = doc.vpn || { state: "notInstalled" };
  const box = $("kw-vpn");
  box.textContent = (VPN_TEXT[vpn.state] || vpn.state) + (vpn.host ? " · " + vpn.host : "");
  box.className = "kw-state " + (vpn.state === "connected" ? "success" : vpn.state === "installFailed" ? "error" : "waiting");
  show($("kw-vpn-login"), Boolean(vpn.loginUrl));
  if (vpn.loginUrl) $("kw-vpn-url").href = vpn.loginUrl;
  const state = vpn.state;
  // KOVA kova_kovaweb_1216_webfix W2: a page open at the VPN address does not change the VPN (that would cut the page) - the
  // buttons go and the reason shows; on the Wi-Fi page the VPN address it can also be opened at
  const here = Boolean(doc.viaVpn);
  show($("kw-vpn-here"), here);
  show($("kw-vpn-connect"), !here && (state === "stopped" || state === "needsLogin" || state === "starting"));
  show($("kw-vpn-stop"), !here && (state === "connected" || state === "authorizing" || state === "approvalRequired"));
  show($("kw-vpn-disconnect"), !here && ["connected", "authorizing", "approvalRequired", "stopped", "starting", "gatewayUnavailable"].includes(state));
  const reach = $("kw-vpn-address");
  const also = !here && state === "connected" && vpn.host;
  reach.textContent = also ? "VPN 이 켜져 있는 동안 " + vpn.host + ":" + (window.location.port || "8085") + " 로도 열립니다(그 주소에서 한 번 더 등록)." : "";
  show(reach, Boolean(also));
  const lab = doc.lab || {};
  const keyText = { installed: "연구실 키 있음", missing: "연구실 키 없음", outdated: "옛 연구실 키 — 넣기를 누르면 바꿈" };
  $("kw-lab").textContent = lab.error ? lab.error : !lab.key ? "쓸 수 없음" :
    (keyText[lab.key.state] || lab.key.state) + (lab.ssh && lab.ssh.enabled ? " · SSH 켜짐" : " · SSH 꺼짐");
}

async function loadNetwork() {
  const doc = await api("/api/network");
  renderNetwork(doc);
  watchVpn(doc);
}

// KOVA kova_kovaweb_1216_fix2 [인증 고침 A2] (비서실장님 코드 검토): the VPN moves on after an answer - Tailscale's login address
// comes later. While the state is one of VPN_WAITING without a login address the page reads it again every VPN_POLL.everyMs, up to
// VPN_POLL.limitMs; it stops at a login address, at any other state, on an error, off this tab or logged out. Back on the page
// (visibilitychange, focus) it reads it at once. The login address stays a link the user opens (never opened by itself).
// KOVA: VPN 기다림 상태면 2초마다 최대 2분 다시 읽음 · 로그인 주소·다른 상태·오류면 멈춤 · 돌아오면 새로 읽음.
const VPN_WAITING = ["authorizing", "starting", "approvalRequired"];
const VPN_POLL = { everyMs: 2000, limitMs: 120000 };
const vpnWatch = { timer: null, until: 0, reading: false };

function vpnWaiting(doc) {
  const v = doc && doc.vpn;
  return Boolean(v && VPN_WAITING.includes(v.state) && !v.loginUrl);
}

function stopVpnWatch() {
  if (vpnWatch.timer !== null) clearTimeout(vpnWatch.timer);
  vpnWatch.timer = null;
}

function watchVpn(doc) {
  stopVpnWatch();
  if (!vpnWaiting(doc)) return;
  vpnWatch.until = Date.now() + VPN_POLL.limitMs;
  vpnWatch.timer = setTimeout(vpnTick, VPN_POLL.everyMs);
}

async function vpnTick() {
  vpnWatch.timer = null;
  if (kw.tab !== "network" || !kw.session || !kw.session.loggedIn || Date.now() >= vpnWatch.until) return;
  let doc;
  try {
    doc = await api("/api/network");
  } catch (e) {
    if (e.status === 401) await refreshSession().catch(() => {}); else message(e.message, "error");
    return;
  }
  if (kw.tab !== "network") return;
  renderNetwork(doc);
  if (vpnWaiting(doc) && Date.now() < vpnWatch.until) vpnWatch.timer = setTimeout(vpnTick, VPN_POLL.everyMs);
}

async function networkBack() {
  if (document.visibilityState !== "visible" || kw.tab !== "network" || !kw.session || !kw.session.loggedIn || vpnWatch.reading) return;
  vpnWatch.reading = true;
  try { await loadNetwork(); }
  catch (e) { if (e.status === 401) await refreshSession().catch(() => {}); else message(e.message, "error"); }
  finally { vpnWatch.reading = false; }
}

async function vpn(action) {
  if (action === "disconnect" && !window.confirm("VPN 등록을 지웁니다. 다시 쓰려면 새로 로그인해야 합니다. 계속할까요?")) return;
  try {
    const doc = await api("/api/vpn/" + action, {});
    renderNetwork(doc);
    watchVpn(doc);
    message("VPN: 요청했습니다.", "success");
  }
  catch (e) {
    if (e.code === "vpn_change_needs_wifi") message("이 화면은 VPN 주소로 열려 있어 VPN 을 바꾸지 않았습니다 — 콤마와 같은 Wi-Fi 에서 바꿔 주세요.", "warning");
    else message(e.message, "error");
  }
}

async function labInstall() {
  try { renderNetwork(await api("/api/lab/install", {})); message("연구실 키를 넣었습니다.", "success"); }
  catch (e) { message(e.message, "error"); }
}

// ---- device ----
function requestId() {
  const bytes = new Uint8Array(12);
  crypto.getRandomValues(bytes);
  return Array.from(bytes, (b) => b.toString(16).padStart(2, "0")).join("");
}

// KOVA kova_modelpick_1219 A: the comma model and the eGPU on their own lines, '지금' only for what really runs (offroad: the last
// drive), every reason in Korean, the stored state as it is. KOVA: 콤마 안·eGPU 두 줄, 실제로 돈 모델, 까닭 모두, 받은 상태 그대로.
const MODEL_STORED_TEXT = { builtin: "판에 듦", verified: "받아 둠", partial: "받다 멈춤", none: "안 받음" };
const EGPU_STATUS_TEXT = { connected: "연결됨", not_connected: "지금 안 보임(전에 본 적 있음)", never_seen: "한 번도 안 봄" };

function modelPlace(target) { return target === "egpu" ? "eGPU" : target === "comma" ? "콤마 안" : ""; }

function modelRan(name, target) { return (name || "이름 모름") + (modelPlace(target) ? " (" + modelPlace(target) + ")" : ""); }

function modelSummary(doc) {
  const current = doc.current || {};
  const hw = doc.hardware || {};
  const offroad = Boolean(doc.device && doc.device.offroad);
  const lines = ["콤마 안: " + ((current.commaModel && current.commaModel.displayName) || "이름 모름")];
  let egpu = EGPU_STATUS_TEXT[hw.egpuStatus] || "상태 모름";
  if (hw.egpuStatus === "load_failed")
    egpu = "연결됐지만 " + (offroad ? "지난 주행에" : "이번 시동에") + " 못 올림(" + (hw.egpuFailureText || hw.egpuFailure || "까닭 모름") + ")";
  lines.push("eGPU: " + egpu);
  const run = current.lastRun;
  if (!offroad && current.state === "running") lines.push("지금: " + modelRan(current.displayName, current.target));
  else if (!offroad && current.state === "loading") lines.push("지금: 큰 모델 올리는 중");
  else if (!offroad) lines.push("지금: 확인 중");
  else lines.push("지난 주행: " + (run && run.target ? modelRan(run.displayName, run.target) : "기록 없음"));
  const chosen = (doc.models || []).find((m) => m.isCurrent);
  if (chosen && hw.egpuSeen) lines.push("고른 eGPU 모델: " + chosen.displayName);
  if (doc.next) lines.push("다음 시동: " + (doc.next.displayName || doc.next.modelId));
  return lines;
}

function modelCanPick(m) { return Boolean(m.request && (m.request.allowed || m.request.meteredConsentAllowed)) && !m.isNext; }

function modelNote(m) {
  const tags = [];
  if (m.isRunning) tags.push("지금 달리는 중");
  else if (m.isCurrent) tags.push("고른 모델");
  if (m.isNext) tags.push("다음 시동");
  tags.push(MODEL_STORED_TEXT[m.stored] || String(m.stored));
  return tags.join(" · ");
}

function modelWhyNot(m) {
  if (modelCanPick(m) || m.isNext) return "";
  const texts = (m.reasonTexts && m.reasonTexts.length ? m.reasonTexts : m.unselectableReasons) || [];
  return texts.length ? "고를 수 없음: " + texts.join(", ") : "";
}

function renderModels(doc) {
  kw.models = doc;
  const next = doc.next;
  const summary = $("kw-models-current");
  summary.replaceChildren();
  for (const line of modelSummary(doc)) {
    const div = document.createElement("div");
    div.textContent = line;
    summary.appendChild(div);
  }
  const unschedule = doc.actions && doc.actions.unschedule;
  show($("kw-models-unschedule"), Boolean(next && unschedule && unschedule.allowed));
  const list = $("kw-models-list");
  list.replaceChildren();
  if (!(doc.models || []).some(modelCanPick)) {
    const none = document.createElement("p");
    none.className = "kw-muted kw-models-none";
    none.textContent = "지금 이 판에서 고를 수 있는 모델이 없습니다.";
    list.appendChild(none);
  }
  for (const m of doc.models || []) {
    const row = document.createElement("div");
    row.className = "kw-row";
    const text = document.createElement("div");
    text.className = "kw-grow";
    const name = document.createElement("div");
    name.className = "kw-name";
    name.textContent = m.displayName + " " + m.version;
    const note = document.createElement("div");
    note.className = "kw-small kw-muted";
    note.textContent = modelNote(m);
    text.append(name, note);
    const why = modelWhyNot(m);
    if (why) {
      const whyEl = document.createElement("div");
      whyEl.className = "kw-small kw-muted";
      whyEl.textContent = why;
      text.appendChild(whyEl);
    }
    const pick = document.createElement("button");
    pick.textContent = "다음 시동 때 이 모델";
    pick.disabled = !modelCanPick(m);
    pick.addEventListener("click", () => modelRequest(m));
    row.append(text, pick);
    list.appendChild(row);
  }
}

async function loadModels() { renderModels(await api("/api/models")); }

async function modelRequest(m) {
  if (m.request.meteredConsentAllowed && !window.confirm("데이터 요금이 나가는 망입니다. 그래도 받을까요?")) return;
  try {
    await api("/api/models/request", { requestId: requestId(), expectedRevision: kw.models.revision, modelId: m.modelId,
      sha256: m.sha256, schedule: true, allowMetered: Boolean(m.request.meteredConsentAllowed) });
    message("요청했습니다. 받은 뒤 다음 시동 때 작동합니다.", "success");
  } catch (e) { message(e.message, "error"); }
  await loadModels().catch(() => {});
}

async function modelUnschedule() {
  try {
    await api("/api/models/unschedule", { requestId: requestId(), expectedRevision: kw.models.revision });
    message("다음 시동 예약을 취소했습니다.", "success");
  } catch (e) { message(e.message, "error"); }
  await loadModels().catch(() => {});
}

async function restart() {
  if (!window.confirm("지금 콤마를 재시작할까요? 주행 중이면 조향·가감속이 곧바로 끝납니다.")) return;
  try { await api("/api/device/restart", { confirm: true }); message("재시작을 요청했습니다.", "success"); }
  catch (e) { message(e.message, "error"); }
}

async function logout() {
  // KOVA webfix W3: '이 브라우저 등록 해제' (the route keeps its name) - asked first, the way back is the code in the car
  if (!window.confirm("이 브라우저 등록을 해제합니다. 다시 쓰려면 콤마 화면 코드로 다시 등록해야 합니다. 계속할까요?")) return;
  // KOVA final F3: a refused or failed request leaves the cookie and the registration (the comma clears the cookie only in
  // its answer after the revoke), so the page stays as it is and says so; the done line only when the comma took it and the
  // session read again says this browser is not registered.
  try { await api("/api/logout", {}); }
  catch (e) { message("이 브라우저 등록을 해제하지 못했습니다 — " + e.message, "error"); return; }
  try { await refreshSession(); }
  catch (e) { message("등록 해제 결과를 확인하지 못했습니다 — 페이지를 새로 고쳐 확인해 주세요.", "error"); return; }
  if (kw.session && kw.session.loggedIn === false) message("이 브라우저 등록을 해제했습니다.", "success");
  else message("등록 해제가 확인되지 않았습니다 — 이 브라우저는 아직 등록돼 있습니다.", "error");
}

// ---- tabs ----
async function openTab(tab) {
  kw.tab = tab;
  stopVpnWatch();
  stopGitWatch();
  for (const button of document.querySelectorAll("nav.kw-nav button")) {
    if (button.dataset.tab === tab) button.setAttribute("aria-current", "page"); else button.removeAttribute("aria-current");
  }
  for (const section of document.querySelectorAll("section[data-part]")) show(section, section.id === "kw-" + tab);
  message("");
  try {
    if (tab === "settings") await loadSettings();
    else if (tab === "git") await loadGit(false);
    else if (tab === "network") await loadNetwork();
    else if (tab === "models") await loadModels();
  } catch (e) {
    if (e.status === 401 && kw.session && kw.session.loggedIn) await refreshSession(); else message(e.message, "error");
  }
}

async function refreshSession() {
  stopVpnWatch();
  stopGitWatch();
  kw.session = await api("/api/session");
  const loggedIn = kw.session.loggedIn;
  const device = kw.session.device || {};
  $("kw-dot").classList.toggle("on", loggedIn);
  $("kw-drive").textContent = device.offroad ? "시동 꺼짐" : device.parked ? "주차" : "주행 중";
  show($("kw-login"), !loggedIn);
  show($("kw-vpn-first"), !loggedIn && Boolean(kw.session.viaVpn));
  show($("kw-nav"), true);
  const parts = new Set(kw.session.parts || []);
  for (const button of document.querySelectorAll("nav.kw-nav button")) show(button, parts.has(button.dataset.tab));
  show($("kw-pair-start"), !loggedIn && parts.has("owner"));
  for (const id of ["kw-git-prepare", "kw-git-cancel", "kw-git-reboot", "kw-vpn-connect", "kw-vpn-stop", "kw-vpn-disconnect",
                     "kw-lab-install", "kw-restart", "kw-logout"]) $(id).disabled = !loggedIn;
  const first = parts.has(kw.tab) ? kw.tab : ["settings", "git", "network", "models", "device"].find((t) => parts.has(t));
  if (first) await openTab(first);
}

let sessionStarting = false;
async function connectPage() {
  if (kw.session || sessionStarting) return;
  sessionStarting = true;
  try { await refreshSession(); }
  catch (e) {
    message(e.status ? e.message : "콤마에 연결하지 못했습니다. 같은 와이파이 또는 VPN에 연결하고 콤마 주소를 확인하세요. 다시 연결하거나 이 화면으로 돌아오면 재시도합니다.", "error");
  } finally { sessionStarting = false; }
}

document.addEventListener("DOMContentLoaded", () => {
  bindSettingsTools();
  $("kw-pair-start").addEventListener("click", pairStart);
  $("kw-pair-add").addEventListener("click", () => pairConfirm("add"));
  $("kw-pair-recover").addEventListener("click", () => pairConfirm("recover"));
  $("kw-git-prepare").addEventListener("click", gitPrepare);
  $("kw-git-cancel").addEventListener("click", gitCancel);
  $("kw-git-reboot").addEventListener("click", gitRebootClick);
  $("kw-git-refresh").addEventListener("click", () => loadGit(true).catch((e) => message(e.message, "error")));
  $("kw-vpn-connect").addEventListener("click", () => vpn("connect"));
  $("kw-vpn-stop").addEventListener("click", () => vpn("stop"));
  $("kw-vpn-disconnect").addEventListener("click", () => vpn("disconnect"));
  $("kw-lab-install").addEventListener("click", labInstall);
  $("kw-restart").addEventListener("click", restart);
  $("kw-models-unschedule").addEventListener("click", modelUnschedule);
  $("kw-logout").addEventListener("click", logout);
  for (const button of document.querySelectorAll("nav.kw-nav button")) button.addEventListener("click", () => openTab(button.dataset.tab));
  document.addEventListener("visibilitychange", networkBack);
  window.addEventListener("focus", networkBack);
  document.addEventListener("visibilitychange", gitBack);
  window.addEventListener("focus", gitBack);
  window.addEventListener("online", gitBack);
  window.addEventListener("online", connectPage);
  window.addEventListener("focus", connectPage);
  connectPage();
});

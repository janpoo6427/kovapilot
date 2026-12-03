# KOVA Params contract

`kova_params` is the versioned user-settings contract shared through the KovaLink gateway. The bundled catalog owns presentation metadata; the persistent `KovaParams` entry owns only current values and a monotonic revision.

## Catalog

The catalog is `openpilot/kovapilot/config/kova_params.json` and follows `kova_params.schema.json`.

- `groups` organize settings without encoding UI layout.
- `title` and `description` contain text for every declared locale.
- `type` and `defaultValue` define the value contract.
- `risk`, `applyPolicy`, and `availability` support safety-aware gateway behavior.
- Unknown catalog fields are allowed so later metadata can be added compatibly.
- `integer` and `number` settings may declare inclusive `minimum`/`maximum`, a positive `step`, and a localized `unit`. The store rejects defaults and updates outside the range.
- Bundled settings use numeric values. `enum` settings declare unique integer `options` and may declare localized `optionTitles`. Options `[0, 1]` with `"control": "switch"` render as a switch in KovaLink. Values match the exact JSON type.
- Optional `dependencies` describe prerequisites. A stored setting dependency uses `setting` and `equals`. A device condition uses `condition`, with an optional `setting` linking to the related preference. Each entry has a localized `title`.

The first sample is `steering.always_on` (`항시 조향`). It defaults to `0`, can be saved anytime and applies from the next start: card sets `ALT_EXP_ALWAYS_ON_LATERAL` (1024) in `CarParams.alternativeExperience` on supported Hyundai/Kia/Genesis vehicles, panda safety then allows lateral control after a driver engagement without cruise (also while braking, which only ends cruise; never at standstill or with invalid RX checks), and selfdrived runs `kovapilot/bridges/always_lateral_runtime.py`. When always-on lateral turns off by the LFA button or by a gear change out of Drive (N, P or R) alone, it shows the small "Always-on Steering Off" alert with the short disengage sound; any other cause, also a real fault (another soft or immediate disable, panda refusing our steering, driver monitoring) at the same moment as a gear change, warns with "TAKE CONTROL" (janpoo 11/28).

## Persistent state

The `KovaParams` Params key is JSON:

```json
{
  "schemaVersion": 1,
  "revision": 1,
  "values": {
    "steering.always_on": 1
  }
}
```

Writes require the caller's `expectedRevision`, reject stale updates, validate the exact declared type, enforce the apply policy, and use a blocking Params write. Invalid stored state fails closed and is not silently replaced.

Before starting the managed processes, the manager initializes missing settings and persists older switch and brightness selections as numbers. It preserves the revision and skips the write when the settings already use the current format. Once the manager has started, the gateway owns user updates through one shared `KovaParamsStore`. Its lock and revision check serialize writes within that process.

The gateway read response should use `KovaParamsStore.document()`, which returns the full catalog plus `revision`, each current `value`, and `applyStatus`. The gateway adds a read-only `device` object (`{"offroad": bool}`, read from the device's own `IsOffroad`) to read and successful update responses so KovaLink can lock offroad-only settings before sending; the update handler still enforces the policy itself. The gateway write handler should call `update()` with the device's authoritative offroad state; it must not trust an offroad flag supplied by KovaLink.

The `aiohttp` Gateway in `openpilot/kovapilot/gateway` exposes `GET /v1/health`, `GET /v1/kova-params`, and `POST /v1/kova-params/update`. It starts automatically on comma. Local-network sessions can save writable catalog settings, including control preferences. The Gateway enforces each setting's access and policies. See [KovaLink Gateway](KOVALINK_GATEWAY.md) for the transport modes.

The Gateway appends a `state` to each dependency in read and successful update responses. States are `met`, `unmet`, `pendingRestart`, `pendingConsumer`, `unsupported`, and `unknown`. For openpilot longitudinal control, it distinguishes the saved preference from the mode selected by the current vehicle session. Dependency results explain availability in the app and do not change stored preferences or replace the runtime's existing control checks.

## Development transport test

`tools/kovapilot/kovalink_gateway_dev.py` runs the same loopback-only application with an optional fixture catalog (`openpilot/kovapilot/tests/fixtures/kova_params_e2e.json`). It refuses to start without an isolated `PARAMS_ROOT` and always binds `127.0.0.1`. KovaLink's end-to-end transport test drives it and the real `python -m openpilot.kovapilot.gateway` entry point.

## Automatic cruise

`engagement.auto_cruise` (automatic cruise, janpoo 11/29: vault `10-Rules/FEATURE_DEFINITIONS.md`; it replaces
`engagement.auto_engage` "automatic engagement", whose saved value is not carried over) defaults to Off. It turns cruise on
(MAIN too when it is off) at the accelerator press in Drive and again at the accelerator after a brake press ended cruise;
steering follows always-on steering (it turns on with cruise when it is off). With it off, cruise ended by the brake needs
the driver button; always-on steering continues.

### openpilot longitudinal

The setting Changes are saved while stationary in Park with driver assistance disengaged and loaded at the start of the next vehicle session. The Gateway exposes steering and cruise separately in `runtimeStates`.

The automatic request is made at the moment the accelerator is pressed in Drive after an observed Park state in the vehicle session, also when pulling away from a stop (janpoo 11/27 22:28, 23:12); Reverse or Neutral before Drive keep it waiting. The system checks (initialized, fresh services, CAN, cruise available, no faults) must have held for 1 s before the press, in any gear. Driver monitoring is not one of them: its state, alerts and messages are not looked at (janpoo 11/28 00:23). At the start itself the brake, brake hold, parking brake, buttons, the entry events (NO_ENTRY, PRE_ENABLE, SOFT_DISABLE), a stopping plan and FCW are checked; the driver steering, also at a large angle, does not block it, and the start goes into the normal override state. The request waits up to 1.5 s while the pedal stays pressed for panda authority. The set speed starts at the current speed (at least 8 km/h) and follows the held pedal, so openpilot continues from the current speed and acceleration after the release. CANCEL, MAIN, LFA turning always-on lateral off, a complete disengagement, or a restart of selfdrived in the same vehicle session end automatic attempts for that session. Events that selfdrived raises itself apply as for a manual start (for example tooDistracted while monitoring is on and locked out).

During an active engagement, the existing control loop continues to handle temporary steering and accelerator overrides. The automatic request does not grant independent steering or stock cruise authority.

### Pedal resume (Hyundai/Kia/Genesis CAN FD with openpilot longitudinal)

With `engagement.auto_cruise` On at the start of a vehicle session, card also sets the panda flag `ALT_EXP_PEDAL_RESUME`. Panda then allows controls on the driver's own brake release or accelerator press or release seen on the car bus, while TCS reports cruise available and no CANCEL was pressed since the last SET/RES. Brake, CANCEL and cruise unavailable still end control authority at once; if openpilot does not engage, the heartbeat check ends it within about 3 seconds.

`selfdrived` requests engagement at those moments with the carrot automatic-cruise start conditions (`selfdrive/car/cruise.py` `_update_cruise_state`): brake release while moving; brake release at a standstill with a lead closer than 20 m and the wheel under 20 degrees; accelerator press or release at any speed (no 30 km/h floor, janpoo 11/28), unless the accelerator disengages (`DisengageOnAccelerator`); an accelerator press or release with a lead closer than 0.8 s of travel only below 1 m/s. A press that cannot start (for example with a turn signal on) is checked again at the release. Carrot starts on the accelerator release with an AutoGasCancelSpeed floor (30 km/h); that floor is not used. Engaging while the accelerator is still pressed starts in the normal accelerator override, so openpilot accelerates only after the release. The set speed of such an engagement follows carrot (janpoo 11/30 19:09, `kovapilot/longitudinal/resume_set_speed.py`), by the driver moment of the last 1.6 s: a brake release while moving sets the current speed; a brake release at a standstill keeps the set speed of before (the current speed, at least 8 km/h, when there is none, for example after MAIN off); the accelerator (press, release or held, with no cruise button during the press) sets the current speed (carrot takes the lower of the current and its set speed but raises its set speed to the current speed while disengaged); RES/+ returns to the higher of the set speed of before and the current speed, and sets the current speed when there is none (the first RES after starting or after MAIN off, janpoo 11/30 21:57; before at least 40 km/h or `InitialCruiseSpeedKph`, so the first RES at 20 km/h sped up to 40). Speeds are the cluster speed, rounded, at least 8 km/h, at most 145 km/h. SET/-, the MAIN start and other engagements set the current speed too (janpoo 11/30 20:25; before at least 40 km/h or `InitialCruiseSpeedKph`, so SET at 20 km/h sped up to 40); `InitialCruiseSpeedKph` no longer sets the speed with openpilot longitudinal (every engagement takes one of the speeds above); the key and its settings item are kept. Before, a brake release took the SET rule: released at 20 km/h it set 40 km/h and accelerated. With `cruise.accelerator_sync` On the set speed follows the speed while the pedal stays held after an accelerator engagement, like the accelerator sync during cruise, and keeps the value reached after the release. It does not start with a turn signal on, the wheel at 70 degrees or more, brake hold or the parking brake, outside Drive or in the first 20 s in Drive, within 5 s of holding the accelerator while slowing, or after CANCEL until SET/RES. The MAIN and LFA buttons do not block it. The request waits up to 0.5 s for panda authority and goes through the normal entry checks. Carrot's other automatic starts (soft hold at a stop, forward collision distance, desired speed, traffic light) are not made.

### Stock longitudinal (Hyundai/Kia CAN FD angle steering with camera SCC)

With `engagement.auto_cruise` On at the start of a vehicle session, card sets the panda flag `ALT_EXP_STOCK_AUTO_CRUISE`
(512). After ignition and at every stop in Park (brake pedal released) the car controller (opendbc
`hyundai/stock_auto_cruise.py`) turns the camera MAIN and LFA on in advance, once each per Park stop and never against
the camera state or a driver press there (janpoo 11/29, option (a); `STANDBY_IN_PARK` False is option (b): MAIN with the
start). In Drive it presses SET (CRUISE_BUTTONS SET_DECEL, the current
speed) towards the camera like a driver press (3 copies 20 ms apart, panda holds back the driver frames in between), and
MAIN first while the camera cruise MAIN (SCC_CONTROL MainMode_ACC) is off, like carrot (carrot presses RES_ACCEL and never
MAIN). A start is made in Drive at the accelerator press, and as carrot at its release; while the pedal stays pressed it
waits for the carrot conditions: no brake, brake hold or parking brake, a lead or above 10 km/h, the wheel below 70
degrees, no turn signal. One MAIN and one SET at most per start, a new press 1 s after the last, nothing for 1 s after a
driver cruise button. CANCEL, or MAIN pressed by the driver while the camera MAIN is on, locks it until SET or RES, the
cruise turning on again (also by MAIN) or Park.
DisengageOnAccelerator or turning the setting off stop it at once. panda allows the copies only on this configuration
with the flag, with the camera cruise off, the brake released and the accelerator pressed or released within 0.5 s (SET
only with the camera MAIN on, MAIN only with it off; MAIN without the accelerator and LFA only standing still), and still
allows controls only when the camera cruise state turns
on, with an accepted SET or MAIN copy counted as the recent cruise button (as after a driver SET or MAIN). openpilot then
engages on the stock cruise as usual. On the Ioniq 9 the driver MAIN press turns the camera MAIN on and engages at once
(all 5 starts in rlog 7a4, 2026-11-29), so with MAIN off the MAIN copy alone starts the cruise; SET from the standby after a
brake (ACCMode 4) was not used in that log and is not verified in the car.

## Automatic lane change

`steering.auto_lane_change` (`자동 차선 변경`) defaults to `0`. Off keeps the stock `DesireHelper` (turn signal, then a nudge on the wheel). On, `openpilot/kovapilot/lateral/auto_lane_change.py` lets a lane change start without the nudge a start delay after the driver turns on one turn signal (by driving personality, 1 s on standard; see Driving personality weights), only while openpilot is engaged (not always-on steering alone), at 30 km/h or more (`AUTO_LANE_CHANGE_MIN_SPEED`), with driver monitoring off or not warning, and once per turn signal. Braking or steering the other way before the start cancels it for that turn signal. It applies at once outside a lane change. The Gateway condition `blindSpotMonitor` is `met` on Hyundai/Kia/Genesis vehicles with `HAS_BSM`.

The side lane is judged by side-lane sources combined in `side_lane_clear`: the blind-spot monitor (required: `carState.blindspotFresh`, clear on that side for 1 s), the model's side lane (next lane line probability > 0.5 and 2.5 m to it and to the road edge 1 s ahead, for 0.2 s) and `RadarTrackSource`, which has no data yet and changes nothing. Without a blind-spot monitor or with its frame stopped (`blindspotFresh` false for 0.5 s) only the nudge works. During an automatic lane change, a blind-spot warning on the target side, braking, steering the other way, disengaging or a stale blind-spot frame cancels it; before the car crosses the line modeld replaces the model curvature with the return to the original lane (janpoo 11/30 21:13, 21:19): a planned path back to the lane centre in about 2 s with the steering wheel angle changing at most 10 degrees per second (longer when that rate needs it, as for a large offset at low speed), 1 s and 20 degrees per second when a car comes from behind on that side more than 30 km/h faster or reaches the car within 3 s (stock rear cell); the original lane is followed also when the model relabels its lane lines, and while the driver steers back towards it openpilot follows the car; the return ends when the car is within 0.3 m of the centre for 1 s and the model's lane change probability is below 0.02. After crossing (the car centre 0.3 m past the line, or the model relabels the lines), the lane change finishes in the new lane, also when the turn signal goes off. One lane per turn signal: when a lane change ends with the signal still on, the car keeps the new lane; the next one needs the signal off and on again. `modelV2.meta.kovaAutoLaneChange` (`pending`, `waiting`, `returning`, `edgeLane`) drives the `autoLaneChange` alert.

Outermost lane (janpoo 2026-11-30): an automatic start (lane change mode 2) does not go towards the side where the navigation app reports no lane, the leftmost lane (`currentLane` 1) going left or the rightmost (`currentLane` = `laneCount`) going right (`kovaNavigation.laneValid` / `laneCount` / `currentLane` from the app's `lane_current` item within 2 s, `kova_navi_v2.LANE_TIMEOUT_NS`; 1 the leftmost as carrot's lane strip draws it, not yet checked against a drive log). The camera's outermost lane blocks through the model side-lane check above. `edgeLane` shows `Leftmost Lane: No Auto Lane Change` / `Rightmost Lane: No Auto Lane Change` (Korean `맨 왼쪽 차선: 자동 차선 변경 안 함`). Without lane info only the camera and radar decide; the nudge and the driver's own lane changes are unchanged.

## Automatic turn signal

`steering.auto_blinker` (`자동 방향지시등`) defaults to `0` (off); `1` lights the turn signal for navigation turns and ramps, `2` also while openpilot changes lanes. It replaced `navigation.auto_blinker` (0 off / 1 on, never available): a saved old value moves to the new key (0 to 0, 1 to 1) and the old key is dropped as retired. `openpilot/kovapilot/navigation/nav_blinker.py` (modeld) turns the carrot-compatible app's turn and ramp guidance (`kovaNavigation.current`, TMAP turn codes as carrot `_update_tbt`) into a turn signal (janpoo 2026-12-03): intersection turns (left 12, 16, 17, 44, 75, 76 / right 13, 19, 18, 43, 73, 74) about 7 s before the guide point (`carState.vEgo` x 7 s, at least 30 m and at most 100 m: 100 m at 60 km/h, 78 m at 40 km/h, 30 m at 10 km/h or stopped), ramps (entrances and exits, left 102, 105, 112, 115 / right 101, 104, 111, 114) 100 m before it; forks the car may pass straight (6, 7, 117, 118, 123, 124), U-turns, rotaries, tollgates and merges are not lit. Once on it stays on when the car slows down. It goes off once the wheel is back within 20 degrees while moving (above 1 km/h) after the wheel was 30 degrees that way while the car's heading (`carControl.orientationNED`) had turned 20 degrees that way, or 30 m past the point, or after 300 s, also in the outermost lane; with `2` also during `laneChangeStarting`. Only in Drive with openpilot steering and the driver's stalk at rest and known (`carState.blinkerStalkFresh`); stopped at a light, `carControl.latActive` false only for the stop (steering requested as controlsd `steering_requested`, no steering fault) keeps the turn signal on and lights a guide point within its start distance (turns 30 m when stopped, ramps 100 m; the lane change signal still needs `latActive`). The stalk, the other turn signal, a cruise cancel or lost navigation (2 s) stop it at once. The lamp openpilot lights is not the driver's turn signal for `DesireHelper` and the automatic lane change (`driver_blinkers`), so it never starts a lane change. `modelV2.meta.kovaTurnSignal` goes to `CarControl.kovaLeftTurnSignal` / `kovaRightTurnSignal`. The Gateway condition `blinkerOutput` is `met` on cars with `CarParams.kovaSpasBlinker` (Hyundai/Kia CAN-FD camera SCC with SPAS1 0x165 24 bytes, SPAS2 0x16A 32 bytes and the stalk frame 0x3C1 on the car bus, opendbc `car/hyundai/spas_blinker.py`). card sets the panda flag `HyundaiSafetyFlags.CANFD_SPAS_BLINKER` (2048) for the session when the setting is on (`kovapilot/vehicle/auto_blinker.py`); opendbc then answers each of the parking ECU's SPAS frames with one frame carrying the stock counter + 1 and SPAS2 `BLINKER_CONTROL` 3 / 4, which panda passes only within 10 ms of the stock frame. Turning it on applies from the next start, turning it off at once.

## Lane centering

`steering.lane_centering` (`차로 가운데 보정`) defaults to `0` (off); `1` is carrot `LanelessCentering` 100 % (kova_lanemode2_1202, janpoo 2026-12-02). `openpilot/kovapilot/lateral/lane_centering.py` ports the carrot Rust laneless centring (ajouatom/openpilot 1792e639 `controlsd/src/centering.rs`) to modeld at 20 Hz with the same values in seconds: on top of the model curvature a small curvature toward the centre of the ego lane (`laneLines` 1 and 2), the pure pursuit of the model path 2 s ahead (15-50 m) onto the lane centre plus an integral of the car offset 5 m ahead, capped at 0.15 m/s^2 on a straight road plus 0.15 per m/s^2 of the road lateral acceleration (counted to 3), smoothed over 0.5 s, at most 0.4 m/s^2 per second, in over 1 s and out over 0.5 s. Only above 30 km/h with both lines at 0.5 or more and 2.6-4.3 m apart, a road gentler than an 80 m radius (50 m with both lines at 0.6 or more), the car within 0.8 m and the path within 0.6-0.9 m of the lane centre (1.5 m and 2.0 m with sure lines in curves), and not for 1 s after the lane centre jumps more than 0.7 m. KOVA keeps the car inside (kova_lanemode3_1202, janpoo 2026-12-02): when the car already is past the lane centre to the left (the centre line side) or, in a curve (road lateral acceleration over 0.5 m/s^2), to its outside, the correction toward that side is cut to 0 in that frame and the integral does not grow toward it; the correction back toward the centre stays. KOVA conditions: openpilot steering (`carControl.latActive`, always-on steering without cruise the same), no driver steering and 1 s after, no driver turn signal, lane change (also waiting), automatic lane change, return after a cancel (`AutoLaneChange.returning`), navigation turn signal (`modelV2.meta.kovaTurnSignal`) or model turn / lane change desire (0.2), and 2 s after them. modeld adds it to `modelV2.action.desiredCurvature` after the model curvature (the model's own `prev_action` stays uncorrected) and before `AutoLaneChange.return_curvature`, which still overwrites it; with `0` the curvature is not touched. `modelV2.meta.kovaLaneCentering` (off / idle / active / fading) and `kovaLaneCenteringAccel` (m/s^2, + right) log it. The cluster LKA icon (Hyundai CAN-FD `CCNC_0x161` `LKA_ICON`, `hudControl.laneCentering`) does not follow this setting (kova_lkaicona_1203, janpoo 2026-12-03, plan A): while openpilot steers it is green after both lane lines next to the car (`modelV2.laneLineProbs` 1 and 2) were above 0.5 for more than 1 s and gray after they were not for more than 1 s (one line only is not seen), the same with `0` and `1` (`kovapilot/hud/lane_display.py` `lka_icon_lines_seen`, held by `CenteringIcon`); without openpilot steering the camera's icon stays (panda takes these bits only with lateral control). Applies at once (read every second).

## Driving personality weights

There is no separate setting for these. They follow `LongitudinalPersonality` (the comma Driving Personality, the distance button levels 1-4: aggressive, standard, relaxed, moreRelaxed); the table is `openpilot/kovapilot/config/personality_weights.py`, and standard is the behaviour before the weights existed (except the launch below, which janpoo set for every level).

- Automatic lane change start delay after the turn signal: 0.7 / 1.0 / 1.3 / 1.5 s. The blind-spot clear time (1 s), the model lane check and the other start and cancel conditions do not change.
- Launch from a standstill (openpilot longitudinal only, janpoo 2026-11-30; `openpilot/kovapilot/longitudinal/launch_profile.py`, one state stopped, hold, ramp, done for every departure with or without a lead):

| Level | Start hold | Hold after a stopped lead leaves | Until the car moves | Acceleration rise | Acceleration cap (to 20 km/h) |
|---|---|---|---|---|---|
| 1 aggressive | 0 | none | no limit | no limit | 2.0 m/s² (as before) |
| 2 standard | 0 | none | no limit | 1.6 m/s³ | 1.6 m/s² |
| 3 relaxed | 0.3 s | 0.3 s | 0.4 m/s² | 1.0 m/s³ | 1.2 m/s² |
| 4 moreRelaxed | 0.6 s | 0.65 s | 0.3 m/s² | 0.6 m/s³ | 0.9 m/s² |

  The start hold counts from the moment the planner first wants to move; during the holds the stop request stays on, and while the car still stands it stays on until the command reaches the 'until the car moves' value (levels 3 and 4; levels 1 and 2 the planner's 0.1 m/s² stop line), so the car does not roll back. The car counts as moving from 0.3 m/s (the standstill flag may flicker while the wheels start to turn; that is not a new launch). A target at or under 0 for less than 0.5 s keeps the start hold running. The cap opens linearly to 2.0 m/s² between 20 and 40 km/h; the state ends at 40 km/h and starts again at the next standstill. It follows the current level, also when it changes while driving. Level 1 departs exactly as before.
- Leaving a turn (openpilot longitudinal only, janpoo 2026-11-30; the same state and the same table as the launch, no separate setting): while the car drives through a turn (lateral acceleration 1.0 m/s² or more, or a path radius of 50 m or less, the larger of the steering curvature and the model's planned curvature; straight again under 0.5 m/s² and a 100 m radius for 0.5 s) the acceleration is at most the level's cap and rise above, and at most √(2.0² − lateral acceleration²) at any speed: a 15 m radius at 15 km/h leaves about 1.6 m/s², at 20 km/h nothing. Once straight it continues like a launch: the level's cap up to 20 km/h, opened to 2.0 m/s² by 40 km/h, ended at 40 km/h. Level 1 keeps no cap or rise limit there, only the turn limit.
- A curve or navigation turn speed cap whose input stops counting (under 3 m/s, a stale input) is released at the cruise jerk limit like an expired cap, instead of disappearing at once.

The launch and leaving a turn run while openpilot longitudinal is engaged (selfdriveState active, carControl enabled and longActive); the carControl cruise cancel flag is not a condition, because controlsd sets it while the car cruise state is on, which on cars without PCM cruise is almost the whole engagement (log 7b5), so before janpoo 11/30 21:57 (1A) neither ran there. The curve and navigation turn speed caps keep that flag. The launch only lowers the planner target (the minimum of the lead MPC, cruise, model and speed caps). The lead hold requires the same continuously tracked, radar-matched lead (20 m ahead, 1 m to the side) to stand still and then move away; a lost or replaced lead keeps the hold. The normal stop decision, deceleration requests, driver inputs (the pedals end it at once), and accelerator limits take priority. Stock ACC keeps its existing behavior. How the request is sent to the car (opendbc, panda, JerkUpperLimit 3.0) is unchanged.

`cruise.lead_restart_response` (Off / Slow / Normal / Fast) was removed. A saved value is ignored and dropped the next time the settings are saved or initialized.

## Display: onroad screen brightness

`display.onroad_brightness_mode` uses `0` for auto, `1` for auto (dark), and `2` for fixed. It defaults to `0`. `display.onroad_brightness_fixed` (`화면 밝기`, screen brightness) uses integers from 10 to 100 percent, with a step of 5 and a default of 100. It is the level in `fixed` and the maximum in `auto` and `auto_dark`, so it has no mode condition and can be changed in every mode. Saved values are kept as they are (an install that saved 20 before gets a maximum of 20 in auto); only a fresh install starts at 100, which keeps auto identical to upstream. Both settings have `risk: display` and `applyPolicy: immediate`, so KovaLink may change them while driving.

- The consumer is `openpilot/kovapilot/display/brightness.py`. The UI reads `KovaParams` in its 5 Hz params thread with a tolerant reader: an unreadable or invalid value falls back to `auto` instead of failing, because this is display-only.
- The upstream auto-brightness pipeline is unchanged (camera exposure, CIE curve, 10 s filter, backlight floor of 30 %, UI dim overlay below the floor). `onroad_brightness()` only maps the filtered upstream value to the selected target, right before the floor/dim step in `Device._update_brightness`.
- `auto`: `min(upstream, screen brightness)`. At 100 % it is identical to upstream for every input.
- `auto_dark`: rescales the upstream range `[BRIGHTNESS_MIN, 100]` to `[10, 100]`, so low light gets darker and daylight stays at 100 %, then caps it at the screen brightness. Without a live road-camera light estimate it keeps the upstream value, capped the same way.
- `fixed`: uses the screen brightness. Values below 30 % are produced by the dim overlay, not the backlight.
- While an onroad alert is shown (`selfdriveState.alertSize != none`) the result is never dimmer than upstream auto (the auto cap is lifted for the alert). Offroad brightness, the sleep timeout and display power are unchanged. Onroad screen-off is intentionally not offered.

## Display: onroad screen (clock)

`display.onroad_screen_mode` (`주행 중 화면`, onroad screen) uses `0` for driving (the camera view, as before) and `1` for clock. It defaults to `0`, has `risk: display`, `applyPolicy: immediate` and `savePolicy: anytime`, so KovaLink may change it while driving (kova_clockimpl_1203, janpoo 2026-12-03).

- The consumer is the comma 4 (mici) onroad page, `selfdrive/ui/mici/onroad/augmented_road_view.py` with `clock_view.py`; settings, clock text, placement and appearance live in `openpilot/kovapilot/display/screen_mode.py`. The UI reads it in its 5 Hz params thread with a tolerant reader: a missing or invalid value is `0`. Offroad, the home page and the comma 3X (tizi) UI are unchanged.
- `1` draws the clock where the camera was (right of the side panel): `HH:MM:SS` in 24 hours in Inter Bold and `2026.12.03 THU` below it in Inter Regular, all in English with the weekday in three capitals (janpoo 2026-12-03 17:08, kova_clockui_1203; the clock has no font of its own). Digits sit in fixed width cells, so the line never shakes. Until the wall clock is set (`system_time_valid`) it shows `--:--:--` only, the date line stays empty.
- The camera frames are neither received nor drawn, nor the path, HUD (set speed, torque bar) and confidence ball; the VisionIPC clients stay connected, so `0` shows the camera again at once. camerad, modeld, driver monitoring, sounds and alerts are separate processes and keep running. The side panel (steering wheel engagement color, driver monitoring, longitudinal state) and the alerts stay; while an alert is drawn, fading out included, the clock is not drawn (and the camera is not shown for it) and keeps its place, so it comes back where it was once the alert is gone (janpoo 2026-12-03, ① B). While route guidance shows its panel, the panel replaces the clock (at the right edge, as in driving) and the camera stays off.
- The clock uses the comma's local time (the OS time zone, `/etc/localtime`; timed sets the clock in UTC). `time.tzset()` runs about once a minute, so a changed time zone shows without restarting the UI.
- Each time the clock appears (the onroad page shown, `0` to `1`, route guidance ending, the screen on again, a UI restart) the two line block takes a random place in the clock area, at least `CLOCK_MARGIN` (16 px) from every edge, centered on an axis it doesn't fit. While it stays on screen it moves again every 10 minutes (`CLOCK_REPLACE_INTERVAL`, janpoo 2026-12-03), at least 24 px away (8 picks, else it stays); hiding under an alert is not appearing anew, and a move that falls due under an alert shows in the first frame after it.
- Brightness (`display.onroad_brightness_*`) works the same in both modes; it follows the road camera exposure, not the drawn image.

## 화면: 주행 중 화면(시계)

`display.onroad_screen_mode`는 `0` 주행(지금처럼 카메라 화면), `1` 시계이고 기본값은 `0`입니다. 주행 중에도 바로 바뀝니다(risk display, applyPolicy immediate). 시계는 카메라 자리에 24시간 `시:분:초`와 영문 날짜 `2026.12.03 THU`(요일은 세 글자 대문자, 숫자와 같은 Inter 글꼴)를 그리고, 시각이 아직 안 맞으면 `--:--:--`만 그립니다. 카메라 영상은 받지도 그리지도 않습니다(경로·설정 속도·토크 막대·신뢰 공도 안 그림). 왼쪽 판(핸들 색=인게이지, 운전자 감시, 종방향)과 경고는 그대로이며, 경고가 그려지는 동안(사라지는 중 포함)에는 시계를 그리지 않고 경고가 걷히면 같은 자리에 다시 그립니다(새로 뜬 것으로 치지 않음, 그사이 10분 옮김 때가 오면 걷힌 뒤 옮긴 자리에). 길 안내 판이 뜨는 동안에는 시계 대신 길 안내를 보여 줍니다. 시계는 comma의 시간대(`/etc/localtime`)를 따르고 1분마다 다시 읽습니다. 시계가 새로 뜰 때마다 가장자리에서 16 px 이상 떨어진 무작위 자리에 놓이고, 떠 있는 동안에는 10분마다 앞 자리에서 24 px 이상 떨어진 새 자리로 옮깁니다. 차량 제어에는 영향을 주지 않습니다.

## Power: automatic power off

`power.auto_power_off_minutes` (`자동 전원 끄기`) is how long the comma stays on after the vehicle is switched off. Options are `0` (always on) and every 30 minutes from `30` to `1440` (24 hours), 49 values in total. The default is `1440`: the earlier fixed limit was 30 hours, and 24 hours is the closest listed value. The setting has `risk: behavior`, `applyPolicy: immediate` and `savePolicy: anytime`.

- The consumer is `system/hardware/power_monitoring.py` in hardwared. It replaces only the fixed offroad time limit (`MAX_TIME_OFFROAD_S`, now 24 hours and used when nothing valid is saved). It reads `KovaParams` at most every 10 seconds with a tolerant reader (`kovapilot/config/power_off_settings.py`): a missing, unreadable or unlisted value uses 24 hours.
- `0` skips the time limit only. The upstream rules stay: never while the ignition is on, at least 5 minutes (`DELAY_SHUTDOWN_TIME_S`) after switch-off, `DisablePowerDown`, `ForcePowerDown`, the low car battery voltage limit, the empty battery estimate and `MIN_ON_TIME_S` still apply.
- A shorter value saved after the comma has already been offroad longer takes effect at the next read (after the 5 minute floor).

## 전원: 자동 전원 끄기

`power.auto_power_off_minutes`는 시동을 끈 뒤 콤마가 켜져 있는 시간(분)입니다. 목록은 `0`(항상 켜둠)과 30분부터 24시간까지 30분 간격, 모두 49개입니다. 기본값은 `1440`(24시간)으로, 예전 고정값 30시간에 가장 가까운 값입니다. 시간 제한만 바꾸며, 시동 켜짐이면 안 꺼짐·시동 끈 뒤 최소 5분·DisablePowerDown·ForcePowerDown·차 배터리 저전압·배터리 추정 용량 0·MIN_ON_TIME_S 규칙은 그대로입니다. hardwared가 10초마다 한 번 읽고, 없거나 읽지 못하거나 목록 밖 값이면 24시간을 씁니다.

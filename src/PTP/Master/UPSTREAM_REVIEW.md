# Optimized2 upstream review

This is a draft integration branch, not a claim that all timing changes are
ready for upstream release. The objections below are anticipated review topics,
not feedback received from the maintainer.

## Branch and scope

- Base: `Montecri/GNSSTimeServer` main at `97558d05cf746c6eb018a3399c3d41f264296f73`.
- Imported branch: `tagvs-optimized` at `ca4be7c`, including its four commits
  from `2ed06af` through `ca4be7c`.
- Also preserved: the previously uncommitted five-second OLED page cycle.
- Upstream NTP/RDATE and PTP Slave updates are retained. The only additional
  NTP source change is a prebuild path fix supporting both project entry points.
- The original `tagvs-optimized` branch is not rewritten.

## Merge decisions

Upstream BMCA comparison, initial listening, role/event diagnostics, runtime
priority API, authenticated reboot, task-stack registration, larger small-task
stacks, hardware facts, watchdog reporting, and status JSON fields are retained.
The System dashboard includes upstream's BMCA card alongside our overview.

The PPS association, acquisition, and online recovery engine comes from the
optimized branch. It replaces upstream's nearest-PHC-second labeling,
whole-second correction requests, acquisition loop, and holdover realignment.
These are substantive policy changes and require agreement before merging.
Upstream phase-convergence and degraded-phase checks are applied to the imported
servo before class 6 is advertised; the OLED uses the same read-only predicate.

Runtime BMCA priority changes remain RAM-only. Initial priorities come from
persisted boot settings, so reboot restores the saved priorities rather than
unconditionally restoring 128/128. The reported local BMCA variance now follows
the dataset actually sent, including our dynamic quality estimate.

Upstream `sec_agree`, `sec_diff`, and `sec_disagree_n` now describe the independently
confirmed GNSS epoch versus PHC, without requesting online clock steps.
`pps_coast_extra` and `pps_coast_missing` come from the hardware cadence gate's
rejected/missed counts; they are not identical to upstream's PHC-second counters.
The BMCA object also reports the live Announce timeout used by the receiver.

## Changes likely to need maintainer agreement

| ID | Priority | Change and possible objection | Recommended treatment before an upstream PR |
|---|---|---|---|
| R1 | High | Direct PHC register reads, GPIO ETM/GPTimer capture, and IDF-private timer allocation details in `main.c`. These couple the implementation to ESP32-P4 hardware and SDK internals. | Put capture behind a platform interface; agree the supported chip/revision/IDF matrix; retain a documented fallback or explicitly narrow support. Validate raw versus corrected timestamps independently. |
| R2 | High | The GNSS time association requires fractional mid-second RMC/ZDA from a receiver configured at 5 Hz. A receiver sending only ordinary 1 Hz timestamps will not lock. | Make receiver requirements explicit and configurable, or provide a validated legacy association path. Test both RMC and ZDA, UART delays, midnight, resets, stale dates, and missing/extra PPS edges. |
| R3 | High | Robust frequency fitting and startup slewing replace upstream acquisition and change startup/service timing. A saved calibration changes the startup path. | Agree convergence criteria, timeout behavior and worst-case startup time; compare clean/noisy/cold/warm boots against upstream. |
| R4 | High | Online recovery preserves learned frequency and refuses time steps. Phase beyond the recovery guard can remain degraded and retry; upstream instead permits larger steps/reacquisition. | Agree recovery policy and acceptable outage/error limits. Exercise long PPS loss, sentence-only loss, receiver power cycles and EMAC restart, including interrupted or failed correction commands. |
| R5 | High | Clock accuracy, variance, traceability and class 7/187 depend on local error/holdover models in `clock_quality.h`. A small measured phase or model estimate does not prove absolute UTC accuracy or standards compliance. | Review the advertised fields with the maintainer, state model assumptions, and collect independent reference/holdover evidence before enabling optimistic quality claims by default. |
| R6 | High | Stable oscillator calibration is written to NVS by default, with a validity policy, minimum observation window and write limits. Upstream did not persist this state. | Agree flash-write policy, calibration lifetime/invalidation, schema migration and clear/reset controls. Validate power failure and unsuitable saved seeds. |
| R7 | High | Startup gates all PTP service until phase verification. After the gate opens, Sync can be sent with acquisition class 248 before full lock. Upstream sends Announce during startup but withholds Sync until first lock. | Choose an explicit interoperability policy. Test BMCA startup and failover with existing masters and several clients; do not silently treat these behaviors as equivalent. |
| R8 | High | The compiled default hostname is `TAG-ESP32-PTP-MASTER`, replacing upstream's generated identity. Saved network settings and fallback address `192.168.1.27` reflect local deployment choices. | Move installation defaults to Kconfig or an untracked local configuration, and restore upstream-friendly identity/network defaults for the proposed release. |
| R9 | Medium | New boot-persisted settings cover hostname, IP mode, transport, domain, priorities and message intervals. Live BMCA overrides and saved boot priorities have distinct lifetimes. | Agree the settings/NVS schema and document precedence. Keep runtime overrides clearly distinguished from persisted configuration. Review authentication, validation and restart/OTA interactions. |
| R10 | Medium | UDP/IPv4 multicast E2E transport is added alongside L2, with manual packet framing/parsing and changed scheduling. The CMake switch selects the factory default; saved settings can override it. | Consider a separate transport PR. Test packet checksums, padding, filtering, multicast membership/snooping, failover, message rates and real client interoperability. Describe the supported transport/profile limits precisely. |
| R11 | Medium | The dashboard is substantially redesigned, with GNSS/navigation/band tables, live clocks, history, and additional JSON. Compatibility aliases duplicate some upstream `config`/time fields, contrary to upstream's preference for a nonduplicated contract. | Split presentation work from timing work; agree a versioned/compatible API and then remove unnecessary aliases. Preserve upstream hardware/watchdog/BMCA reporting and generated-source consistency. |
| R12 | Medium | Status responses can allocate 64 KiB, up from upstream's 12 KiB, and history/quality buffers consume additional RAM. | Measure peak heap/largest free block with maximum observations and web/OTA load; consider separate bounded endpoints or streaming. |
| R13 | Medium | A bundled 73,397-byte `@photostructure/tz-lookup` 11.8.0 asset adds about 28 KiB compressed flash. Lookup boundaries are approximate and daylight-saving rules come from the viewing browser. | Confirm dependency/data/update policy and acceptable boundary accuracy; keep source/version/hash/license attribution. Clearly distinguish receiver location from browser location and test old browsers/missing data. |
| R14 | Medium | Receiver configuration-loss detection can reapply RAM settings and restart survey based on a cadence heuristic. | Agree heuristic/cooldown/retry behavior; validate receiver variants, partial configuration failure, absent reception and UART failure. Do not equate cadence evidence with proof of a hardware reset. |
| R15 | Medium | OLED pages now rotate every five seconds. A manual press restarts the timer; a configuration failure gets one five-second visit before rotation resumes. | Make automatic rotation configurable, preserve manual-only operation if desired, and decide whether fault pages should remain pinned. |
| R16 | Medium | `SERVO_TUNING_LOG_ENABLED=1` and fit-comparison diagnostics remain enabled. Tracing costs RAM/CPU/UART bandwidth and may influence the behavior being measured. | Turn experiment logging off by default for release, expose a debug option, and compare with identical logging in benchmark runs. |

## Scope and repository cleanup flags

| Area | What needs review |
|---|---|
| `sdkconfig` | A complete generated SDK configuration is imported. Prefer reviewed `sdkconfig.defaults` settings or a named board profile; check logging, optimization, tick rate, target revision and build reproducibility instead of shipping workstation-generated state. |
| SDK compatibility | Local firmware builds use ESP-IDF 5.5.6; upstream CI pins 5.5.4. The private capture interfaces need a clean 5.5.4 build and hardware validation. Existing warnings include unknown `LWIP_MAX_HOSTNAME_LEN` and deprecated `MALLOC_CAP_TCM`. |
| `.vscode/extensions.json` | Personal extension recommendations and exclusions are not part of the firmware feature; omit or agree separately. |
| Enclosure STL files | `Case_PTP-FINAL_front_rear.stl` and `Case_PTP-FINAL_top.stl` add large generated geometry diffs. Review against the SCAD source and submit separately from firmware. The unrelated, untracked bottom/feet STL files are not included. |
| Experiment documentation | `PPS_CAPTURE.md` contains a substantial history of superseded experiments; `SERVO_TUNING.md` includes model results. Condense the release documentation and distinguish final behavior, simulation, compiled checks and measured hardware evidence. |
| Test integration | Standalone C and JavaScript tests are imported but are not yet a complete upstream CI matrix. Add host execution and target builds, and give deterministic failures and portable commands. |
| Root PlatformIO entry point | The root project now supplies its NTP include path and finds the HTTP hardening prebuild script from either repository root or `src/NTP_RDATE`. This is a small, separable build fix; real NTP target builds are still required. |
| Generated files | `status_page.h` and `settings_page.h` must match their HTML sources. Build and untracked Python caches are ignored. Already tracked upstream Python cache files have not been included as changed artifacts. |

## Suggested upstream submission order

1. Small build/test fixes and reproducible validation instructions.
2. GNSS status/navigation and receiver diagnostics, without replacing the servo.
3. Settings and UDP transport, with an agreed API/configuration contract.
4. Capture and epoch association, with independent reference evidence and receiver compatibility decisions.
5. Startup/recovery/calibration/quality policy, with measured comparison and maintainer agreement.
6. Optional dashboard/timezone/history, OLED rotation, and enclosure changes as separate reviews.

The integration branch intentionally carries the work forward. These flags are
not resolved simply by compiling, or by proposing one large pull request.

## Validation of this integration

- ESP32-P4 firmware: build/link/image-size checks with `PTP_TRANSPORT_UDP_IPV4=OFF` and `ON` using ESP-IDF 5.5.6.
- JavaScript: dashboard and settings suites execute, including GNSS timezone/DST,
  missing/stale data, upstream BMCA/config datasets, actual variance, and memory/watchdog reporting.
- C: nine portable regression sources cross-compile with `-Wall -Wextra -Werror`.
  They were not executed on a host or board in this integration. The NVS mock
  test additionally requires POSIX host networking headers.
- Root/nested HTTP-prebuild path selection checked with a mocked PlatformIO environment.
- Host C execution is blocked locally: the installed WSL distributions cannot
  start because the required virtualization platform is unavailable.
- This merged firmware has not been uploaded or validated on hardware. Earlier
  optimized-branch testing does not establish the merged branch's runtime behavior.

Run the UI checks from the repository root:

```sh
node src/PTP/Master/tools/verify-ui.cjs
node src/PTP/Master/tools/verify-settings.cjs
```

Build each transport default from `src/PTP/Master` in an ESP-IDF environment:

```sh
idf.py -DPTP_TRANSPORT_UDP_IPV4=OFF build
idf.py -DPTP_TRANSPORT_UDP_IPV4=ON build
```

Before opening a PR: finish the 5.5.4/host-test/hardware matrix, resolve R1-R8
with the maintainer, and choose which independent changes belong in that PR.

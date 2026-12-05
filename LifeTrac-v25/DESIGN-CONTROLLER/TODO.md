# LifeTrac v25 Controller — Development TODO

> **📋 Pre-deployment summary:** for a single consolidated view of
> what still has to happen across all subsystems before field
> deployment (controller + structural + hydraulic + integration +
> field tests + regulatory), see the
> **[Pre-field-deployment checklist](../TODO.md#pre-field-deployment-checklist-open-items-as-of-2026-05-04)**
> section in the top-level [LifeTrac-v25/TODO.md](../TODO.md). This
> file remains the authoritative source for the controller-side phase
> plan; the top-level checklist links back to specific items here.

> **Scope (2026-04-26):** LoRa-only per [MASTER_PLAN.md](MASTER_PLAN.md). Cellular (Cat-M1 / SARA-R412M) line items below are **archived** — do not order, do not implement. Operator-browser ↔ base-station LAN/WiFi is retained. Legacy WiFi/BLE/MQTT-over-WiFi work is in [RESEARCH-CONTROLLER/](RESEARCH-CONTROLLER/).
>
> **Image-pipeline scope (2026-04-27):** see the canonical [IMAGE_PIPELINE.md](IMAGE_PIPELINE.md) implementation plan. The image-pipeline tasks in Phases 4–5 below are pulled from that plan; if they ever drift, IMAGE_PIPELINE.md is the source of truth.
>
> **LoRa system scope (2026-04-27):** see the canonical [LORA_IMPLEMENTATION.md](LORA_IMPLEMENTATION.md) implementation plan. The LoRa-stack tasks scattered across Phases 1–5 below are pulled from that plan; if they ever drift, LORA_IMPLEMENTATION.md is the source of truth for *what to build*, [LORA_PROTOCOL.md](LORA_PROTOCOL.md) for the wire bytes, and [MASTER_PLAN.md §8.17](MASTER_PLAN.md) for PHY policy pins.

Comprehensive task list for implementing the three-tier controller architecture (Portenta Max Carrier on tractor + Portenta Max Carrier with X8 base station + MKR WAN 1310 handheld). See [ARCHITECTURE.md](ARCHITECTURE.md) for the design.

Tasks are organized by phase. Hardware purchases come first because lead times dominate the schedule.

## Go/No-Go Blockers (Current)

> **Current gate state (refreshed 2026-05-12 evening):** **CONDITIONAL GO** — every original Stage 1 blocker (W1-7 LPUART1 RX, W1-9d PB6 TCXO + SYSCLK, W1-9e urc_queue, W1-9f benign FAULT_URC filter, W1-9b T2 + W1-9g post-VER STATS dispatch stall) is CLOSED with bench evidence. **W1-10 Phase A (single-board RX liveness) closed 2026-05-12 evening — 7/7 gates PASS first run** (`bench-evidence/W1-10_rx_liveness_2026-05-11_133459/`: `RegOpMode=0x85` stuck pre/post, `RegRssiValue` -120 → -119 dBm with AGC twitch, `radio_state=4` RX_CONT, host invariants stable, 0 real FAULT_URC across 10 s window). Stage 1 standard quant **20/20 PASS** (W1-7), then **3/3 PASS** post-W1-9g regression. Stage 2 **TX probe 7/7 PASS** (W1-9f, `tx_id=0x42 status=OK time_on_air_us=18048 tx_power_dbm=14`). Stage 2 **FSK STDBY probe `probe_rc=0`** (W1-9g, mode bits 2:0 transition 0→1 = SX1276 clock alive). Build artifact 16,440 B. The **single remaining gate before unconditional GO** is **W1-10 Phase B** (two-board end-to-end ≥99% match rate) — **probe code SHIPPED 2026-05-11 evening** ([`run_w1_10b_rx_pair_end_to_end.ps1`](firmware/x8_lora_bootloader_helper/run_w1_10b_rx_pair_end_to_end.ps1) + `--probe rx_listen` / `--probe tx_burst` sub-modes); RX-side smoke-tested PASS in single-board mode; orchestrator gracefully refuses to run with one board absent. **Execution blocked only on Board 1 (`2D0A1209DABC240B`) returning to the bench** — design + execution recipe captured in [`../AI NOTES/2026-05-12_W1-10_RX_Validation_Plan_Copilot_v1_0.md`](../AI%20NOTES/2026-05-12_W1-10_RX_Validation_Plan_Copilot_v1_0.md) §3.5.
>
> **Historical reframing (2026-05-11) — preserved for traceability:** the official Arduino BSP overlay [`ov_carrier_enuc_lora.dts`](https://raw.githubusercontent.com/arduino/meta-arduino/scarthgap/meta-arduino-nxp/recipes-bsp/device-tree/arduino-device-tree/portenta-x8/overlays/ov_carrier_enuc_lora.dts) shows the i.MX `UART4` ↔ Murata link is **direct TX/RX with no Linux-controlled mux/SEL/OE/EN** — only `H747.PF4` as `NRST`. The pad config is `0x140` (= `PE | PUE`, internal pull-up already enabled — see Step 1 below). This invalidated the Phase A–D GPIO-sweep premise and re-scoped the blockers around (a) i.MX pad pull-up, (b) L072 host UART AF mismatch (LPUART1/AF6 vs USART2/AF4), (c) NRST → first-byte timing alignment. Full synthesis: [`2026-05-11_Blocker_Research_Synthesis_Copilot_v1_0.md`](../AI%20NOTES/2026-05-11_Blocker_Research_Synthesis_Copilot_v1_0.md).

### Action plan (REVISED 2026-05-11 02:30 — major win: HSI16 root cause fixed)

> **2026-05-11 status update:** Step 1' (hello_world decisive test) **PASSED** — `"LIFETRAC L072 tick=0x0000006D"` etc captured cleanly at 19200 8N1, isolating the bug to the production firmware. Step 2' audit then found the root cause: `platform_clock_init_hsi16()` in [`hal/platform.c`](firmware/murata_l072/hal/platform.c) called `RCC_CR &= ~RCC_CR_HSION` after switching SYSCLK to HSE, but [`host_uart_init()`](firmware/murata_l072/host/host_uart.c) explicitly clocks LPUART1 from HSI16 via `CCIPR[11:10]=10`. Disabling HSION cut the LPUART1 baud-rate generator's clock → no TX, no RX, ever. **Fix applied** (don't disable HSI16 in platform.c; defensively re-enable in host_uart.c). After re-flash, the production firmware now emits **BOOT_URC (0xF0), READY_URC (0xF2), STATS/FAULT URCs (0xF1)**, plus the diagnostic ASCII traces `M:RADIO_BYPASS`, `C:SEND_BOOT`, `C:SEND_READY`, `C:INIT_DONE` — all visible in the wrapper's `early_921600_bytes=310` capture. **Primary blocker (LPUART1 silent on /dev/ttymxc3) is CLEARED.** A secondary, smaller bug remains: LPUART1 RX is not receiving the probe's `VER_REQ` (firmware emits `HOST_RX_INACTIVE` fault code 0x0A after 3 s) — see Step 6 below.
>
> **Earlier corrections (preserved):** the original Step 1 (pad pull-up) and Step 2-as-BRR-fix sub-hypothesis were invalidated by primary-source verification. The standard Stage 1 quant `BOOT_OK=1` was a false positive (loopback echo on `/dev/ttymxc0`, 0 bytes on the actual `/dev/ttymxc3`). The Step 0 bench regression was recovered without power-cycle via `gpio10` toggle (i.MX→H7 NRST) + `systemctl restart m4-proxy.service`. See [`../AI NOTES/2026-05-11_Blocker_Research_Synthesis_Copilot_v1_0.md`](../AI%20NOTES/2026-05-11_Blocker_Research_Synthesis_Copilot_v1_0.md).

- [x] **Step 0 — Bench recovery.** Resolved 2026-05-10 without power-cycle: pulse `/sys/class/gpio/gpio10` low/high (i.MX GPIO1_IO10 = H7 NRST per `/usr/arduino/extra/reset.sh`) then `systemctl restart m4-proxy.service`. SWD returned `DPIDR 0x6ba02477`.

- [x] ~~**Step 1 — i.MX `UART4_RXD` pull-up patch.**~~ **INVALIDATED 2026-05-10.** Authoritative bit encoding from u-boot `arch/arm/include/asm/mach-imx/iomux-v3.h` (IMX8MM branch): `PAD_CTL_PUE = 0x40`, `PAD_CTL_PE = 0x100`. Therefore `0x140 = PE | PUE` — the pad **already has the internal pull-up enabled**. Also: the correct conf_reg physical address is `0x303304B4` (UART4_RXD conf_reg offset 0x4B4 + IOMUXC base 0x30330000), not the previously stated `0x30330280`. No `devmem` patch is needed or warranted.

- [x] **Step 1' — Decisive bring-up test: flash `hello_world.bin`.** **PASSED 2026-05-10.** Captured `LIFETRAC L072 tick=0x0000006D` through `0x00000073` cleanly on `/dev/ttymxc3` @ 19200 8N1 → LPUART1/AF6/PA2 ↔ UART4 hardware path fully functional → bug isolated to production firmware logic.

- [x] **Step 2' — Production firmware bring-up audit + HSI16 fix.** **DONE 2026-05-11.** Root cause: `platform_clock_init_hsi16()` cleared `RCC_CR.HSION` after switching SYSCLK to HSE, but `host_uart_init()` selected HSI16 as the LPUART1 kernel clock via `CCIPR[11:10]=10`. With HSION off, LPUART1's baud-rate generator had no clock → continuous low (`0x00`) on TX. **Fix:** removed the `RCC_CR &= ~RCC_CR_HSION` line in [`hal/platform.c`](firmware/murata_l072/hal/platform.c) `platform_clock_init_hsi16()`, and added a defensive `RCC_CR |= RCC_CR_HSION; while ((RCC_CR & RCC_CR_HSIRDY) == 0U) {}` at the top of [`host/host_uart.c`](firmware/murata_l072/host/host_uart.c) `host_uart_init()`. Build artifact: `build/firmware.bin` = 15 288 bytes (was 15 276; +12 bytes). After flash, captured BOOT_URC (0xF0), READY_URC (0xF2), STATS/FAULT URCs (0xF1), plus ASCII traces `M:RADIO_BYPASS`, `C:SEND_BOOT`, `C:SEND_READY`, `C:INIT_DONE` on `/dev/ttymxc3` @ 921600 8N1.

- [x] **Step 6 — LPUART1 RX bug — CLOSED 2026-05-11 (evening). W1-7 PASSED.** Two fixes landed (IDLE-recovery + `host_uart_poll_dma` vs IRQ race on `RDR`); both ASCII (`ATI`/`AT+VER?`/`AT+STAT?`) and binary (`VER_REQ`/`VER_URC`, `STATS_DUMP_REQ`/`STATS_URC`) paths now roundtrip cleanly with `HOST_PARSE_ERR=0`, `HOST_UART_ERR_LPUART=0`, `HOST_UART_ERR_USART1=0`, all per-flag PE/FE/NE/ORE = 0. Method G probe `rc` dropped from `2` (transport timeout) to `1` (the remaining failure is `[FAIL] sx1276 version reg valid` — a separate radio-SPI issue, not a UART issue). **20-cycle standard quant: 20/20 PASS** (`FINAL_RESULT_PASS=20`, exceeds the ≥18/20 acceptance criterion). Diagnostic `C:NOMATCH` branch removed; build artifact: 16 240 bytes. Authoritative writeup: [`../AI NOTES/2026-05-11_W1-7_RX_Implementation_Plan_Copilot_v1_3.md`](../AI%20NOTES/2026-05-11_W1-7_RX_Implementation_Plan_Copilot_v1_3.md) §11–§12. Historical investigation kept below for posterity.

- [x] **W1-10 Phase A — Single-board RX-liveness probe — CLOSED 2026-05-12 evening.** Added `--probe rx` sub-mode to [`method_h_stage2_tx_probe.py::run_rx_liveness()`](firmware/x8_lora_bootloader_helper/method_h_stage2_tx_probe.py) and wired it through the existing wrapper [`run_method_h_stage2_tx_end_to_end.ps1 -Probe rx`](firmware/x8_lora_bootloader_helper/run_method_h_stage2_tx_end_to_end.ps1). Probe verifies the firmware's LoRa receive chain is alive end-to-end up to the host URC dispatch boundary, **without** requiring a paired transmitter. Seven gates (RegOpMode pre/post == 0x85, RegRssiValue in plausible band, RegRssiValue varies between samples = AGC alive, radio_state == 4 (RX_CONT), host invariants stable, no real FAULT_URC during window). **Bench evidence:** [`bench-evidence/W1-10_rx_liveness_2026-05-11_133459/`](bench-evidence/W1-10_rx_liveness_2026-05-11_133459/) — 7/7 gates PASS first run on Board 2. `RegOpMode(pre)=0x85`, `RegOpMode(post)=0x85`, `RegRssiValue A=-120 dBm B=-119 dBm` (1 LSB AGC twitch on quiet bench noise floor — exactly the Semtech §5.5.5 expectation), `RegModemStat=0x04` (only RxOngoing bit set = idle-but-armed for preamble), `radio_state=4` (RX_CONT), host_parse_err=0, all UART per-flag error counters unchanged, 0 real FAULT_URC across 10 s window (post-VER drain consumed 4 frames per W1-9g `drain_pending()`). Authoritative writeup: [`../AI NOTES/2026-05-12_W1-10_RX_Validation_Plan_Copilot_v1_0.md`](../AI%20NOTES/2026-05-12_W1-10_RX_Validation_Plan_Copilot_v1_0.md). **Next action:** Phase B (W1-10b) two-board end-to-end ≥99% match rate per [BRINGUP_MAX_CARRIER §5 Stage 3](firmware/murata_l072/BRINGUP_MAX_CARRIER.md) — **probe code shipped 2026-05-11 evening**: new `--probe rx_listen` (RX side) and `--probe tx_burst` (TX side) sub-modes in [`method_h_stage2_tx_probe.py`](firmware/x8_lora_bootloader_helper/method_h_stage2_tx_probe.py), orchestrator [`run_w1_10b_rx_pair_end_to_end.ps1`](firmware/x8_lora_bootloader_helper/run_w1_10b_rx_pair_end_to_end.ps1) opens two parallel ADB sessions, correlates by full payload (`W1-10b seq=NNNN <random4hex>`), evaluates B1..B6, writes `summary.json` to `bench-evidence/W1-10b_rx_pair_<stamp>/`. RX-side smoke test 2026-05-11 14:01 PASS (`__W1_10B_LISTEN_DONE__ rx_frames=0 ... real_faults=0 invariants_violated=0 probe_rc=0`); orchestrator pre-flight check gracefully fails when one board absent. Execution recipe in [`../AI NOTES/2026-05-12_W1-10_RX_Validation_Plan_Copilot_v1_0.md`](../AI%20NOTES/2026-05-12_W1-10_RX_Validation_Plan_Copilot_v1_0.md) §3.5. **Blocked on Board 1 (`2D0A1209DABC240B`) returning to the bench**; reflash with Stage 1 helper if it has pre-W1-9d firmware.

- [x] **W1-9g + W1-9b T2 — Post-VER STATS dispatch stall + FSK probe relaxation — CLOSED 2026-05-12.** Root cause was probe-side (no firmware change): after `VER_REQ` returned, the firmware emitted unsolicited `FAULT_URC(HOST_RX_SEEN)` + auto-`STATS_URC(seq=0)` snapshot from `main.c` lines 92/98 (one-shot first-RX-byte diagnostic), and these arrived AFTER `VER_URC` so they got parked in `HostLink.urc_queue`. The next `request(STATS_DUMP_REQ, STATS_URC)` then drained the queued `STATS_URC(seq=0)` snapshots and discarded them as stale type-matches, but the discard loop consumed the entire 1.0 s response window before the actual `STATS_URC(seq=N)` reply could land — verdict `TRANSPORT_FAIL`. Stage 1 didn't hit this because its boot-window `read_frames()` loop explicitly handles every URC type (BOOT/STATS/FAULT/READY/ERR_PROTO) and the per-call print/format work between requests gives a few hundred ms of natural settle. **Fix (probe-side, two functions in [`method_h_stage2_tx_probe.py`](firmware/x8_lora_bootloader_helper/method_h_stage2_tx_probe.py)):** (1) extended `drain_boot()` to handle every URC type explicitly so they don't get parked; (2) added `drain_pending(link, quiet_s=0.25, max_s=1.0)` helper that drains `urc_queue` AND wire interleaved until quiet for 250 ms, called between the `VER_REQ` warm-up and `fetch_stats()`. Plus the previously-landed W1-9b T2 changes in the same probe (pre-state relaxation to accept any LoRa-mode bit-7-set, `VER_REQ` warm-up moved before `fetch_stats`) and the W1-9b/W1-9g `HostLink.request()` rewrite in [`method_g_stage1_probe.py`](firmware/x8_lora_bootloader_helper/method_g_stage1_probe.py) (drain `urc_queue` once up front, then always read wire; discard stale-seq type-matches with logged INFO). **Bench evidence:** [`bench-evidence/W1-9b_fsk_2026-05-11_125612/`](bench-evidence/W1-9b_fsk_2026-05-11_125612/) — `T0b: post-VER drain consumed 4 frames`, `STATS(before) host_parse_err=0`, FSK SLEEP/STDBY transitions execute (`step5 RegOpMode=0x80`, `step8 RegOpMode=0x81` → mode bits 2:0 transition 0→1 = clock alive), `probe_rc=0`. Stage 1 regression check: 3/3 PASS preserved (`bench-evidence/T6_stage1_standard_quant_2026-05-11_125646_*/`). Final FSK verdict `T2_INCONSISTENT` (rather than `FSK_STDBY_WORKS`) is a separate, minor classifier issue: the probe writes `0x00` (FSK SLEEP) but reads back `0x80` (LoRa SLEEP) because per SX1276 datasheet `LongRangeMode` (bit 7) can only toggle from SLEEP — chip silently keeps LoRa mode on the FSK write because it was in `0x85` (LoRa+RXCONTINUOUS) at probe entry. To capture `FSK_STDBY_WORKS` properly the probe would need to pre-walk LoRa→LoRa-SLEEP→FSK-SLEEP — out of scope for the W1-9b/W1-9g closure since the discriminator's actual invariant (mode bits 2:0 transition when commanded) is already proven. Authoritative writeup: [`../AI NOTES/2026-05-12_W1-9g_Post_VER_STATS_Dispatch_Stall_Copilot_v1_0.md`](../AI%20NOTES/2026-05-12_W1-9g_Post_VER_STATS_Dispatch_Stall_Copilot_v1_0.md). **Lessons:** any probe-side `drain_boot()` MUST handle every URC type the firmware can emit out-of-band — unhandled URCs are at best silently iterated past, at worst left in `urc_queue` to poison the next `request()`; tight back-to-back `request(A); request(B);` is fragile when A's response triggers additional unsolicited URCs (always drain between calls, or build a `request_drain()` that explicitly consumes type-mismatches before returning). **Next action:** RX validation milestone (firmware boots into RXCONTINUOUS but no end-to-end packet-receive test exists yet).

- [x] **W1-9f — TX-probe benign FAULT_URC filter — CLOSED 2026-05-12.** First end-to-end TX cycle (after W1-9d/W1-9e) reported gate-fail `[FAIL] no FAULT_URC during cycle` because of one `FAULT_URC code=0x09 sub=0x01 lanes=LPUART1`. Investigation showed fault code `0x09` is **`HOST_FAULT_CODE_HOST_RX_SEEN`** (per `include/host_types.h` and emit site at `main.c` line 91) — a one-shot diagnostic the L072 fires the first time it observes any host byte on a UART lane. NOT `HOST_PARSE_ERROR (0x0B)` as initially mis-labeled in the W1-9e closure note. End-of-cycle `host_parse_err=0` confirmed no parse errors. The probe's `format_fault_payload()` already classifies it correctly (`lanes=LPUART1`), but `wait_for_tx_done()` blindly added every FAULT_URC type to the fault list. **Fix:** added `BENIGN_FAULT_CODES = (HOST_FAULT_CODE_HOST_RX_SEEN, HOST_FAULT_CODE_HOST_DIAG_MARK)` filter in [`firmware/x8_lora_bootloader_helper/method_h_stage2_tx_probe.py`](firmware/x8_lora_bootloader_helper/method_h_stage2_tx_probe.py); benign codes now print as `INFO: diagnostic FAULT_URC during TX wait (benign)` and are excluded from the gate. Real faults (HARDFAULT, NMI, RADIO_*, HOST_PARSE_ERROR, HOST_DMA_OVERRUN, STACK_GUARD, CLOCK_HSE_FAILED, HOST_RX_INACTIVE) still fail the gate. **Result:** W1-9 TX probe **7/7 PASS** (`probe_rc=0`, `TX_DONE_URC tx_id=0x42 status=OK time_on_air_us=18048 tx_power_dbm=14`). Bench evidence: `bench-evidence/W1-9_stage2_tx_2026-05-11_115340/`. Recipe doc [`DESIGN-LORAFIRMWARE/07_Successful_Connection_Recipe_All_Chips_Copilot_v1_0.md`](DESIGN-LORAFIRMWARE/07_Successful_Connection_Recipe_All_Chips_Copilot_v1_0.md) §6 + §7 updated. **Lesson:** when a diagnostic emission shares the same URC type-byte (0xF1 FAULT_URC) as a real fault, host-side gate logic must distinguish by fault-code, not just URC type. **Next action:** relax W1-9b T2 probe pre-state assertion (accept any non-SLEEP LoRa mode); then move to RX validation milestone.

- [x] **W1-9d — PB6 TCXO_VCC enable — IMPLEMENTED & BENCH-CONFIRMED 2026-05-12.** Two-delta firmware change to `hal/platform.c::platform_clock_init_hsi16()`: (D-1) drive **PB6 HIGH** alongside legacy PA12 right after enabling GPIOB clock, before HSE BYPASS probe (powers the TCXO via the ABX00043 R12 0Ω strap); (D-2) **remove the SYSCLK→HSE switch** so the function honors its name (probe HSE for `clock_source_id` reporting only; always keep SYSCLK on HSI16). D-2 was a latent bug only exposed once HSE actually locked: switching SYSCLK 16→32 MHz silently doubled USART1 kernel clock (USART1 uses SYSCLK by default per `RCC_CCIPR[1:0]=00`), halving the 921 600 host transport baud — first probe attempt with D-1-only returned `TRANSPORT_FAIL`. Build: **16 440 B** (was 16 432 B baseline; D-1+SYSCLK-switch attempt was 16 484 B). Stage 1 standard quant **2/2 PASS** post-fix; pre-fix 8-cycle abbreviated run was **7/8 PASS** (one `FAIL_BOOT` cycle inside the broken-baud window). **W1-9b T2 FSK probe verdict moved from `T2_FSK_SLEEP_ONLY` → `PRE_STATE_UNEXPECTED_0x85`** — `RegOpMode=0x85` decodes as **LoRa + RXCONTINUOUS**, meaning the SX1276 successfully exits SLEEP and is actively receiving. The probe just needs its `expected pre-state=0x80 (SLEEP)` assertion relaxed to accept any non-SLEEP LoRa mode (firmware boots straight into LoRa RX now). **W1-10 hardware escalation no longer required — W1-9 OPMODE-stuck root cause was a software/strap mismatch (PA12 vs PB6) compounded by a latent SYSCLK-derived USART1 baud bug, not a missing-clock hardware defect.** Bench evidence: `bench-evidence/T6_stage1_standard_quant_2026-05-11_112444_120-2576/` (Stage 1 PASS) and `bench-evidence/W1-9b_fsk_2026-05-11_112605/` (T2 verdict). Authoritative plan: [`../AI NOTES/2026-05-12_W1-9d_PB6_TCXO_Enable_Plan_Copilot_v1_0.md`](../AI%20NOTES/2026-05-12_W1-9d_PB6_TCXO_Enable_Plan_Copilot_v1_0.md). **Next action:** relax W1-9b T2 probe pre-state assertion (accept any non-SLEEP LoRa mode), then proceed to W1-9 TX bring-up retry now that SX1276 is no longer mode-locked.

- [ ] **W1-9d original plan entry (superseded by ✓ above) — PLAN 2026-05-12.** New diagnostic plan that argues the SX1276 SLEEP-stuck and HSE/TCXO probe failures share a single software root cause: `platform_clock_init_hsi16()` drives **PA12** HIGH for TCXO enable (B-L072Z-LRWAN1 reference pin), but ABX00043 carrier straps **R12 0Ω (PB6)** with **R86 (PA12) DNP** — so PA12 is a no-op on this board and PB6 (the actual TCXO_VCC enable per hardwario/lora-modem `TCXO_PIN==2` variant) is left floating. Three converging evidence lines: (1) W1-9c-verified schematic; (2) `BOOT_URC.clock_source_id=1` (HSI_FALLBACK) on **every** recorded boot since W1-7 = HSE has never locked = TCXO never alive at L072 OSC_IN; (3) developer comment in [`firmware/murata_l072/lora_ping.c`](firmware/murata_l072/lora_ping.c) line 610 ("Force HSI16 (proven path, avoids HSE/TCXO probe issues)") confirms the workaround was knowingly applied. **Proposed fix:** 5-line addition to `platform_clock_init_hsi16()` driving PB6 HIGH alongside PA12 before the HSE BYPASS probe. **Risk: near-zero** (PB6 currently floats; cannot disturb a pin already 0Ω strapped to a +3V3-tied rail). Acceptance: `clock_source_id=0` (HSE_OK) post-fix and W1-9b T2 verdict no longer `T2_FSK_SLEEP_ONLY`. Plan also enumerates 8 software-only fallback options (DIO pullups, REG_IMAGECAL probe, DIO5/CLKOUT clock probe, multi-reset retry, longer NRESET, second-board test, MKRWANFWUpdate stock-firmware diagnostic, sequencer-stop write) before any W1-10 hardware escalation. Authoritative writeup: [`../AI NOTES/2026-05-12_W1-9d_PB6_TCXO_Enable_Plan_Copilot_v1_0.md`](../AI%20NOTES/2026-05-12_W1-9d_PB6_TCXO_Enable_Plan_Copilot_v1_0.md). **Next action:** apply Option-1 firmware change, build, flash, run Stage 1 quant 20 + W1-9b T2 probe.

- [x] **W1-9b plan doc cleanup — 2026-05-11.** Patched [`../AI NOTES/2026-05-11_W1-9b_OPMODE_Stuck_Probe_Plan_Copilot_v1_0.md`](../AI%20NOTES/2026-05-11_W1-9b_OPMODE_Stuck_Probe_Plan_Copilot_v1_0.md) with three documentation deltas (no firmware change, no bench rerun required): (1) §3 verdict matrix amended to forward-point at the §10.2/§11.2 narrowing and to label the `0x00 / 0x00` row as `T2_FSK_SLEEP_ONLY`; (2) restored all §-character encoding corruption in §11 (zero U+FFFD remaining); (3) added §12 Outcome stub recording the bench verdict (`T2_FSK_SLEEP_ONLY`), `W1_9B_DECISION=W1-10`, and forward links to the W1-9b closure and the W1-9c software follow-up closure. Regression check after the doc edits: **Stage 1 standard quant 20/20 PASS** (`FINAL_RESULT_PASS=20`, `LAUNCHER_FAIL_COUNT=0`, `TIMEOUT_COUNT=0`, `GATE_RESULT=PASS`); evidence `bench-evidence/T6_stage1_standard_quant_2026-05-11_102825_292-27400/`. W1-9c verdict (`T2_FSK_SLEEP_ONLY`) and W1-10 hardware-side TCXO escalation unchanged.

- [x] **Step 8c — W1-9c software follow-up (Semtech-reference fixes) — CLOSED 2026-05-12. Decision: ESCALATE_TO_W1-10_HARDWARE re-confirmed.** Two surgical fixes applied per Lora-net/LoRaMac-node canonical reference: (C-1) `sx1276_radio_reset()` switched from active push-pull HIGH release to **Hi-Z release** (drive PC0 LOW 1 ms, then `gpio_mode_input` → SX1276 internal pull-up brings line up, wait 6 ms) — matches `SX1276Reset()` in `boards/B-L072Z-LRWAN1/sx1276-board.c`; (C-2) RegTcxo (0x4B) write switched to **read-modify-write** preserving reserved bits 3:0 (POR default `0x09`) → final value `0x19` instead of clobbering reserved bits with `0x10` — matches Murata `mlm32l07x01` and datasheet rev 7 §4.1.7 ("Retain default value"). Build: 16 432 B (unchanged), 0 warnings, CI guard preserved. Bench: FSK STDBY discriminator probe verdict **`T2_FSK_SLEEP_ONLY` (no change vs W1-9b)** — chip still cannot leave SLEEP. This rules out two more software root-cause categories (reset-driver-fight glitch, RegTcxo reserved-bit corruption) and reinforces the "no 32 MHz clock at the SX1276 die" hypothesis even more strongly. Both fixes retained as canonical-reference improvements. Authoritative writeup: [`../AI NOTES/2026-05-12_W1-9c_Software_Followup_Closure_Copilot_v1_0.md`](../AI%20NOTES/2026-05-12_W1-9c_Software_Followup_Closure_Copilot_v1_0.md). Bench evidence: `bench-evidence/W1-9b_fsk_2026-05-11_085842/`.

- [x] **Step 8b — W1-9b OPMODE-stuck discriminator — CLOSED 2026-05-11 (overnight). Decision: ESCALATE_TO_W1-10_HARDWARE.** Three software bench probes (T1 RegVersion burst 1024/1024 PASS; T2 FSK STDBY datapath verdict `FSK_SLEEP_ONLY`; T3 skipped per matrix) executed against unchanged W1-9 firmware (16 432 B). The chip can clear `LongRangeMode` (bit 7 of `RegOpMode`) via the SPI shadow path but **cannot transition mode bits 2:0** in either FSK or LoRa family — falsifies the "LoRa-mode-specific firmware bug" hypothesis and strongly reinforces the "no digital clock at the SX1276 die" hypothesis. W1-7 5-cycle quant regression: **5/5 PASS**, gate `PASS`. W1-10 (TCXO-rail / SiP `XTA` scope investigation, hardware-side) remains the next action; out of agent scope. Authoritative writeup: [`../AI NOTES/2026-05-11_W1-9b_OPMODE_Stuck_Probe_Closure_Copilot_v1_0.md`](../AI%20NOTES/2026-05-11_W1-9b_OPMODE_Stuck_Probe_Closure_Copilot_v1_0.md). Probe + wrappers extended with `--probe {regversion,fsk,opmode_walk}` modes; default `tx` path unchanged.

- [ ] **Step 8 — SX1276 TX bring-up — DEFERRED 2026-05-11 (late night). W1-9 partial.** Diagnostic infrastructure (Stage 2 TX probe + LBT bypass + multi-stage register peek + direct `REG_WRITE_REQ` SPI-write isolation) is committed and bench-validated. Root cause **isolated**: `RegOpMode` (0x01) refuses to transition out of LoRa SLEEP (0x80) via firmware-issued or host-issued writes, while configuration-register writes (FRF, PA_CONFIG, MODEM_CFG*, FIFO/PAYLOAD_LEN) all latch correctly — strongly indicates the SX1276 die's digital state-machine clock is missing. Software fixes attempted (`RegTcxo[4] = TcxoInputOn`, FSK→LoRa SLEEP transition per datasheet §4.1.6, OPMODE-write retry loop with 5 ms budget) did not unstick the chip, pointing at hardware-level investigation (Max Carrier ABX00043 schematic for a second `TCXO_VCC` enable beyond PA12, oscilloscope probe of TCXO trace at SiP `XTA` pin, or test on a different module). **Acceptance gates A/B/E/F/G all PASS; gates C and D FAIL** because TX never starts (`status = TIMEOUT`, `radio_tx_ok` does not advance, `radio_dio0` stays at 0). **W1-7 regression: 5/5 PASS** with W1-9 firmware (16 432 B). **W1-8 still PASS** (Method G probe rc=0, REG 0x42=0x12). Authoritative writeup: [`../AI NOTES/2026-05-11_W1-9_TX_BringUp_Closure_Copilot_v1_1.md`](../AI%20NOTES/2026-05-11_W1-9_TX_BringUp_Closure_Copilot_v1_1.md) (closure §8.1–§8.9) plus the [v1.0 plan](../AI%20NOTES/2026-05-11_W1-9_TX_BringUp_Plan_Copilot_v1_0.md). Bench logs: `stage2_w1_9_final.log`, `quant5_w1_9.log`. Reopen as **W1-10** when a hardware-side TCXO investigation is on the bench.

- [x] **Step 7 — SX1276 SPI bring-up — CLOSED 2026-05-11 (late night). W1-8 PASSED.** Root cause: `radio/sx1276.c` `sx1276_gpio_init()` configured **PA5 as SPI1_SCK**, but on the Murata CMWX1ZZABZ-078 SiP **PA5 is wired to SX1276 DIO4** — the actual SCK net is **PB3**. Result: SX1276 received no clock, MISO floated, every register read returned `0x00`. The standalone [`firmware/murata_l072/lora_ping.c`](firmware/murata_l072/lora_ping.c) `gpio_spi_init()` already proved PB3=SCK works on this hardware. **Fix (3 edits in `radio/sx1276.c`):** (1) retarget SCK from PA5 to PB3, (2) add MISO PUPDR pull-up on PA6 (defensive against floating reads), (3) add `BSY`-wait before re-init in `sx1276_spi_init()`. Build: 16 292 bytes (+52 from W1-7 baseline). **Method G probe verdict: PASS** (`probe_rc=0`); `REG 0x42 VERSION = 0x12` (was `0x00`); full register dump shows real silicon contents (e.g., `0x00: 69 80 1A 0B 00 52 E4 C0 …`, RegFifoTxBaseAddr `0x0E = 0x80`, RegModemConfig1 `0x1D = 0x82`). **Regression check: W1-7 20-cycle quant rerun = 20/20 PASS** (`FINAL_RESULT_PASS=20`, no UART regression). Authoritative writeup: [`../AI NOTES/2026-05-11_W1-8_SX1276_SPI_BringUp_Plan_Copilot_v1_0.md`](../AI%20NOTES/2026-05-11_W1-8_SX1276_SPI_BringUp_Plan_Copilot_v1_0.md). Bench logs: `stage1_probe_w1_8.log`, `stage1_quant_w1_8.log`. Stage 1 protocol + register-access checks are now both green; ready for W1-9 (TX bring-up).

  - Stimulus test (reset L072, deliberately write `VER_REQ` and `AT\r\n` to `/dev/ttymxc3 @ 921600`) captured the diagnostic ASCII traces `H:RX_LPUART1` (ISR fired on first byte), `H:ERR_LPUART1` (`USART_ISR.PE|FE|NE|ORE` set on a subsequent byte), `H:PROC_FRAME` (parser reached), and `H:COBS_ERR` (decoder rejected corrupted frame), plus a FAULT_URC body with `HOST_DIAG_MARK_FRAME_PARSE_ERR` (0x02). RX hardware path is **proven functional**.
  - **Two fix attempts on 2026-05-11 both FAILED:**
    1. Switched LPUART1 kernel clock from HSI16 to SYSCLK + computed BRR from runtime `platform_core_hz()`. Diagnostic trace `C:CLK_HSI_16M` proves HSE never locked on this hardware (`platform_clock_init_hsi16()` falls back to HSI16). PA12-as-TCXO_EN attempt (push-pull HIGH + 5 ms settle before HSE probe) did NOT enable HSE — PA12 is not the TCXO enable on the Arduino Max Carrier wiring (or VDD_TCXO rail itself is missing per BRINGUP_MAX_CARRIER §R12).
    2. Dropped `HOST_BAUD_DEFAULT` from 921600 to 115200 (rebuilt firmware = 15 428 bytes, flashed, re-ran stimulus at 115200 baud). The four error traces (`H:RX_LPUART1`, `H:ERR_LPUART1`, `H:PROC_FRAME`, `H:COBS_ERR`) **still appear**. At 115 200 with HSI16 ±1%, the sample-clock drift over a 10-bit frame is ~1 sample at 16× oversampling — well within tolerance. **This falsifies the clock-tolerance hypothesis.** `HOST_BAUD_DEFAULT` was reverted to `921600UL`.
  - **2026-05-11 source-audit update:** the ISR self-stretch hypothesis is promoted to a source-level bug. `platform_diag_trace()` blocks on LPUART1 TXE/TC; `RNG_LPUART1_IRQHandler()` and `USART1_IRQHandler()` call it directly, then call `ingest_rx_byte()`, which can synchronously reach `ingest_binary_byte()` → `process_encoded_frame()` and emit `H:PROC_FRAME`, `H:COBS_ERR`, `H:PARSE_ERR`, `H:FRAME_OK`, etc. So parser traces are also IRQ-context blocking calls when the delimiter is consumed by RX IRQ. In addition, `host_uart_poll_dma()` currently holds `PRIMASK=1` across its RX/error polling loop and can call the same blocking trace/parser path before restoring interrupts.
  - **Revised next action (v1.3 plan, supersedes v1.2):** v1.2 patch landed and was bench-validated 2026-05-11. Build clean (`firmware.bin` 16 140 B, sha256 `324FC313F938CEEAFBC3CF25BF02D35ECEC2C353359E2E1A3F27D814BE452003`). Real-time invariant restored: `ATI` round-trips end-to-end (70-byte banner reply with `H:RX_LPUART1` + `H:AT_DISPATCH` deferred traces); BOOT/READY/FAULT/STATS URCs all emit as proper COBS frames; standard-quant `BOOT_OK=1` for every cycle (≥17/20 PASS at time of writing). Remaining failure is **narrower** than v1.2 hang: binary `VER_REQ → VER_URC` still times out, and a follow-up `AT+VER?` produces only one `H:RX_LPUART1` deferred trace and no `H:AT_DISPATCH`. v1.3 plan turns this into bench debugging instead of more architecture work — see [`../AI NOTES/2026-05-11_W1-7_RX_Implementation_Plan_Copilot_v1_3.md`](../AI%20NOTES/2026-05-11_W1-7_RX_Implementation_Plan_Copilot_v1_3.md). Order: **(D)** capture one populated 132-byte STATS payload from a failed probe + an i.MX TX byte-count snoop; **(E)** branch deterministically on the per-flag PE/FE/NE/ORE/ring_ovf counters using the v1.3 §2 decision tree; **(F)** re-run 20-cycle quant. Out of scope for v1.3: DMA conversion, HSE/TCXO, USART1 mirror disable (kept as branch E.usart1-mirror), function rename.
  - Detailed analysis (with all evidence + hex captures): [`../AI NOTES/2026-05-11_W1-7_HSI16_Root_Cause_And_Fix_Copilot_v1_0.md`](../AI%20NOTES/2026-05-11_W1-7_HSI16_Root_Cause_And_Fix_Copilot_v1_0.md) §3.5.3–3.5.6. Plan history: source-audit plan [`v1.1`](../AI%20NOTES/2026-05-11_W1-7_RX_Research_Plan_Copilot_v1_1.md) → implementation plan [`v1.2`](../AI%20NOTES/2026-05-11_W1-7_RX_Implementation_Plan_Copilot_v1_2.md) (landed) → debug plan [`v1.3`](../AI%20NOTES/2026-05-11_W1-7_RX_Implementation_Plan_Copilot_v1_3.md) (authoritative). Bench evidence: [`bench-evidence/T6_bringup_2026-05-11_003104/`](bench-evidence/T6_bringup_2026-05-11_003104) and [`bench-evidence/T6_stage1_standard_quant_2026-05-11_003335_280-32152/`](bench-evidence/T6_stage1_standard_quant_2026-05-11_003335_280-32152).
  - **Code state at end of session 2026-05-11 (post-v1.2):** [`host/host_uart.c`](firmware/murata_l072/host/host_uart.c) drain-only IRQ handlers + 512-byte SW RX ring + deferred `HOST_TRACE_*` bitmask + foreground `host_uart_service_rx` / `host_uart_flush_diag_traces` + non-blocking `host_uart_poll_dma`; [`include/host_uart.h`](firmware/murata_l072/include/host_uart.h) declares 13 trace flags + 9 new stat getters; [`include/host_types.h`](firmware/murata_l072/include/host_types.h) `HOST_STATS_PAYLOAD_LEN=132`; [`host/host_stats.c`](firmware/murata_l072/host/host_stats.c) extended `host_stats_wire_t` + serializer; [`main.c`](firmware/murata_l072/main.c) main loop calls `poll_dma → service_rx → flush_diag_traces`; [`firmware/x8_lora_bootloader_helper/method_g_stage1_probe.py`](firmware/x8_lora_bootloader_helper/method_g_stage1_probe.py) `parse_stats()` accepts new 132-byte payload (backward compatible with 96-byte). Build artifact: 16 140 bytes.
  - **2026-05-11 evening update (post-v1.3 §10/§11): TWO root causes identified and fixed; ASCII path fully working end-to-end; binary path now the only remaining blocker.**
    - **Fix #1 — IDLE-recovery (Residual transport blocker, v1.3 §9–§10):** boot-time line noise on `/dev/ttymxc3` left `s_cobs_encoded_len > 0` with no terminating `0x00`, permanently gating off AT-shell entry (`ingest_rx_byte` only enters AT mode when the COBS state is empty). Fix: USART_ISR_IDLE handler sets `s_rx_idle_pending`; foreground `host_uart_service_rx` clears stuck COBS state when no AT candidate is in flight. Build delta: 16 140 → 16 224 B.
    - **Fix #2 — `host_uart_poll_dma` vs IRQ race on RDR (Residual A, v1.3 §11):** foreground cached `lpuart_isr` (RXNE=1), the RX IRQ pre-empted and drained `LPUART1_RDR`, then foreground re-read `RDR` based on the stale cached flag and pushed a duplicate byte to `s_rx_ring` while also incrementing `s_stats_rx_lpuart_bytes`. Manifested as a positionally-inserted ghost byte (`AT+VER?` → `AT+VTER?`; `AT+STAT?` → `AT+STTAT?`). Diagnostic confirmed `RX_LP` delta of 11 for a 10-byte send. Fix: wrap each `ISR-snapshot + RDR-drain` step inside `host_uart_poll_dma` in `cpu_irq_save`/`cpu_irq_restore` so foreground is atomic w.r.t. the IRQ. Build delta: 16 300 → 16 344 B.
    - **Bench validation (16 344 B firmware via Method G, captured by [`d3_bash_ingress.sh`](firmware/x8_lora_bootloader_helper/d3_bash_ingress.sh)):** `ATI` → 70-byte banner + `OK`; `AT+VER?` → `FW=OSE-LifeTracLORA-MurataFW VERSION=0.0.0 GIT=dev PROTO=1 SCHEMA=1 CAP=0x0000007F` + `OK`; `AT+STAT?` → full ASCII stats dump including `HOST_PARSE_OK=115 HOST_PARSE_ERR=0 HOST_UART_ERR_LPUART=0 HOST_UART_ERR_USART1=0`; second `ATI` → idempotent. Method G probe progressed from `rc=2` → `rc=1`.
    - **Remaining: Residual B (binary `VER_REQ`/`STATS_DUMP_REQ` still timeout).** Next bench probe: capture `HOST_PARSE_ERR` via `AT+STAT?` before/after a Python binary attempt to discriminate "request never arrives at L072" vs "silent COBS/CRC parse error". Once Residual B closes, remove the temporary `C:NOMATCH` diagnostic in [`host/host_cmd.c`](firmware/murata_l072/host/host_cmd.c) (or gate it behind a build flag) and re-run the 20-cycle quant for the ≥18/20 PASS criterion. Authoritative writeup: [`../AI NOTES/2026-05-11_W1-7_RX_Implementation_Plan_Copilot_v1_3.md`](../AI%20NOTES/2026-05-11_W1-7_RX_Implementation_Plan_Copilot_v1_3.md) §11.

- [ ] **Step 3 — Combined fixes with NRST → first-byte timing tightened.** *(Unchanged in intent; only relevant once Step 1' identifies whether the production firmware is the issue. The NRST timing tightening still applies regardless.)*
  - Ensure the active probe waits for `BOOT_URC` (with timeout) or at least `≥250 ms` after `gpioset gpiochip5 3=1` before sending `VER_REQ`.
  - In the L072 firmware, ensure no GPIO/UART activity on PA2 between `host_uart_init` and the first beacon (`≥50 ms` settle).
  - Run the full standard 20-cycle Stage 1 quant (`run_stage1_standard_quant_end_to_end.ps1 -Cycles 20`).
  - **Pass criterion (W1-7 cleared):** ≥18/20 cycles produce a valid `BOOT_URC` followed by a successful `VER_REQ` → `VER_URC` exchange.
  - **NOTE:** the standard quant's existing `BOOT_OK` definition must also be hardened — see Step 3a below.

- [ ] **Step 3a (NEW) — Harden the Stage 1 standard contract gate.**
  - Patch [`firmware/x8_lora_bootloader_helper/run_stage1_standard_contract.sh`](firmware/x8_lora_bootloader_helper/run_stage1_standard_contract.sh) line ~97 so the AT-response sweep does **not** accept matches from `/dev/ttymxc0` (the X8 console UART, which loops back our own writes since it has no termios layer). Restrict the sweep to `/dev/ttymxc3` only and require a non-echo byte sequence (e.g. response must contain bytes outside the request bytes), or replace the AT loop with a call to `method_g_stage1_probe.py` and gate on its `0x81` response.
  - **Pass criterion:** with the L072 deliberately held in reset, the contract reports `FINAL_RESULT_FAIL` (not PASS-by-loopback).

- [ ] **Step 4 — Logic-analyzer capture on `UART4_TXD` and `Murata.PA2` during boot + `VER_REQ`.**
  - Use a Saleae (or equivalent ≥10 MS/s) on the carrier test points or the Murata module pads. Capture: `PF4` (NRST), `UART4_TXD`, `UART4_RXD`/`Murata.PA2`, `Murata.PA3`.
  - Capture window: from `gpioset` release through 1 s after `VER_REQ`.
  - Determine which side is silent and at what bit time, and whether either line idles low (no pull) or shows framing errors.
  - **Outcome:** definitive root cause; update earlier steps' disposition and define the targeted fix (firmware bug, pad config, hardware net break).

- [ ] **Step 5 — ABX00043 schematic verification of the direct-route hypothesis.**
  - Manually trace the [Portenta Max Carrier schematic PDF](https://docs.arduino.cc/hardware/portenta-max-carrier/) for three nets:
    1. `Murata.PA2` and `Murata.PA3` → `i.MX UART4_TXD` / `UART4_RXD` (expect: only series resistors; no level shifter / no mux / no buffer).
    2. `Murata.NRST` → `H747.PF4` (expect: 1 MΩ external pull-up).
    3. `Murata.BOOT0` → `H747.PA11` (expect: direct, no buffer / no mux).
  - Record findings in [`CHIP-DOCS/IMX8MM_UART4/findings.md`](CHIP-DOCS/IMX8MM_UART4/findings.md) and [`CHIP-DOCS/MURATA_CMWX1ZZABZ_078/findings.md`](CHIP-DOCS/MURATA_CMWX1ZZABZ_078/findings.md).
  - **Pass criterion (closes Blocker C):** all three nets confirmed direct → file a one-page net map and explicitly disposition U16–U22 as belonging to other carrier subsystems (RS-232/RS-485/audio).
  - **On fail (unexpected mux found):** reopen Phase D with a real, schematic-derived target.

### Blocker disposition matrix

- [x] **Blocker A — W1-7 protocol bring-up gate (primary). CLOSED 2026-05-11 (evening).**
  **Go criterion (met):** on `/dev/ttymxc3` at `921600 8N1`, end-to-end Method G probe completes binary `VER_REQ`/`VER_URC` and `STATS_DUMP_REQ`/`STATS_URC` with `HOST_PARSE_ERR=0` and all UART error counters = 0; probe `rc` dropped from 2 → 1 (remaining `rc=1` is the separate SX1276 register-readback failure tracked under W1-8). The 20-cycle quant gate is the final acceptance check for the W1-7 milestone — see test result alongside [`bench-evidence/`](bench-evidence) once captured. **Cleared by Step 6.**

- [ ] **Blocker B — No deterministic board-level ingress gate condition.**
  **Revised go criterion:** a reproducible **pad-config or firmware-AF state** (not GPIO pin) that consistently changes ingress classification across immediate repeats.
  **Plan:** Steps 1 and 2 each independently satisfy this if they change classification. The 34-pin Phase D-1/D-2/D-3 GPIO sweep is preserved as the *negative corpus* that ruled out the "Linux-controlled mux SEL" hypothesis.

- [ ] **Blocker C — ABX00043 net-ownership extraction for UART route-control.**
  **Revised go criterion:** verified net map for the Murata UART4 link from the ABX00043 schematic, confirming or refuting the BSP-derived direct-route hypothesis.
  **Plan:** Step 5. The previously planned multi-pin / polarity / timing combinatorics in Phase E is **dropped** as unsupported by the BSP overlay.

- [ ] **Blocker D — Timed hold-window dependence.**
  **Disposition:** **closing as a root-cause dimension** (not reproducible in the 100/500/1500 ms sweep). Replaced by the NRST → first-byte timing alignment work in Step 3. Once Step 3 passes, this checkbox can be ticked with the "closed by re-scope" disposition.

**References (current):** synthesis note [`../AI NOTES/2026-05-11_Blocker_Research_Synthesis_Copilot_v1_0.md`](../AI%20NOTES/2026-05-11_Blocker_Research_Synthesis_Copilot_v1_0.md); Phase D negative corpus [`../AI NOTES/2026-05-11_Phase_D1_GPIOB_Sweep_Results_Copilot_v1_0.md`](../AI%20NOTES/2026-05-11_Phase_D1_GPIOB_Sweep_Results_Copilot_v1_0.md), [`../AI NOTES/2026-05-11_Phase_D2_GPIOF_Sweep_Results_Copilot_v1_0.md`](../AI%20NOTES/2026-05-11_Phase_D2_GPIOF_Sweep_Results_Copilot_v1_0.md), [`../AI NOTES/2026-05-11_Phase_D3_GPIOD_Sweep_Results_Copilot_v1_0.md`](../AI%20NOTES/2026-05-11_Phase_D3_GPIOD_Sweep_Results_Copilot_v1_0.md); upstream BSP [`ov_carrier_enuc_lora.dts`](https://raw.githubusercontent.com/arduino/meta-arduino/scarthgap/meta-arduino-nxp/recipes-bsp/device-tree/arduino-device-tree/portenta-x8/overlays/ov_carrier_enuc_lora.dts).

---

## Radio system — v25.0.7+ outstanding work (added 2026-07-25)

### Week in review, 2026-07-24 → 08-01 (radio campaign summary)

One paragraph per finding, newest context first; every claim carries evidence
in `bench-evidence/` or a commit. PR #86 (merged, `ffae3e51`) holds the bench
campaign; PR #87 (merged, `47cff1b7`) holds firmware Batch 1.

**Link measurements that changed the architecture.**
- **The ack was destroying the command channel**: suppressing the tractor echo
  took in-stream command delivery 56% → 91% (CIs disjoint). Standing rule: no
  acks on actuation; NACK-style feedback only where the receiver holds
  information the transmitter cannot derive (F10 stale-tile design).
- **The keyframe self-heal is net harmful** (n=2/side: +1.88 pts loss, −16%
  frames, +31% timeouts — it amplifies the condition it fires on). Kept only
  because the persistent canvas makes silent tile-staleness worse; replacement
  is F10 (`0x6C` stale-tile bitmap, 84× cheaper than a keyframe).
- **Coding rate stays 4/5**: zero payload CRC errors in ~19k frames — losses
  are receiver-readiness, not corruption. Revisit trigger: `rx_decode_err /
  rx_frames > ~1%` in a field run. Preamble work (F4) later **dropped**: loss
  attribution showed index 0 is the *least* lossy position, refuting the
  re-arm-gap hypothesis it rested on.
- **The index-10 notch → our own pacer.** A reproducible 55–59% loss of
  fragment index 10 (idle-gated, ≥1 s) was isolated to `AirtimeBudget.admit()`
  — a token bucket whose rolling 1.0 s window blocks the ~10th fragment after
  any drained-window idle. Confirmed causally by moving the budget. **Smooth
  pacing** (same duty, spread; 0.92 headroom after the 1.00 version regressed
  19.4% loss) shipped as default: notch 59→2.15%, saturated loss −40% at
  −2.7% goodput. Headroom sweep says 0.92 stands — and exposed the metric
  trap: **rank by frames_published, not goodput** (best goodput in the whole
  record came from the worst-loss config).
- **Single-copy command delivery is now 99.8%** (628/629 pooled, was 91.1%
  under the bucket): smooth pacing's ~17 ms inter-fragment gaps exceed the
  10.3 ms command ToA, so every gap is a command slot. The gap-tuning trade
  dissolved (goodput flat 15–80 ms; keep 40). **Firmware Batch 2 (TDMA slot)
  demoted from prerequisite to optimisation** (+0.2 pts measured ceiling).
- **Encode-to-fit verified on air with the real camera** (RS-3.3): 472 frames
  delivered; keyframes 2381–2430 B against a 2436 B budget. Requires
  `LIFETRAC_USE_LORA_BRIDGE=1` (three-way gate; without it the service
  captures and silently discards). Harness has `-TxFeed camera`.

**Firmware landed.**
- **FCC §A5 ERP clamp now enforced in hardware** (was computed and discarded;
  antenna-gain declarations never reduced power). Ceiling-not-target; no bench
  power change (allowance 17, configured 14). Residual: RS-10.18.
- **FHSS per-link hop seed** (CFG 0x17/0x18; was hardcoded (0,0,0) — every
  radio hopped identically). `LIFETRAC_FHSS_LINK_ID` is LINK-scoped.
- **Batch 1 merged on PR #87 (`47cff1b7`) and ACCEPTED ON AIR 2026-07-30**
  (F7 phase bias, F8 RX_FRAME_URC phase tail, F9 opmode gate, F6 epoch-drift
  lock-out with grid adoption). All four verified on the two-board bench —
  see `bench-evidence/FW_BATCH1_acceptance_2026-07-30/RESULTS.md` and the
  checked-off acceptance list below.

**Instruments and infrastructure.**
- Loss attribution (`lost_frag_idx`, `air_gap_by_class`) with out-of-order
  retraction — three of its own bugs found by reconciling against byte
  counters; the standing check is "attributed ≈ frags_tx − rx_frames".
  Instrument valid at pipeline depth ≤ 2 only.
- CI repaired: the base-station gate had never installed dependencies (49/55
  errors were imports; an always-red gate carries no information). Pinned
  test env; Pillow was a genuinely missing *runtime* dep. Python gate now
  green; `L072 firmware static checks` remains the only other trustworthy job.
- `SETTINGS_REFERENCE.md` (810 settings), `FIRMWARE_BATCH1_MAPS.md` (verified
  maps; the F6 recovery-loop flaw was caught on paper), 69 build intermediates
  untracked, size-budget checker's parse bug fixed (schema drift open as
  RS-5.8).

**Corrections culture (kept on the record):** the 44 ms-per-fragment
decomposition (retracted; real inter-fragment dead air is 5.0 ms), the F4
preamble recommendation (retracted after measurement), the RS-3.3 "three
defects" (one missing flag), the "camera_service blocked" diagnosis (it was
parked correctly), and the E3–E6 instrument over-attribution (three classifier
bugs). Method rule that caught most of these: instrument before diagnosing,
and reconcile every per-index claim against byte counters.



> **Context:** the 2026-07-23→25 sessions landed slot-clock FHSS (2× fixed-channel),
> the first DTS BW500 air link (**1.76 KB/s sustained**, 6.1× baseline), operator
> selectors for encoder + radio profile with an auto policy, and the **LoRa-only
> tractor control plane** (0xFB command frames; base→tractor over the radio, MQTT
> demoted to intra-board hops). Live-air runs 31–33 then killed two real bugs
> (raw-armed RXCONT invisible to firmware TX state; LBT refusing command TX under
> load). Roadmaps: [`../AI NOTES/2026-07-25_LoRa_Image_Pipeline_Future_Work_Roadmap_Copilot_v1_0.md`](../AI%20NOTES/2026-07-25_LoRa_Image_Pipeline_Future_Work_Roadmap_Copilot_v1_0.md)
> (speed/reliability queue) and [`../AI NOTES/2026-07-25_Keyframe_Elimination_Strategies_Copilot_v1_0.md`](../AI%20NOTES/2026-07-25_Keyframe_Elimination_Strategies_Copilot_v1_0.md)
> (K-phases). Profile ladder measured on bench: p0 fixed ~307 B/s · p1 FHSS 699 B/s
> · p2 DTS 1755 B/s. Evidence: `bench-evidence/radio_monitor_2026072{4,5}_*`.

### RS-0 — 2026-07-26 web-UI wiring review + fix batch (code-landed, AIR-TEST QUEUE)

> **Context:** the 23-agent static review (`bench-evidence/web_ui_wiring_review_2026-07-26/REVIEW.md`)
> traced every UI control into the radio path. Verdicts: encode-MODE selection
> was active + closed-loop end to end; encode QUALITY had **no transport**;
> hydraulic drive + E-stop do NOT ride the 0xFB plane (they depend on
> lora_bridge, still "DRAFT FOR REVIEW", on a second radio, with zero delivery
> feedback). The same-day fix batch landed code-only (boards were powered off —
> NOTHING below is air-verified yet):

- [x] **RS-0.1 Quality over 0x63** — optional second args byte (1-100) on the
  ENCODE_MODE command; camera_service clamps to [20,100] into WEBP_QUALITY and
  echoes `"quality"` in the 0x68 ack; settings page gained a slider; store file
  is now JSON `{mode, quality}` (legacy bare-line still read). Backward
  compatible both directions (old tractor reads args[0] only; new tractor
  treats a 1-byte frame as "keep quality").
- [x] **RS-0.2 BTC4 placebo modes removed from UI** — server catalogue, cycle
  order, and both metadata maps; EncodeMode wire values 4/5 stay reserved.
- [x] **RS-0.3 Pump-gate fix** — the completion-aligned command pump was gated
  on the never-fed legacy `_ctrl_out` queue and NEVER fired; it now also fires
  on `_pending_cmds`, with a new 0.4 s per-command retry spacing so the
  20-attempt budget spans the full 10 s deadline.
- [x] **RS-0.4 RS-1.5 hardening** — `_set_pending` replaces the body + resets
  the budget when the same opcode arrives with a new payload (rapid A→B mode
  change no longer silently drops B); 0x68 only clears the pending 0x63 when
  the ack's `"requested"` matches the pending mode byte (stale retained-ack
  replay can no longer falsely confirm); tractor suppresses retained-identical
  ack re-radiation on MQTT reconnect and lock-guards the ack swap.
- [x] **RS-0.5 v2-path mid-burst command dispatch** — `wait_for_tx_done` gained
  `rx_sink`; the DEFAULT serial fragment loop and the tractor's command TX now
  dispatch 0xFB frames captured during the TX-verdict wait instead of dropping
  them (v3 got its fix 2026-07-25; this is the v2 half).
- [x] **RS-0.6 Retained-pin incident class closed at three points** — web_ui no
  longer republishes a retained profile from the module default at boot in
  auto mode (policy lazily seeds from the broker's actual retained pin);
  retained publishes carry `ts`; the daemon ignores retained radio_profile
  pins older than 600 s. NOTE the behavior change: a daemon restart >10 min
  after the last operator action no longer re-applies the profile pin
  automatically (web_ui restart or operator action refreshes ts).
- [x] **RS-0.7 E-stop honesty** — /api/estop returns real broker-delivery state
  (503 when MQTT is down) + audit record; the UI shows a banner on every
  outcome incl. tap-to-login on session expiry (was: totally silent 401).
  Gamepad START shares the path. Radio-hop delivery is STILL unacknowledged —
  see RS-9 (drive/E-stop opcodes on the 0xFB plane vs productionizing
  lora_bridge; operator feedback for the drive path).
- [x] **RS-0.8 Frontend truthfulness** — stuck-button latch across
  controls-locked transitions fixed (worst case: silent take-control re-send);
  sidebar rows rewired to `control/link_airtime`; "Pkt loss" relabeled "Telem
  use"; RSSI row fed from link_stats; safe-mode override now VISIBLE on the
  encoder pill (was an empty stub); new "ctrl radio" heartbeat pill exposes a
  dead lora_bridge; /api/encode_mode/cycle persists (restart no longer flips
  modes); /api/health/refusal + /api/audit/view_mode session-gated;
  /api/bench/radio no longer freezes the event loop (to_thread).
- [x] **RS-0.10 Adversarial review round on the fix batch** (13-agent workflow;
  7 agents completed before a session-limit cut, so the protocol-compat lens
  and 5 verifiers did not run — **the batch has NOT had a full second-pass
  review**). Confirmed findings, all fixed in the same batch:
  - 0x68 ack matched the mode byte only, so an in-flight ack from the
    previous (same mode, old quality) command falsely confirmed a
    quality-only change — the exact RS-1.5 silent-discard class, reintroduced
    by the new quality feature. Now compares the ack's effective quality
    against our request clamped the way camera_service clamps it, and an ack
    with no `quality` field never confirms a quality command. Covered by
    `tests/test_encode_mode_ack_matching.py` (15 tests).
  - The ack path dropped `self._lock` between reading the pending body and
    popping it, so a paho-thread `_set_pending` in that window was popped
    unacked → now a single-acquisition compare-and-pop.
  - `_publish_radio_profile`'s "auto" no-boot-publish left a fresh broker
    with NO pin at all (the policy only publishes on a transition), so the
    daemons would sit on their env default forever → the policy now seeds
    the link once when no pin exists, defers seeding until MQTT is
    connected, and tracks whether a pin was ever observed.
  - The 600 s retained-pin gate also killed the daemon-restart convergence
    path → the FIRST retained delivery after process start is now always
    honored (that replay is the restore); only reconnect replays age out.
  - Settings-page quality POST restated a possibly-stale mode, silently
    reverting mode changes made from the console/gamepad → `mode` is now
    optional server-side and the page sends quality alone.
  - Safe mode was invisible to any page loaded AFTER the edge (the bridge
    publishes it retained + edge-only) → web_ui caches it and serves it on
    `/api/encode_mode/current`.
  - The new ctrl-radio pill latched a permanent false "STALE" after any
    telemetry-WS drop because `wsTele` had no reconnect → `wsTele` now
    auto-reconnects (also un-freezes the source banner / controls-lock /
    camera echo, a pre-existing review finding) and the pill distinguishes
    "no telemetry link" from "radio quiet".
  - Also fixed: bench-radio helper single-flight (moving it off the event
    loop removed the accidental serialization protecting the shared L072);
    v2 `rx_sink` frames are now dispatched on the QoS-refusal and RF-timeout
    paths too; E-stop's paho<1.6 fallback no longer reports a false FAILED;
    `_set_encode_mode_override` persists before mutating runtime state;
    encode-cycle surfaces session expiry instead of failing silently.
- [ ] **RS-0.12 ⚠ THE CONTROL PLANE DOES NOT DELIVERY UNDER LOAD — measured
  2026-07-27 from the 2026-07-26 archive.** Re-analysis of yesterday's own
  logs (no hardware needed) overturned the control-plane result and the
  geometry every latency estimate was built on. **This blocks the RS-9
  single-radio architecture decision and the RS-0.9 air tests.**
  - **In-stream delivery is ~0.** Record run (`174656`): base logged 94
    command TXs `OK (on air)`, `cmd_tx_fail=0`; the tractor logged **0**
    receptions — all 20 of its `LoRa cmd:` lines are timestamped
    22:31:44–50, before the stream's first frame-done at 22:32:01.658.
    Aggregate DTS with the reverse slot on: **0 of 386 copies** (95% upper
    bound 0.78%). FHSS: **1 of 701** (0.14%).
  - **The gap geometry was wrong by ~9×.** Measured inter-fragment dead
    air at DTS is **4.98 ms** (dt_med 104.884 ms − 99.904 ms ToA; stable
    4.87–5.01 ms across 8 runs and 6 SHAs) — not the ~44 ms this repo has
    been citing. The 44 ms was a per-FRAME host-turnaround number from
    Run D promoted to a per-fragment radio window. Worse, those gaps are
    **deaf by construction**: `sx1276_tx.c:259` only re-arms RX when the
    FIRMWARE-tracked state is RX_CONT, but the host arms RXCONT via a raw
    register write the firmware never sees, so `sx1276_tx_cleanup()` parks
    the modem in STANDBY after every fragment. Listening exists ONLY in
    the train boundary, restored once per train at `image_tx_daemon.py:1073`.
  - **The real window is the train boundary and it is generous: 242.6 ms
    every 1850 ms** (record run; 92.3 ms every 449 ms in the soak; budget
    closes exactly: 736.5 s airtime + 37.0 s intra-fragment + 116.4 s
    boundary = 889.9 s span). So **frame size is NOT the constraint** — a
    15.4 ms bare frame, a 20.5 ms D13 frame and a 25.7 ms GCM-128 frame
    all fit ≥9× over. Choosing a cheaper crypto profile buys *zero*
    additional delivery opportunities. **Cadence is the constraint:
    0.54 usable windows/s.** Airtime is not the constraint either (17–24%
    of wall clock is already dead air; 10 Hz × 15.4 ms = 15.4%).
  - **It is a scheduling failure, not a physics failure.** Record-run
    phase analysis: the 95 in-stream command TXs land at offsets
    p10=176 / med=1225 / p90=1570 ms into an 1869 ms train period whose
    armed window is the first ~243 ms — i.e. near-uniform, firing squarely
    into the middle of the tractor's transmission. Consistent with the
    in-tree note that the aligned pump was dead (`image_rx_daemon.py:1083`).
  - **A working configuration EXISTS in the archive:** Run J (`084712`,
    no parity, no prepare-ahead, no train gap, 65 ms window every 243 ms,
    255 ms copy spacing) delivered **14 of 24 in-stream copies = 58%**,
    3.2× chance, at the same ~75% util. So the raw-opmode RXCONT re-arm
    genuinely works. Something introduced between Run J and the RS-3.10
    runs — `parity_group=4`, `TX_PREPARE_AHEAD=1`, `train_gap_ms=40`, in
    some combination — destroyed a working alignment. **No run varies
    them one at a time.** Open anomaly: the soak's pump WAS clustered at
    the boundary (offset med=77 ms vs an 87–92 ms window, 222/255 copies
    within 130 ms of train-done) and still delivered 0 outside the fault
    stall. Geometry says ~20% by chance alone; observed 0 (P=1.8e-22).
  - **Consequence for RS-9:** no drive cadence or latency bound is
    supported by any evidence we have. Even at Run J's best-ever 58%/copy
    you need ~5.3 copies at ≥255 ms spacing ≈ **1.35 s for ONE one-way
    command at 99% confidence** — two orders of magnitude off a hydraulic
    loop, and disqualifying for E-stop. Every command ever flown was a
    2-byte body (10.304 ms, firmware-confirmed `pkt_toa_us=10304` in
    115/115 and 275/275 TXs); a real 16 B ControlFrame has NEVER been on
    air and can only do worse.
  - [ ] **DECISIVE NEXT RUN — phase-swept command delivery.** At DTS
    saturation, have the base transmit a 26 B control frame at a COMMANDED
    offset from each train boundary (not on reassembly completion),
    sweeping the offset in ~20 ms steps across the full train period, and
    count tractor-side receptions per offset bin. Instrument the tractor
    to log a monotonic timestamp when RXCONT is actually re-armed
    (`image_tx_daemon.py:1073`) and when the next train's first fragment
    is submitted — that pair IS the armed window, measured not inferred —
    and stream it back so both clocks can be tied together (cross-board
    skew is demonstrably ≥50 ms: runs `163103`/`133257` log a tractor
    dispatch AFTER the base already has the ack). One 5-min run yields
    P(delivery | phase) and settles whether the single-radio architecture
    is solvable. Two cheap add-ons: record `LIFETRAC_ALIGNED_PUMP` + the
    three RS-3.10 knobs in `params.txt`, and log a raw gap histogram
    instead of med/p95 (`image_rx_daemon.py:1139-1145`, two lines).
  - [ ] **Fix the contaminated observable** — `REQ_KEYFRAME` must not be
    acked by any arriving keyframe. Either tag requests and require a
    matching response, or count only keyframes whose generation the
    tractor attributes to a received request (the 0x68-style content
    check already added for ENCODE_MODE is the pattern).
- [ ] **RS-0.11 Finish the second-pass review** — re-run the protocol-compat
  lens and the 5 cut verifiers (`Workflow({scriptPath: ...
  review-control-plane-fix-batch-wf_4953caa7-796.js, resumeFromRunId:
  'wf_4953caa7-796'})` replays the completed agents from cache).
- [ ] **RS-0.9 AIR-TEST QUEUE (first bench session with radios on):**
  1. Encode mode+quality smoke: cycle modes from the pill, then set quality
     40→80 from settings; confirm 0x68 acks echo `quality`, pill tooltip
     shows `@ qNN`, and frame sizes shift accordingly.
  2. **Aligned-pump A/B (highest-risk item in the batch).** The 171/1
     convergence soak was measured with the aligned pump DEAD, so the
     aligned path is unproven on air: our command TX makes the base deaf
     for its ToA plus the host round trip, and if that overruns the
     tractor's ~40 ms reverse-slot gap it can clip the head of the next
     train — i.e. trade image throughput for command latency, against the
     stated priority. Run the command soak twice, `LIFETRAC_ALIGNED_PUMP=1`
     (new default) vs `=0` (pre-fix behavior), and compare BOTH convergence
     (delivered/gave-up) and goodput/util. Keep whichever wins; the env
     knob exists so this needs no code change at the bench.
  3. v2-path command test: run one session with `LIFETRAC_TX_PIPELINE`
     unset (serial path) and confirm mid-burst command delivery now works
     there like v3.
  4. Rapid mode-change test: A→B within 1 s; confirm B (not A) lands.
  5. Auto-profile boot test: restart web_ui with auto selected mid-run;
     confirm NO retained re-pin and no profile flap.

### RS-0.14 — Control-plane + image schedule (design converged 2026-07-27)

Full design: [`CONTROL_PLANE_DESIGN.md`](CONTROL_PLANE_DESIGN.md). Adopted
direction: **control-first TDMA** (fixed control schedule primary; image fills
the rest), with **per-slot skip frames** contracting the DTS superframe (skip =
explicit 10.3 ms frame carrying free heartbeat/ack/budget freight, NOT CAD
silence), **slot-stealing** at FHSS, and **encode-to-fit** tile packing sized to
the live fragment quantum. FHSS and DTS share one 200 ms period, different
interiors. The skip frame supersedes the two-state IDLE/ACTIVE machine.

**2026-07-27 addition — the "ditto" repeat frame.** The control slot now has
THREE occupancies: SKIP (idle, 10.3 ms, deliberately lets control go stale —
safe because the operator is neutral), **DITTO** (steady stick: re-apply
ControlFrame `ref_seq`, 15.4 ms D13, DOES refresh the deadman), and FULL
(20.5 ms D13). Ditto carries a **u16 ref_seq and is honored only on exact match
with the receiver's last-applied frame** — this is safety-critical, not an
optimization: a naive "repeat last" lets a lost transition frame strand the
tractor on a stale command while dittos keep refreshing its deadman (base
commands STOP, frame lost, tractor repeats FORWARD indefinitely). Mismatch /
malformed / nothing-applied → ignore → deadman → neutral, i.e. a desync
degrades to the ordinary loss path. Wire format + the `ditto_applies()`
reference rule are implemented and unit-tested now (`CMD_OP_CTRL_DITTO` 0x6B);
the ref bytes are free by symbol quantization. Airtime saving is honest but
modest (one quantization step: 5.12 ms at BW500 ≈ 3.5% image); the real prize
may be delivery probability, which run 2 below measures.

**Shipped tonight (code-only, bench-testable without radios; 85/85 tests pass):**

- [x] **RS-0.14a Encode-to-fit increment** — budget now bounds the WIRE payload
  (header+bitmap charged inside the cap; oversized-first-tile bypass removed) so
  a 243 B budget is truly one fragment; greedy-continue packing; carry fix
  (dropped changed tiles re-flag next frame); age-escalation (rolling refresh
  converges under motion); live per-profile budget via retained
  `tractor/link_budget` → `LinkBudget.update` (encoder finally sizes to
  243/203 not a boot-frozen env); batcher `_frag_body_b()` profile-aware;
  quality-only 0x63 no longer forces a keyframe. Tests:
  `base_station/tests/test_encode_to_fit.py`.
- [x] **RS-0.14c Ditto wire contract** — `CMD_OP_CTRL_DITTO` (0x6B),
  `pack_ctrl_ditto` / `parse_ctrl_ditto` / `ditto_applies` in lora_proto, the
  last a pure function so the H7 can reuse the anti-desync rule verbatim.
  4 tests incl. the exact-match contract, malformed-args rejection, the
  free-quantization property, and the one-symbol-step saving (pins the doc's
  number against drift). Nothing transmits it yet — the drive plane needs
  Route B first — but the contract is fixed and reviewable now.
- [x] **RS-0.14b Bench instrumentation** — `CMD_OP_PROBE` (0x69) / `PROBE_ECHO`
  (0x6A): base fires a no-op probe at fragment-RX-complete, tractor logs+echoes,
  base measures honest in-stream delivery + RTT. `LIFETRAC_REACTIVE_FIRE` +
  `LIFETRAC_PROBE_PHASE_SWEEP_MS`; raw `air_gap_hist(ms)` (bimodal, med/p95 hid
  the boundary mode); keyframe-ack clear logged UNVERIFIED (source of the
  retracted 171/1). Harness gained `-AlignedPump / -ReactiveFire /
  -ProbePhaseSweepMs`, all recorded in `params.txt`.

> **BENCH SESSION 2026-07-29 — runs 1 and 2 DONE.** Results:
> [`bench-evidence/RS_0_12_phase_sweep_2026-07-29/RESULTS.md`](bench-evidence/RS_0_12_phase_sweep_2026-07-29/RESULTS.md).
> Six runs, tractor-side ground truth. Settled: **pipeline v3 is the entire
> Run-J regression** (a *harness default*, not a code change — default now
> flipped); **frame size is irrelevant on v3**, so keep 3000 B (best delivery
> AND best goodput, ~2000 B/s at 56% delivery, pooled n=239);
> **the armed window is real, at frame completion, ~60–80 ms wide**;
> **frame size buys no delivery**, so ditto is airtime-only and the
> **envelope is GCM-128** (supersedes RS-8.6's D13). Opportunistic delivery
> caps ~56% — proves the window, insufficient for a control plane, which is
> the case FOR the firmware slot. New finding: **echo RTT is dominated by
> train length** (1482 ms at 3000 B vs 245 ms at 250 B), so ack-gated
> commands pay a full train — argues for one-way actuation + deadman.
> Run 3 (encode-to-fit) NOT done: the bench feeds pre-built frames straight
> to image_tx_daemon, so `camera_service` is not in the loop — needs the
> real-camera path (RS-3.3).

**Tomorrow's ordered bench plan (see CONTROL_PLANE_DESIGN.md §8):**

- [ ] **1. Run-J bisection (cheapest, first).** Recover the 58% alignment:
  toggle ONE of `-AlignedPump` / `-TxBatch` / `-TxPrepareAhead` / `-ParityGroup`
  per run, scored tractor-side on `LoRa cmd:`.
- [ ] **2. Reactive-fire phase×size sweep (RS-0.12, decisive).**
  `-ReactiveFire 1 -ProbePhaseSweepMs "0,20,40,60,80,100,120" -ProbeSizesB "23,38"`
  for ≥10 min (14 bins × ≥30 samples at the 0.5 s min gap). Sizes are a D13
  **ditto** (23 B) and a D13 **control frame** (38 B) — the two frames the real
  control plane sends. Read the cumulative `probe_grid:` line plus
  `air_gap_hist(ms)`. Sets the guard budget, P(delivery|phase) (best-bin high →
  DTS schedule buildable; ≤60% → stream-off A5), AND P(delivery|size) — if 23 B
  ≫ 38 B, ditto is load-bearing for reliability and D13 beats GCM-128; if equal,
  ditto is only an airtime nicety (~3.5%) and GCM-128 keeps handheld parity.
  See the decision table in CONTROL_PLANE_DESIGN.md §8.
- [ ] **3. Encode-to-fit verify.** `LIFETRAC_FRAGMENT_BUDGET=1`: confirm true
  single-fragment frames at both profiles, no runt sawtooth, mono_g4/y_only
  tiles-per-frame match §5; quality sweep 40→80 with no keyframe storm.
- [ ] **4. After 1–3:** decide envelope (D13 vs GCM-128, §6), then start Route B.

**Design follow-ons (post-measurement, tracked):** quality servo (slow AIMD on
avg tile bytes, ROI-pair aware); gap-tolerant-merge keyframe-request debounce;
skip-frame + mandatory-beacon firmware (L072); SF link-ladder idle fix; speed-
gated deadman ladder; the `SAFETY_CASE.md` three-chain correction.

### RS-0.13 — Single-radio control-plane options (decision pending)

Full analysis: [`SINGLE_RADIO_CONTROL_PLANE_OPTIONS.md`](SINGLE_RADIO_CONTROL_PLANE_OPTIONS.md).
Operator has ruled out a second radio, so drive + E-stop must share the image
radio. Six architectures enumerated (A0 image-only … A5 stream-off doctrine);
Route A, bare-0xFB actuation and D13-as-the-choice are **rejected with verified
evidence**. Three things are settled: **envelope = GCM-128** (cadence, not frame
size, is the constraint — all envelopes fit the boundary window ≥9×);
**E-stop by absence** (the 200 ms deadman is airtime-free, unforgeable, and
delivery-independent); **Route B is unavoidable** for any delivered drive.
No delivered-drive architecture can be committed until RS-0.12's phase-swept
measurement returns `P(delivery | phase)`.

No-regrets work, correct under every surviving architecture (do first):

- [ ] **RS-0.13a Fix the contaminated `REQ_KEYFRAME` observable** —
  `image_rx_daemon.py:1064` clears a pending request on ANY `frame_kind==1`.
  Prerequisite to trusting any further delivery metric (this produced the
  retracted 171/1).
- [ ] **RS-0.13b Run-J bisection A/B** — toggle exactly one of `parity_group` /
  `TX_PREPARE_AHEAD` / `train_gap_ms` per run, scored TRACTOR-side on
  `LoRa cmd:` truth. Zero code, ~15 min; may recover Run J's 58% alignment.
- [ ] **RS-0.13c `/api/estop` must gate the control publisher** — VERIFIED
  defect: `_base_controls_allowed()` (`web_ui.py:874`) gates only on
  `active_source`, never on E-stop state, so `ws_control` keeps forwarding
  20 Hz joystick frames after a software E-stop.
- [ ] **RS-0.13d Fix SRC_BASE arbitration** — VERIFIED: `pick_active_source`
  (`tractor_h7.ino:585`) needs a fresh heartbeat AND control frame, but
  `web_ui.py:36` imports only `pack_control` and never calls `pack_heartbeat`
  (`lora_proto.py:266`). **Any base-originated drive is silently inert today.**
- [ ] **RS-0.13e Debuggability floor** (RS-9.1/9.5) — per-magic RX + MAC-fail
  counters, fault on undeliverable ControlFrame-shaped traffic.
- [ ] **RS-0.13f Close RS-8.3 `boot_ctr`** + minimum auth posture before ANY
  actuation opcode rides the link.

### RS-1 — Control-plane verification (next bench session, highest priority)

- [ ] **RS-1.1 One clean control-plane run** — confirm the tractor now hears
  0xFB commands in its **inter-fragment listening gaps** (per-fragment
  `_ensure_rxcont` + drain fix, landed `faed3f02` but not yet air-verified)
  and completes the full **two-phase DTS→FHSS→DTS handshake** (cmd → ACK on
  old grid → both switch → proof-of-life → CONF; independent 45 s
  revert watchdogs).
  **HANDSHAKE AIR-VERIFIED 2026-07-26 (run R,
  `radio_monitor_20260726_133257`) — accidentally, via the PRODUCTION
  trigger:** the freshly-redeployed web_ui republished its persisted
  profile at startup, and the daemons executed a live FHSS→DTS two-phase
  switch under saturated traffic: Phase-A retries on the old hop grid
  (RFCO shows the ACK radiating at 925.25→915.25 MHz hops — RS-4.6 freq
  visibility working at FHSS), base "tractor ACK — switching locally",
  tractor "switching 1 → 2", proof-of-life on the new grid in 7 s, CONF
  delivered, stream unbroken at 1780 B/s. **Still open from this item:
  the deliberate CONF-drop revert test** (both 45 s watchdogs) and the
  command-reception half is covered by the runs C–J arc evidence. Use the on-board injector pattern
  (`_ctrl_inject.sh` via `docker exec rx_smoke` — host→base IP is dead on
  this bench and host-side adb concurrent with the harness wedges the run).
  Include one deliberate CONF-drop to watch both ends revert cleanly.
  **Partial air evidence 2026-07-25 (new firmware):** `ENCODE_MODE` 0xFB
  commands received in the tractor's inter-fragment gaps in every
  re-baseline run — but **only during the pre-saturation ramp. At
  saturation no command was observed arriving, and the base's ~24
  keyframe-request pokes never appeared tractor-side** (the RX daemon's
  send is unlogged, so not-sent vs sent-and-lost is indistinguishable —
  add a log line + counter there first). Command delivery under saturated
  downlink is now the sharpest open control-plane question → fold into
  the RS-9.8 soak pass criteria.
  **Progression measured 2026-07-25 (runs C→G): 0/11 → 3/12 commands at
  DTS saturation**, via three stacked fixes each removing a proven
  mechanism: RS-4.12 (radio deaf in STANDBY through every turnaround),
  completion-aligned command TX on the base (any-fragment alignment is
  chance — post-RS-4.12 the only window is per-TRAIN), and the tractor
  host's pipelined TX_DONE loop **silently discarding RX_FRAME_URCs**
  mid-burst (commands the firmware heard, dropped by the host — fixed).
  **Residual gate unidentified from logs. Next diagnostic queued: diff the
  tractor firmware `radio_rx_ok` counter against commands-sent per run** —
  radio-counted ⇒ host-path remainder; not counted ⇒ RF/timing. Evidence:
  [`bench-evidence/RS_throughput_rebaseline_2026-07-25/`](bench-evidence/RS_throughput_rebaseline_2026-07-25/).
  **ARC CLOSED 2026-07-26 (runs H/I/J): command delivery at DTS saturation
  is now near-total at zero goodput cost.** The diagnostic (H) proved the
  host path perfect (`radio_rx_ok=5=dispatched`) and the loss to be window
  misses (`RADIO_CRC_ERR=0`); I found the ≥120 ms pump gate being defeated
  by `_maybe_switch_profile`'s every-pass drain-all (the pump had been
  decorative since it was written); J, with the pump finally exclusive:
  **16/26 copies delivered (62 %/copy, ~3× chance), 14 REQ_KEYFRAME
  receptions from 12 commands, goodput unchanged 1779 B/s.** Five stacked
  mechanisms total, each measured before/after — see the evidence NOTES
  arc summary. RS-1.5 ack-driven convergence remains the field-grade
  closure on top of these odds.
- [ ] **RS-1.2 Base RX-worker freeze under bidirectional load** — run 33
  froze the base worker at 15:30:38 during simultaneous command TX + image
  RX (stats thread alive, worker stuck; suspect blocking UART write vs
  RX-drain contention in `HostLink`). Chase at the firmware/HostLink level:
  add a write timeout / non-blocking send path, instrument the worker loop
  with a heartbeat counter, and soak bidirectional traffic ≥30 min.
  **The control plane cannot be trusted under load until this closes.**
  **30-MIN SOAK PASSED 2026-07-26 (run W,
  `radio_monitor_20260726_171138`): the freeze did not reproduce** —
  181/181 stats intervals on both daemons, rx_frames climbed to 15,238
  continuously, goodput flat at ~1870 B/s, under full bidirectional load
  with the post-run-33 stack. 15× the exposure of the original failure.
  The explicit write-timeout/heartbeat hardening remains worth doing as
  defense-in-depth, but the *freeze* trust condition is met for DTS.

  > **⚠ RETRACTION 2026-07-27 — the "171/1 command convergence" figure
  > originally quoted here was a MEASUREMENT ARTIFACT and is withdrawn.**
  > It counted convergences, not deliveries. `image_rx_daemon.py:1064-1067`
  > clears a pending `REQ_KEYFRAME` on ANY arriving frame with
  > `frame_kind == 1`, and the synthetic camera emits keyframes on its own
  > cadence — so the encoder's routine keyframes were "acking" requests
  > that were never delivered, and in 61 of the 171 cases never even
  > transmitted (attempts histogram: `{0:61, 1:53, 2:21, 3:14, 4:7, 5:9,
  > 6:3, 7:1, 9:1, 11:1, 20:1}`). Ground truth from the tractor's own log
  > in that same soak: **26 `LoRa cmd:` receptions total, of which only 6
  > arrived in-stream — all six inside a 3.19 s window when a firmware
  > FAULT (code=0x0B) had stalled the tractor's transmitter.** The
  > derived p50/p90/p95 of 1.5/5.7/7.3 s measured the KEYFRAME INTERVAL,
  > not control latency. Do not cite 171/1 anywhere. See RS-0.12.
  **Firmware-side mechanisms (2026-07-25 analysis,
  [`../AI NOTES/2026-07-25_Method_G_Firmware_Analysis_Claude_v1_0.md`](../AI%20NOTES/2026-07-25_Method_G_Firmware_Analysis_Claude_v1_0.md) §3):**
  the L072 cannot deadlock while its UARTs clock, but TX-begin can stall its
  main loop ≤25 ms/attempt (PLL spin + CAD poll) and every URC is a blocking
  dual-lane busy-wait (~3 ms/lane for a max RX_FRAME_URC); during stalls,
  inbound bytes silently overflow the 512 B ring and corrupt subsequent host
  frames. Freeze signature to look for host-side: CRC-failed/garbage frames
  arriving immediately after load bursts. Host code remains prime suspect.
- [ ] **RS-1.3 Encoder confirmation loop end-to-end** — pill press → base
  0xFB ENCODE_MODE over LoRa → tractor `camera_service` applies + acks →
  ack rides back over the air → web pill shows pin→actual (amber on
  mismatch). Verified in parts; never as one loop with a real camera_service.
- [x] **RS-1.4 AutoRadioPolicy live validation** — set profile selector to
  Auto, attenuate/detune to force timeouts, watch it degrade DTS→FHSS and
  promote back after the 60 s health dwell. Policy is unit-tested
  (`test_web_ui_radio_profile.py`); zero air evidence yet.
  **2026-09-15 DONE (leg V, PR #127): with the RS-12.16 inputs the policy
  pinned FHSS 13 s after the tractor's frame source went silent and promoted
  back exactly 60 s after frames resumed. Evidence
  bench-evidence/RS_1_4_auto_policy_2026-09-15/RESULTS.md. Findings ->
  RS-12.18 (fixed), RS-12.19, RS-12.20.**
- [ ] **RS-1.5 Ack-driven command convergence (added 2026-07-26, from the
  run C→I delivery investigation)** — fire-and-forget command copies can
  never be reliable at saturation: the tractor's armed window is ~44 ms
  per ~230 ms train, and the base's send timing references daemon
  *processing* time, which lags air-arrival by a variable 0–150 ms —
  measured per-attempt delivery ~25 % (Run H: 21/26 copies never decoded,
  `RADIO_CRC_ERR=0`, i.e. window misses, not collisions). **The robust
  pattern already exists in-repo:** the profile switch's Phase-A loop
  re-sends every ~1.5 s until the tractor's ACK arrives. Generalize it:
  REQ_KEYFRAME retries each train-completion until a keyframe frame
  actually arrives (the keyframe IS the ack — observable); ENCODE_MODE
  retries until `CMD_OP_ENCODE_MODE_ACK` (opcode exists). Converges in
  ~2–4 windows (≈0.5–1 s) regardless of per-attempt odds, and
  self-terminates. Replaces the ×2-copies heuristic entirely.
  **IMPLEMENTED + AIR-VALIDATED 2026-07-26 (run K,
  `radio_monitor_20260726_092403_a50618bb`):** `_pending_cmds` registry,
  one retry per aligned window, deadline/attempt caps, convergence
  receipts. Eleven keyframe requests converged in **0.1–3.7 s each**;
  reassembler timeouts dropped to 5 (best of the whole arc); goodput
  unchanged (1755 B/s); **20/20 command copies delivered this run**.
  Two notes: (a) this synth workload emits a keyframe every 10th frame,
  so requests often converge off the natural cadence ("0 attempts") —
  request-delivery-driven convergence needs a keyframeless workload to
  exercise fully (K1's world, where it matters most); (b) `cmd 0x63 GAVE
  UP after 20 attempts` is the machinery catching a REAL bench topology
  gap loudly: no camera_service listens on the bench_mqtt broker, so
  ENCODE_MODE can never ack on this harness — previously this failed
  silently. Wire camera_service into the bench feed or accept the
  give-up as expected bench behavior.

### RS-2 — Re-baseline under LoRa-only control plane

- [ ] **RS-2.1 Re-measure FHSS + DTS throughput with the control plane ON**
  — all published numbers (699 B/s FHSS, 1755 B/s DTS) predate the 0xFB
  uplink: command volleys, acks, and keyframe requests now consume airtime
  and the tractor pays RXCONT re-arm time per fragment. Re-run the
  saturation benchmarks (profile 1 + profile 2, v3, 12 fps) and update the
  profile-ladder table in the roadmap doc.
  **DTS half DONE 2026-07-25: ~1640 B/s with the live control plane**
  (vs 1755 published; −6.5 % = the control plane's cost, as predicted).
  Saturated, deterministic, zero TX/RX errors — evidence
  [`bench-evidence/RS_throughput_rebaseline_2026-07-25/`](bench-evidence/RS_throughput_rebaseline_2026-07-25/).
  **FHSS half DONE 2026-07-26 (runs M/N): ~785 B/s batched with the live
  control plane** (vs 699 published; +12 %) — and the A/B control proved
  batching strongly POSITIVE at FHSS (unbatched: 617 B/s, 55 frames
  delivered vs batched 123). Ladder update: p1 785 · p2 1827 (Run L).
  **Headline discovery: ~50 % per-fragment loss at FHSS** (both runs) —
  see RS-4.14; the follower, not the host stack, is the FHSS bottleneck.
- [ ] **RS-4.14 FHSS slot-follower fragment loss ~50 % — found 2026-07-26
  (runs M/N)** — at profile 1 saturation only ~2.7 fragments/s arrive
  against ~5 offered slots/s, consistently across batched and unbatched
  runs; reassembler evictions (78–180/run) and command starvation (11
  GAVE UP unbatched) are downstream symptoms of the same loss. The slot
  follower is missing roughly every other slot — suspects: boundary
  retune timing (RS-3.2's unmeasured 12 ms head-start assumption), the
  follower's skip-under-tx-busy path, LOCK wobble (RS-4.3's HSI16 drift
  premise), per-slot deafness during the base's own hop retune. Dwarfs
  all host-side FHSS optimization and likely underlies the old 699 B/s
  baseline. Diagnose with per-slot RX counters (RS-4.5/4.6 machinery:
  scan/retune counters + RFCO freq visibility) BEFORE further FHSS
  throughput work. Prerequisite for the FHSS half of RS-9.8.
  **Run P (2026-07-26, `radio_monitor_20260726_125943`): first
  discriminator attempt CONTAMINATED — and the contamination is its own
  finding.** With the daemon's keyframe poke suppressed, 129 command
  copies still went on air: **109 were REQ_KEYFRAME published by the
  22-commit-stale `web_ui` container's own I-frame recovery logic** —
  an unaccounted control-plane actor injecting commands from outside
  the strict-path system into every run (feeds the RS-9 single-ownership
  case and RS-5.1 deployment drift). Delivery moved only marginally
  (140 frames / 67 evictions vs 123/78), consistent with commands still
  flowing. Gate moved to the subscription choke point; the clean
  commands-quiet run is the next data point.
  **ROOT CAUSE FOUND 2026-07-26 (run Q, `radio_monitor_20260726_130412`):
  the loss is control-plane SELF-INTERFERENCE, not the follower.** With
  commands quiet: evictions **78 → 3**, delivered frames **123 → 174**,
  train survival ~61 % → **~97 %**. Mechanism: each command TX deafens
  the half-duplex base ~33 ms → a mistimed one costs a whole slot's
  fragment → eviction → keyframe request → another TX — a self-
  sustaining storm, with the stale web_ui's unthrottled recovery
  requests as the accelerant (109 in 2 min, bypassing all rate limits).
  Residual genuine RF/follower loss ≈ **2–3 %** — the follower timing
  suspects (head-start/guard/LOCK wobble) are all DOWNGRADED; RS-3.2's
  scope session is no longer urgent. **Fixes:** (1) redeploy web_ui
  (RS-5.1) — kills the rogue requester; (2) verify next session that
  with requests re-enabled and web_ui current, the storm does not
  re-ignite from the now-low baseline loss (the loop needs high initial
  loss to start); (3) longer term, FHSS command TX should prefer the
  tractor's inter-train gap exactly as the DTS pump does — nothing is
  inbound then, so the base's TX deafness is free.
  **RE-IGNITION TEST 2026-07-26 (run S, `radio_monitor_20260726_133647`,
  web_ui CURRENT): the storm RE-IGNITED — 115 requests, evictions 76,
  delivery 115 frames.** The redeploy was necessary hygiene, not the fix.
  **Refined model: the loop's gain is >1 at FHSS saturation structurally**
  — every slot carries a fragment, so every command TX costs one; even
  run Q's 3 natural evictions/2 min are enough spark. At DTS the gain is
  <1 (aligned windows, deafness brief vs fragment rate) — runs K/L/O ran
  healthy with requests on. **Structural fixes, in preference order:**
  (a) **RS-4.1 parity fragments — PROMOTED to the FHSS fix**: absorb the
  2–3 % baseline loss instead of requesting keyframes, starving the loop
  of its spark; (b) a reserved reverse-slot in the hop schedule (true
  TDMA — every Nth slot the tractor holds, giving commands a free
  window; ties to the RS-6 uplink-budget design); (c) suppress self-heal
  requests at FHSS saturation and accept stale-canvas + periodic
  keyframes (RS-6.5's cadence) until (a) or (b) lands.
- [ ] **RS-2.2 DTS BW500 soak** — 30-minute saturation soak at profile 2:
  watch reassembler timeouts, QUEUE_FULL, UART overruns, thermal drift, and
  the RS-1.2 freeze signature. Latency histogram (P-frame age TX→publish)
  while at it. (Roadmap §2.1.)
  **DONE 2026-07-26 (run W): goodput 1873→1846 B/s over 30 min (−1.5 %,
  ~noise), util pinned 77 %, 16,501 fragments / 0 TX failures, timeouts
  linear (~10/min), no QUEUE_FULL, no freeze, 8,469 frames delivered.**
  Only the latency histogram remains (needs per-frame TX→publish
  timestamping — small instrumentation).
- [ ] **RS-2.3 Explain the 25 % idle budget at DTS saturation** — instrument
  inter-TX gap via RFCO timestamps to split fragment-underfill vs UART
  turnaround loss *before* buying either fix.
  **Verified 2026-07-25 — a third cause outranks both candidates, and it is
  structural.** `PIPELINE_DEPTH = 2` ([`image_tx_daemon.py:159`](firmware/tractor_x8/image_tx_daemon.py))
  is not a tuning choice: it is matched to the L072's **single-slot** TX
  mailbox — `static sx1276_tx_request_t s_tx_pending;` + `s_tx_pending_valid`
  ([`host_cmd.c:21`](firmware/murata_l072/host/host_cmd.c)) — i.e. one frame
  transmitting + one queued, and nothing more. Raising the host-side depth
  alone cannot help: the extra request is refused at the
  `if (s_tx_pending_valid)` branch ([`host_cmd.c:474`](firmware/murata_l072/host/host_cmd.c)).
  The roadmap already reached the same place from the other direction
  ("v3 keeps only 2 frames in flight; small tail", roadmap §2 line 56).
  **So the instrumentation should first test the in-flight ceiling, and the
  real fix is a small TX ring in firmware — this is the most direct lever on
  sustained broadcast throughput available anywhere in RS-1..RS-8.**
  Size the ring against RS-1.2 first: a deeper mailbox increases exactly the
  bidirectional UART pressure suspected in the base RX-worker freeze.
  **2026-07-25 firmware analysis — the idle has FIVE stacked contributors, not
  one** ([analysis doc](../AI%20NOTES/2026-07-25_Method_G_Firmware_Analysis_Claude_v1_0.md) §4):
  (1) depth-2 pipeline refill latency (single parked slot verified);
  (2) **SPI at ~250 kHz per-byte busy-wait — ~8 ms per 255 B FIFO load**
  (`sx1276.c:231`), ~9 % of a DTS fragment cycle by itself → RS-3.6;
  (3) blocking dual-lane URC emission, 3–6 ms per URC → RS-3.7; (4) FHSS
  27 ms/slot fixed overhead (13.5 %) → RS-3.2; (5) LBT stalls ≤25 ms.
  Bonus: `HOST_TXQ_DEPTH 8` + `HOST_TXQ_P0_RESERVED 1` are already defined
  and RAM-budgeted (`config.h:50`) — the ring was planned and never built.
  Refactor traps: keep the payload memcpy at PARK time (the 2026-07-24
  uninitialized-stack bug, `host_cmd.c:454`), and **cap ring depth by P0
  latency**: with max-fill fragments a FIFO ring of depth N makes a command
  wait ~N×89 ms (DTS) / ~N×170 ms (FHSS) — depth ≥4 at FHSS breaches the
  500 ms P0 budget (RS-9.7). Keep the deep priority queue host-side and the
  firmware ring ≤2–3, or add priority-insert/cancel for parked slots.
  **Status 2026-07-25: ring IMPLEMENTED in the working tree** — depth 4
  (`HOST_TXQ_DEPTH` 8→4 with the latency math in config.h), FIFO-ordering
  guard (a fresh request parks behind queued entries even when the radio is
  momentarily free), drain-through on begin-refusal, by-value entries so
  memcpy-at-park holds structurally, ring reset in `host_cmd_init`. Built
  clean (22,504 B) + full SIL suite green. **FLASHED + VERIFIED on BOTH
  boards 2026-07-25** (Stage 1 quant 3/3 PASS each, Method G probe VERDICT
  PASS, `REG 0x42 = 0x12`, `rx_ring_ovf=0`, `host_parse_err=0` — evidence
  [`bench-evidence/RS_firmware_patch_flash_2026-07-25/`](bench-evidence/RS_firmware_patch_flash_2026-07-25/)).
  **Still pending: raise host `PIPELINE_DEPTH` 2→4 (DTS) / ≤3 (FHSS) + the
  RS-2.1 re-baseline — blocked on RS-5.9 (harness MQTT path).**
  Wire-compatible: QUEUE_FULL just arrives 3 parks later.
  **MEASURED 2026-07-25 (same session) — clean negative at DTS: depth 4 vs
  depth 2 = 1639 vs 1640 B/s, util 69–70 % both.** Host-refill latency is
  NOT the DTS bottleneck. **Correction (same day): LBT is eliminated too —
  BOTH daemons CFG-disable it at startup** (`image_tx_daemon._open_link`
  and `image_rx_daemon` both send `CFG_SET(LBT_ENABLE=0)`; verified in the
  A2/B logs), so the measurements already ran LBT-free and an LBT-off A/B
  is moot. With SPI and URC also fixed pre-measurement, **four of five
  original candidates are gone**; the ~30 % idle now narrows to:
  **the RXCONT disarm→retune→TX→re-arm cycle around every fragment, PLL
  settle + mode transitions, and daemon-side pacing/UART turnaround.**
  Forensics landed same session: `image_rx_daemon` now logs per-fragment
  inter-arrival deltas from the firmware RX timestamp (`air_gap:` stats
  line) — median Δt minus median-fragment ToA = the dead time, split per
  run. The ring stays (capacity for command coexistence + FHSS may use
  it; the slot clock interacts differently).
  Evidence: [`bench-evidence/RS_throughput_rebaseline_2026-07-25/`](bench-evidence/RS_throughput_rebaseline_2026-07-25/).

### RS-3 — Throughput levers (roadmap §2)

- [ ] **RS-3.1 Fragment batching to 247 B bodies** — pack multiple small
  tile-delta frames into one fragment train up to the body ceiling
  (length-prefixed concat in `image_tx_daemon` + reassembler passthrough).
  Projected +20–35 % FHSS, +10–15 % DTS. Re-tune reassembler timeout and
  sweep/NACK cadence together with this (loss granularity grows).
  **IMPLEMENTED + AIR-TESTED 2026-07-25 (runs E/F/G) — engaged and
  air-efficient but net-NEUTRAL on delivered goodput so far.**
  `FRAME_BATCH_MAGIC 0xB5` container in `frame_format.py` (SIL round-trip
  through fragmentation + reassembly green), carry-slot batching in
  `image_tx_daemon._batch_more` (never reorders), split at the
  reassembler's completion seam. Run F: pairs formed cleanly, air cycle
  shrank 130.5→104.9 ms — but the +16 % offered was eaten by loss
  (timeouts 16→25; suspected: the inherent 14 B runt third-fragment of a
  ~498 B pair + base-command/train half-duplex collisions). **To convert
  the win: runt-aware batch sizing (fill whole 243 B bodies) + collision
  avoidance; keep harness-opt-in (`-TxBatch`) until then.** Two Run-E
  traps recorded for posterity: size the budget off REAL frame sizes
  (480 silently rejected every 498 B pair), and log engagement so a
  silent no-op can't masquerade as a null result.
  **Run L (2026-07-26, `radio_monitor_20260726_123122_8688ebe5`):
  runt-aware efficiency guard + budget 760 → TRIPLES (742–744 B trains);
  goodput 1803–1827 B/s (+4 % over pairs; arc cumulative 1640→1827,
  +11 %); best delivered-frames of the arc (744), timeouts 10.**
  Diminishing returns confirmed: per-train host overhead scales with
  train size (3× MQTT dequeue + pack + 4× TX_DONE handling), so deeper
  batching alone cannot close the remaining ~24 % idle → RS-3.10.
- [ ] **RS-3.10 Cross-train prepare-ahead (added 2026-07-26, from Run L)**
  — the TX daemon performs its ~44 ms+ of per-train host work (MQTT
  dequeue, batch pack, frame build) AFTER the previous train's last
  TX_DONE, serialized with airtime; v3 pipelines fragments WITHIN a train
  but nothing pipelines ACROSS trains. Preparing train N+1 while train N
  is on air (~275 ms of free CPU time) and submitting its first fragment
  immediately on the final TX_DONE would hide the host turnaround
  entirely: predicted util 76 → ~90 %+, goodput toward ~2.1–2.3 KB/s.
  Interaction to preserve: the inter-train gap IS the command-listening
  window (RS-1.5 pump aims at it) — prepare-ahead must keep a deliberate
  minimum gap (e.g. 40 ms) rather than closing it to zero, or command
  delivery regresses to mid-train-only. The gap becomes a DESIGNED
  reverse-slot rather than an accident of Python overhead — which is
  also the cleaner architecture.
  **IMPLEMENTED + MEASURED 2026-07-26 (run O,
  `radio_monitor_20260726_125048`): null on goodput BY CONSTRUCTION,
  real on architecture.** `_prep_next_train()` builds train N+1 inside
  the pipelined wait loop; the inter-train gap is now
  `LIFETRAC_TRAIN_GAP_MS` (default 40) spent inside `_drain_rx_frames` —
  actively listening. Goodput 1710–1761 B/s ≈ Run L because the 40 ms
  designed gap ≈ the 44 ms accidental one it replaced; the predicted
  throughput now lives in the knob (40→15 ms ≈ +7–8 %, narrower command
  window — a policy trade, cleanly exposed for the first time). Command
  convergence unchanged (11/1, sub-second); timeouts 6 (arc best). The
  reverse-slot is the link's first deliberate TX/RX scheduling element;
  gap-tuning A/B queued for the next session alongside RS-4.14.
- [ ] **RS-3.2 Slot overhead trim (FHSS)** — measure the RX boundary-retune
  latency with a scope/cycle counter, then shrink the 12 ms TX head-start
  and 15 ms guard (13.5 % of every 200 ms slot) to measured+margin.
  Do NOT raise `SLOT_MS` — 200 ms is load-bearing for the FCC per-channel
  dwell math.
- [x] **RS-3.3 Real-camera benchmark — DONE 2026-07-30, encode-to-fit VERIFIED
  ON AIR.** 240 s run, real USB UVC camera through camera_service's encode-to-fit
  packer, over LoRa to the base: 492 frames encoded (491 ok, 0 dropped), 556
  fragments, 472 complete frames delivered, rx_decode_err=0. Keyframes measured
  2381/2389/2426/2430 B against a logged `byte_budget=2436 B/frame` — every one
  under budget, the largest within 6 B. That is the packer filling the transport
  quantum without exceeding it, on real camera data.
  Requires `LIFETRAC_USE_LORA_BRIDGE=1`: it skips the M7 IpcWriter (which
  otherwise opens /dev/ttymxc3 that image_tx_daemon owns), creates the MQTT
  client without which frames are silently discarded, and turns deshake off
  (the i.MX8 cannot produce one frame through deshake in 30 s). Harness now
  has `-TxFeed camera`. Evidence:
  [`bench-evidence/RS_3_3_real_camera_2026-07-30/RESULTS.md`](bench-evidence/RS_3_3_real_camera_2026-07-30/RESULTS.md).
  Original item follows.

- [x] **RS-3.3 (original) Real-camera benchmark rerun** — the synth workload underfills
  fragments (150–275 B frames); real keyframes chunk at max body size.
  Re-run the FHSS + DTS benchmarks fed by `camera_service.py` live before
  optimizing further.
- [ ] **RS-3.4 Make v3 the default pipeline** for profiles 1 and 2
  (measured better: 268 vs 175 published under FHSS; parity at p0) —
  config/default change + one confirmation run.
  **Verified 2026-07-25 — pure config flip, no code change.** The selector is
  the `LIFETRAC_TX_PIPELINE` env var, read once at
  [`image_tx_daemon.py:158`](firmware/tractor_x8/image_tx_daemon.py)
  (`"v2"` default) and passed through by the harness
  ([`run_live_radio_monitor.ps1:150`](firmware/x8_lora_bootloader_helper/run_live_radio_monitor.ps1)).
  **Scope note to prevent a misread:** `v2`/`v3` here select *TX scheduling*
  (serial send→TX_DONE→send vs depth-2 pipelined, dispatched at
  [`:681`](firmware/tractor_x8/image_tx_daemon.py)) and are applied *after*
  fragments are built. They are unrelated to `pack_image_fragments_v2`, which
  is the keyframe-**copies** packer. Two different "v2"s; changing this one
  does not touch parity (RS-4.1) or fragment layout. Consider renaming one of
  them while both are still only in config.
- [ ] **RS-3.5 Profile-0 400 B/s target disposition** — decide: declare the
  Phase-1 single-channel target superseded by DTS (recommended), or chase
  it via `LIFETRAC_FRAG_AIR_CAP_MS` 170→200 (486 B/s ceiling, 384 µs dwell
  margin — needs one RFCO sweep) + token-bucket pacing.
- [x] **RS-3.6 SPI prescaler 250 kHz → 2–4 MHz (added 2026-07-25;
  CLOSED — gate cleared 2026-07-25, see correction below)** —
  `spi1_transfer` busy-waits per byte at PCLK2/64 (~250 kHz), so every 255 B
  FIFO load steals **~8 ms of main-loop time per fragment** (`sx1276.c:231`);
  the SX1276 SPI is rated to 10 MHz. A /8 or /4 prescaler cuts the load to
  ~0.5–1 ms — ~7 ms back per fragment (~8 % of a DTS cycle) plus main-loop
  headroom that directly shortens RS-1.2-class stalls. One-line divisor
  change + bench regression (REG 0x42 readback, one TX/RX cycle, Stage 1
  quant).
  **Status 2026-07-25: implemented** — `SPI_CR1_BR_DIV64` → `DIV8` (2 MHz,
  5× margin to the SX1276's 10 MHz rating) in `sx1276_spi_init()`. Built +
  SIL green; pending the bench gate above.
  **Status 2026-08-17: FLASHED and field-soaked** — the DIV8 build is what
  both boards have run through the entire RS-11.5→RS-12 campaign
  (thousands of TX/RX cycles, tx_fifo_rb_bad=0 throughout).
  **CORRECTION 2026-08-23 (review catch, PR #109): the formal gate was
  already CLEARED on flash day** —
  `RS_firmware_patch_flash_2026-07-25/NOTES.md` records REG 0x42 = 0x12
  on both boards, Stage 1 3/3 PASS, Method G PASS, with RS-3.6
  explicitly under "Gates cleared". The 08-17 "only the formal gate
  transcript remains" line requeued done work; nothing remains for the
  flash session on RS-3.6.
- [ ] **RS-3.7 URC emission cost (added 2026-07-25)** — every URC busy-waits
  BOTH UART lanes (LPUART1 + USART1 mirror) synchronously with no timeout
  (`host_uart.c:564`); a max RX_FRAME_URC costs ~3 ms/lane at 921600, paid
  per received fragment on the RX side. Cheap now: CFG-gate the USART1
  mirror off in production (halves the cost) and compile out `RADIO_IRQ_URC`
  debug emission (`host_cmd.c:841`, ~16 wire B per radio-event batch). Right
  later: IRQ-driven UART TX ring so URC emission never blocks the main loop
  — which also removes one of the three RS-4.10 wedge modes.
  **Status 2026-07-25: both quick wins implemented** — USART1 TX mirror
  compile-gated OFF (`HOST_UART_TX_MIRROR_USART1`, re-enable via make
  CFLAGS) and `HOST_EMIT_RADIO_IRQ_DEBUG_URC` default 0. RX on both lanes
  unchanged. The IRQ-driven TX ring remains open.
- [ ] **RS-3.8 SF6 implicit-header mode for DTS profile 2 (added 2026-07-25)**
  — SF6@BW500 carries ~75 % more raw bitrate than SF7 at ~2.5 dB sensitivity
  cost, but requires implicit headers + fixed-length frames. Both constraints
  fit the image lane: max-fill fragments are constant-size anyway (RS-9.7),
  and DTS is fixed-channel so nothing needs the explicit header for slot
  anchoring. **FHSS profile 1 keeps SF7/explicit** — the RX follower anchors
  on decoded headers. Needs both-ends profile plumbing, a fixed-length
  reassembler mode, and a range/PER bench pass before adoption. Adjunct
  micro-win: DTS preamble 8 → 6 symbols (~0.5 ms/frame).
- [ ] **RS-3.9 Amortized / passive LBT for the field politeness policy
  (operator question 2026-07-25: "can LBT look for sustained broadcasts
  less often instead of brief checks frequently?" — yes).** Today both
  daemons simply CFG LBT off (bench posture; §15.247 does not require LBT,
  so any policy is compliant). When a field politeness posture is wanted,
  do NOT return to per-TX CAD (~6 ms/fragment ≈ 10 % airtime); design
  tiers: **(a) cached assessment** — one CAD+RSSI sweep per channel per
  T seconds grants TX for the window; **(b) passive assessment (best fit
  here)** — the tractor already sits in RXCONT between fragments, which IS
  listening: harvest it (no preamble decoded + RSSI at noise floor over
  the last T ms of armed time ⇒ channel clear, zero dedicated airtime
  spent). Continuous observation also *better* matches the stated goal —
  a 1 ms CAD can only catch a preamble mid-flight, while passive
  integration over seconds catches both LoRa activity and sustained
  non-LoRa carriers; **(c) per-class split** — P0/command TX keeps a real
  (brief) assessment, P3 bulk rides the cached/passive verdict. Firmware
  hooks: `sx1276_lbt_check` entry point, RXCONT residency already tracked
  by the scan/retune counters, `RegRssiValue` readable from the main loop.
  Gate on the field-deployment politeness decision (record in DECISIONS.md
  with RS-7's compliance items).

### RS-4 — Reliability & firmware hardening

- [ ] **RS-4.1 Parity fragments (0xFC) on keyframes** — `add_parity_fragments`
  exists, is tested, and is wired but default-off (`LIFETRAC_PARITY_GROUP=0`).
  **DESK REPLAY 2026-08-16 — if this is enabled, use GROUP=13, not 4 or 8**
  (`bench-evidence/RS_11_6_temporal_2026-08-16/PARITY_REPLAY.md`, tool
  `tools/interferer_replay.py`, which drives the real TX/RX code). Replaying
  the RS-11.6 measured loss process: parity buys **+14.7 pts of frame
  delivery (67.6% → 82.4%) at +8% airtime with G=13**, and G=4/G=8 buy the
  same within noise while costing +31%/+15%. Two mechanisms: a burst takes
  2+ fragments in the SAME group whatever the group size, and every extra
  parity fragment is itself exposed (G=4 pushes trains-with-loss 32.5% →
  39.9%, G=13 only to 34.0%). **The loss model is what decides this** — an
  IID model inverts the ranking and would have specified G=4 for 4× the
  airtime; real loss CLUSTERS (RS-11.4's 23–34% affected trains vs IID's
  55%), and the calibrated model reproduces 32.5%. Parity is well matched to
  the INTERFERER half of the loss (periodic hits arrive alone — no aliasing
  against the train cadence, 7.085/1.85 = 3.83) and poorly matched to the
  clustered bulk half. **CORRECTION per PR #99 review: an earlier revision
  claimed "delivery reaches 98% if the interferer were the only source" —
  RETRACTED, it was an artifact of a sim bug that silently under-delivered
  loss at high interferer shares.** The corrected finding is stronger in a
  different way: the 7.085 s tick supply (~61–65/run) can carry at most
  ~30% of the measured loss volume, so **even removing the emitter entirely
  cannot cut the bench floor below roughly 4%** — the clustered bulk
  process owns the rest. **Recommendation: do not build yet** — this is a return on
  *tolerating* the emitter, and the idle capture that might remove it is one
  300 s leg away. Also recorded there: CR 4/8 costs **+57% airtime, not the
  ~37% this file has been quoting** (99.9 → 156.7 ms, SF7/BW500/255 B), and
  the 700 ms budget is hydraulic-control latency, NOT image-frame latency (a
  13-fragment train is already 1521 ms) — these mitigations spend airtime,
  so their cost lands on control margin.
  Enable for keyframes on the bench, measure timeout reduction vs airtime
  cost (75 timeouts/120 s under FHSS pre-fix is the baseline to beat).
  **First air test 2026-07-26 (run T, `radio_monitor_20260726_135348`,
  FHSS + batching + parity_group=4 + requests ON): NEGATIVE WITH
  CONFOUNDS — worst FHSS numbers of the program** (54 frames delivered,
  62 evictions, 188 request copies = biggest storm yet, goodput 758 B/s).
  **Cannot conclude parity failed — the experiment was flawed twice:**
  (1) NO parity observability: neither stats line reports emissions or
  reconstructions, so "0 reconstructs in the log" means zero instrument,
  not zero function; (2) wrong sequencing — parity's +25 % airtime was
  tested straight into storm conditions instead of against the quiet
  2–3 % baseline first. **Required order next session: (i) add parity
  emit/reconstruct counters to both stats lines; (ii) parity +
  `-KfRequestDisable 1` vs run Q (pure parity vs quiet baseline);
  (iii) only then requests-on.** Also check the last-fragment
  reconstruction exemption (reassemble.py) against batched trains — the
  runt tail may null parity for exactly the losses that matter; consider
  ordering parity before the runt or padding the final fragment.
  Harness knob landed: `-ParityGroup` (0 = off).
  **Run U 2026-07-26 (`radio_monitor_20260726_154833`, instrumented,
  quiet baseline): emission PROVEN (`parity_tx=104`), reconstruction
  UNOBSERVED (`parity_recon=0`), delivery statistically unchanged
  (191 frames / 2 evictions vs Q's 174 / 3 — within variance).**
  Verdict: quiet FHSS is already nearly lossless (~1–3 %), so 2-min runs
  cannot show parity's value or exercise its reconstruction on air; and
  the storm (parity's motivating case) has a deafness-driven cost
  structure parity does not address. **RS-4.1's remaining questions
  need the RS-9.8 30-min soak with injected loss** (exercise
  reconstruction statistically + check the last-fragment exemption
  against batched-train runts). Storm mitigation moves to RS-4.14's
  candidates (b)/(c): reverse-slot TDMA or self-heal suppression at
  FHSS saturation.
  **RECONSTRUCTION PROVEN ON AIR 2026-07-26 (run W, 30-min DTS soak):
  `parity_recon=95`** — 95 trains saved vs 297 evictions that still
  occurred ≈ **24 % of would-be losses recovered** at ~24 % airtime cost
  (3,979 parity frags / 16,501 total). The unrecovered 76 % is the
  last-fragment exemption + parity-frag-loss + double-loss — the
  exemption analysis (pad or reorder the final fragment) is now the
  highest-value parity improvement, potentially doubling the save rate.
  **Verified 2026-07-25 — parity and keyframe-copies are mutually exclusive,
  and the switch between them is automatic and loss-triggered.** When
  `is_key and copies > 1` the packer returns at
  [`image_tx_daemon.py:637`](firmware/tractor_x8/image_tx_daemon.py), before
  `add_parity_fragments` is ever reached (deliberate — the copies path carries
  its own redundancy). `LIFETRAC_KEYFRAME_COPIES` defaults to `1`, **but
  auto-escalates to 2 whenever `recent_frag_loss_rate() > 0.005`**
  ([`:632`](firmware/tractor_x8/image_tx_daemon.py)). Net effect: parity runs
  on a clean link and **silently disables itself exactly when loss makes it
  valuable** — a quiet bench would show "parity works", the degraded field case
  would fall back to copies with no log line saying so. Before benching,
  either pin `LIFETRAC_KEYFRAME_COPIES=1` for the run or log which redundancy
  strategy each keyframe actually used, or the result is uninterpretable.
- [ ] **RS-4.1a Re-aim parity at tile-delta fragments, not keyframes** —
  RS-4.1's whole premise is keyframe protection, and the program direction is
  **keyframe-free operation** (RS-6, and the 2026-07-25 scope note that
  keyframes should not be *required*). If K1 lands, parity-on-keyframes
  protects a frame class that is being designed out. Decide whether parity is
  better spent on P-frame/tile-delta fragment groups — where loss currently
  produces stale tiles the operator sees — and re-scope or close RS-4.1
  accordingly. Cheap to decide, and it changes whether RS-4.1 deserves bench
  time at all.
- [ ] **RS-4.2 Reassembler timeout derived from live PHY** — `max(3 s,
  3 × expected_gap)` using the active profile's ToA instead of the fixed
  1500 ms default (spurious evictions under FHSS slot cadence).
  **Verified 2026-07-25 — the knob already exists; only the derivation is
  missing.** `--reassembler-timeout-ms` is a CLI arg with an env-var default
  ([`image_rx_daemon.py:929`](base_station/image_rx_daemon.py)) feeding
  `FragmentReassembler(timeout_ms=…)`, so this is a computed default, not new
  plumbing. **Regression trap:** there is a *second* reassembler —
  `TelemetryReassembler(timeout_ms=1500)` is **hardcoded** at
  [`lora_bridge.py:231`](base_station/lora_bridge.py) with no CLI or env
  override. A fix applied only to the image path leaves telemetry on the fixed
  1500 ms and will read as a partial regression under FHSS cadence. Change both.
- [ ] **RS-4.3 LOCK_LOSS coasting under valid slot clock** — with the
  boundary follower, lock-loss demotion is the only remaining full-rescan
  path; consider raising `LOCK_LOSS_MS` 2000→4000–6000 when
  `sx1276_fhss_clock_valid()` (grid coasts on TCXO at ~0.12 ms/min drift).
  **Premise correction (2026-07-25 analysis):** the 0.12 ms/min figure
  assumes the ±2 ppm TCXO, but `platform_now_ms()` is SysTick clocked from
  **HSI16 (±1 % class)** — SYSCLK deliberately stays on HSI16 even when the
  TCXO locks (W1-9d). Recompute the coasting budget from the real timebase
  before raising `LOCK_LOSS_MS`; demotion also currently hard-resets the
  slot clock (`sx1276_rx.c:721`), which coasting must not.
- [ ] **RS-4.4 TX idle beacon** — after a multi-minute host pause the RX
  follower starves (no headers to re-anchor). Lightweight header-only
  beacon ~1/s when the TX queue is idle (~7 ms/s airtime).
  **Verified 2026-07-25:** plumbing already half-exists —
  `LORA_FW_BEACON_ENABLE=1` (config.h:40) and CFG keys 0x09/0x0A are stored
  but consumed by nothing, and the RX side already anchors its clock on 8 B
  header-only frames. TX-side-only work: a cadence check beside the mailbox
  drain in the main loop.
- [ ] **RS-4.5 Slot-follower golden-vector test** — `sx1276_rx_slot_follow`
  has no host-linked TU (clock TU covers arithmetic only): scripted
  sequence test for anchor → boundary follows → skip-under-tx-busy →
  reset-on-demotion.
- [ ] **RS-4.6 RFCO freq visibility under bench/DTS** — profile-0/2 RFCO
  zeroes `freq_hz`, which made run 23's off-channel synth invisible in
  logs. Add a bench-only FRF readback to the per-TX snapshot or a low-rate
  FRF-echo URC.
  **Verified 2026-07-25:** `freq_hz` is already latched per-TX and carried
  in RFCO_PERTX (0xC3) — bench/DTS deliberately zero it because profile
  activation never programs FRF (the host force-FRF workaround owns the
  carrier). Fix = populate from the host-pinned FRF or emit
  `sx1276_fhss_chantab_center_hz(idx)`; no new URC needed.
- [ ] **RS-4.7 Boot-count/uptime in VER_URC** — one cheap firmware field
  that makes NRST verification (RS-5.1) and "did it reboot?" forensics a
  single request.
  **Scope correction (2026-07-25):** `uptime_ms` already ships in FAULT_URC
  offset 20, and VER_URC byte 7 is an explicit reserved=0 with an
  additive-friendly layout — the uptime half is trivial. **A boot counter is
  not currently possible:** no RTC, no backup registers, and no flash write
  path exists (the 8 KB CFG region is declared, never written). Scope to
  uptime-only, or add a flash writer first.
- [ ] **RS-4.8 Daemon watchdogs** — tx/rx daemons have no supervision; a
  UART wedge or MQTT drop kills the pipeline silently. docker
  `--restart on-failure` + a health topic, or systemd-in-container.
  **Verified 2026-07-25 — the pattern already exists; adopt it rather than
  design one.** All four compose services (`mosquitto`, `lora_bridge`,
  `web_ui`, `audit_tail`) already carry `restart: unless-stopped` in
  [`docker-compose.yml`](docker-compose.yml). The image tx/rx daemons are the
  only unsupervised processes because they are **not compose services** — the
  harness starts them with bare `docker run -d --name tx_smoke/rx_smoke`
  ([`run_live_radio_monitor.ps1:150`](firmware/x8_lora_bootloader_helper/run_live_radio_monitor.ps1)).
  Promote them to compose entries with the same restart policy. **Caveat:** a
  restart policy will also mask the RS-1.2 freeze by bouncing the worker, so
  land the heartbeat counter first or the freeze becomes harder to catch, not
  easier — and keep the bench harness on the bare-`docker run` path so
  evidence runs still fail loudly.
- [ ] **RS-4.9 CAD-timeout latch wedges all LBT TX — VERIFIED BUG (2026-07-25),
  fix first** — the LBT timeout path (`sx1276_lbt.c:122-127`) returns ERROR
  without clearing `s_cad_active`, and `sx1276_cad.c` has no abort API (only
  a CAD_DONE poll clears the latch), so after ONE CAD timeout every
  `sx1276_cad_begin()` returns false and every LBT-enabled TX is refused —
  as indistinguishable ERR_PROTO FORBIDDEN — until reboot. With no watchdog
  (RS-4.10) the wedge is permanent. Fix: clear the latch on the timeout path
  or add `sx1276_cad_abort()`; add a SIL vector for timeout-then-begin.
  **Status 2026-07-25: FIXED in the working tree** — `sx1276_cad_abort()`
  added (clears latch + IRQ flags + standby, no-op when idle) and the LBT
  deadline path now calls it. Built + SIL green. The timeout-then-begin SIL
  vector is still to add (CAD touches SPI, needs the stub pattern).
- [ ] **RS-4.10 Start the watchdog — none exists (verified 2026-07-25)** —
  `IWDG_BOOT/RUN_WINDOW_MS` constants (config.h:88-89), CFG key 0x0D, and
  RESET_CAUSE_IWDG decode all exist, but the IWDG peripheral is never
  started. Combined with blocking dual-lane URC writes (RS-3.7) and RS-4.9,
  the firmware has three designed-in permanent-wedge modes and zero
  recovery. Start IWDG at the run window, kick once per main-loop pass,
  verify a deliberate wedge reboots with BOOT_URC reset_cause=IWDG.
- [ ] **RS-4.11 NVIC priorities silently all zero — VERIFIED BUG (2026-07-25)**
  — `nvic_enable_irq` writes `priority << 4` but Cortex-M0+ implements only
  bits [7:6] (`stm32l072_regs.h:239-241`), so both priorities in use (1 =
  host UART, 3 = radio DIO) decode to hardware 0: the intended
  UART-over-radio ordering has never existed. Fix the shift to `<< 6`; also
  make NVIC_IPR access word-wide (byte MMIO is out of ARMv6-M contract).
  Re-baseline UART error counters after — this may quietly improve RX
  integrity under radio load.
  **Status 2026-07-25: FIXED in the working tree** — 2-bit priority now
  lands at IPR[7:6] via a word-access read-modify-write; host UART (1)
  preempts radio DIO (3) for the first time in this firmware's life. Built +
  SIL green; counter re-baseline pending flash.
- [ ] **RS-4.12 Track raw-armed RXCONT in firmware (run-31 root cause, still
  open)** — `sx1276_tx_begin` keys post-TX re-arm off *tracked* state
  (`sx1276_tx.c:259`), so RXCONT armed via raw `REG_WRITE(RegOpMode)` parks
  the modem in STANDBY after TX — deaf. `faed3f02` fixed this host-side only
  (per-fragment `_ensure_rxcont`); every HostLink client inherits the
  workaround until the firmware either snoops opmode REG_WRITEs into
  tracked state or reads back RegOpMode in tx_begin. Closing this deletes a
  mandatory client-side trap from the RS-9.3 port.
  **PROMOTED 2026-07-25 (Run C forensics) — this is now the unified fix for
  BOTH program goals.** Measured at DTS saturation: ~54 ms dead air per
  fragment (38 % of the cycle) that is host-side `_ensure_rxcont`/turnaround
  overhead with the radio DEAF in STANDBY, and **0/22 command copies
  delivered at saturation with send-side TX_DONE-proven** (the host
  workaround's re-arm lives in the `queue.Empty` idle branch, which never
  runs at saturation — its "acceptable: retried ×2" assumption only holds
  below saturation). Firmware auto-re-arm on TX_DONE (+ disarm at next
  `tx_begin`) turns the dead time into genuine armed listening AND deletes
  two UART round trips per frame: **estimated ~+35–45 % throughput
  (~2.2–2.4 KB/s) and restored control-under-load, one firmware change.**
  Evidence: [`bench-evidence/RS_throughput_rebaseline_2026-07-25/`](bench-evidence/RS_throughput_rebaseline_2026-07-25/) Run C.
  **SHIPPED + AIR-VERIFIED 2026-07-25 (Run D, firmware 22,580 B):**
  `sx1276_modes_sync_external()` folds raw opmode writes into tracked state;
  the existing post-TX re-arm path now fires for raw-armed RXCONT. Measured:
  command delivery at saturation **0/11 → 2/12** (matches window-alignment
  physics: ~44 ms armed window / 130 ms cycle, ×2 copies ≈ 23 %/command);
  `dt_med` 141 → 130.5 ms; goodput 1640 → **1745–1790 B/s (util 74–76 %)**
  — at/above the pre-control-plane baseline WITH commands landing. The
  estimate's upper half didn't materialize because the 54 ms dead time was
  only ~10 ms register dance — the remaining **~44 ms is host-daemon
  per-frame overhead**, which RS-3.1 batching amortizes. **Follow-up queued:
  base should TX commands immediately on fragment-RX-complete** (it knows
  the tractor's window just opened) for near-deterministic delivery — the
  remaining gap between 23 % and ~100 % command delivery is scheduling, not
  radio. The RS-9.3 port checklist item "replicate `_ensure_rxcont`" can be
  downgraded to a no-op read on new firmware.
- [ ] **RS-4.13 Small-fix batch from the 2026-07-25 analysis** (one bench pass
  together): (a) QoS airtime unsigned underflow when the budget cap is
  lowered below booked usage mid-window (`sx1276_airtime.c:211`) — clamp;
  (b) `sx1276_reg_dump()` reads RegFifo 0x00 and pops a FIFO byte mid-RX/TX
  (`sx1276.c:497`) — skip 0x00; (c) reset-cause decode checks PINRSTF before
  PORRSTF (`platform.c:37`) so a true power-on reset reports as pin reset —
  reorder (feeds RS-5.1's gate); (d) LBT backoff refuses without re-sampling
  for up to 500 ms (`sx1276_lbt.c:97`, the run-33 mechanism) — re-sample on
  P0-class requests; (e) repair `tools/check_size_budget.py` (evaluates
  deleted `MM_BOOT_*` symbols, always exits nonzero) + the stale Makefile
  size banner.

### RS-5 — Harness & bench tooling

- [ ] **RS-5.1 Harness NRST + deploy verification** — the inter-run reset is fire-and-forget
  (`gpio163` pulse piped to `Out-Null`; tractor SWD reset backgrounded) and the file push is
  unverified (`adb push | Out-Null`). Failed-reset produced run 23's 120 s false negative; a stale
  push crash-looped both daemons for all of run 28. Add: post-reset VER + uptime/boot-count gate on
  both L072s, and board-side `md5sum` vs local compare after push — abort loudly on either mismatch.
  **2026-07-25:** the gate half-exists — BOOT_URC already carries `reset_cause` + `clock_source_id`
  after the 500 ms safe-mode boot window, which is exactly the post-reset assert wanted here. Caveat:
  reset-cause decode mis-orders PINRSTF/PORRSTF (RS-4.13c), so "external reset" vs "power-on" is only
  trustworthy after that lands. **2026-10-18 (legkit, no radio):** the tractor SWD reset is now
  judged at leg end from its openocd log (`TRACTOR_L072_RESET`, archived; BENCH_RUNBOOK, "A leg"),
  and the base gpio163 pulse output is captured and reported unverified. Still open: a post-reset
  VER/boot-count gate and a base reset that works (RS-5.2). The md5 check after each push is done offline (bench kit 2026-10-19, first leg to confirm): every `adb push` must print `N file(s) pushed` and exit 0, then each pushed file is md5-compared on the board with the PC copy; a failed push or an md5 mismatch stops the leg at `[DEPLOY]` before any daemon starts (a file md5sum does not report is a warning only; `deploy_md5.txt` in the archive; BENCH_RUNBOOK, "A leg").
- [ ] **RS-5.2 Deploy gpio — tractor gpio163 dead** — L072 reset on the tractor works only via the
  fragile OpenOCD/SWD path (7–10 s, occasionally hangs). Root-cause the GPIO (pinmux? blown pad?) or add
  a hardware NRST jumper on the carrier. Largest single bench-fragility item. **Base too (2026-10-18):**
  gpio163 has not reset the base L072 since 2026-08; the fault is between gpio163 and PF4 (openocd on
  PF4 works on both boards). Tractor first-leg misses: candidates (a)–(d) in BENCH_RUNBOOK, "L072 resets
  at leg start"; (c)'s signature was seen 2026-10-19 on A2c2 (not a first leg), so its launch fix did not wait: `bench_tools/ocd_reset.sh` (bench kit 2026-10-19; landed on every flown leg since, 2026-10-24 and 2026-10-25); R1 of 2026-10-25, the first leg after a flash reboot since the fix, landed too ([log](bench-evidence/bench_session_2026-10-25/legs/leg2c_r1_tractor_ocd_reset.log)): one case.
- [ ] **RS-5.3 Dev-loop smoke tier** — `-DurationS 30 -NoArchive` harness mode to cut the
  edit→verdict loop from ~9 min to ~4; keep 120 s+archive for evidence runs. **Verified 2026-07-25 —
  half of this already ships.** `-DurationS` is an existing parameter and **already defaults to 30**
  ([`run_live_radio_monitor.ps1:14`](firmware/x8_lora_bootloader_helper/run_live_radio_monitor.ps1)),
  threaded through the monitor loop and the summary record. Only `-NoArchive` is missing, so the
  remaining work is one switch guarding the archive step — materially smaller than the item implied.
- [ ] **RS-5.4 Harness robustness from runs 31–33** — rely on `MONITOR COMPLETE` in the log (parent PS
  can hang after the child exits; console shared with the publisher); never run host-side adb concurrent
  with the harness's polling (wedges adb + everything behind it); injectors run ON the base board (runs
  31–33: `docker exec` into `rx_smoke`), not on the host: since 2026-10-18 the harness starts them
  (`-InjectCmd`, `bench_tools/inject_watch.sh`, container `bench_inject`; the first_frame watch runs on the board).
- [ ] **RS-5.5 Bidirectional-load test mode** — harness knob that generates continuous
  keyframe-request + profile-flip traffic during a stream, so RS-1.2-class bugs surface on demand
  instead of by accident. **Partly covered (2026-10-18):** `-InjectCmd "dual_inject.py <s>"`
  gives on-demand two-opcode command load from the first frame; no profile-flip traffic yet.
- [ ] **RS-5.8 Stage 1 quant's camera "restore" steals the L072 UART on the
  tractor — found 2026-07-25** — `run_stage1_standard_quant_end_to_end.ps1`
  ends with "Restoring lifetrac-camera.service (post-quant)", which starts a
  **duplicate** camera stack (`tractor-camera` + `tractor-mosquitto`) beside
  the pre-existing `-v2` pair. `docker inspect` confirms `tractor-camera` maps
  **`/dev/ttymxc3`** while `tractor-camera-v2` does not — and it crash-loops
  (`camera_service.py:1096 _build_frame`), so it opens/closes the port
  repeatedly. **This made a perfectly good post-flash firmware look dead:**
  the Method G probe returned `FATAL: timeout waiting for 0x81`, `fuser`
  showed the port free between crashes, and a raw poke returned 6 garbled
  bytes. After `systemctl stop lifetrac-camera.service` the identical probe
  returned VERDICT: PASS. Fix: stop restoring it (the unit is systemd-
  `disabled` anyway), or gate the restore on the board actually owning a
  camera, or have it bring up the `-v2` stack rather than a duplicate.
  Evidence: [`bench-evidence/RS_firmware_patch_flash_2026-07-25/`](bench-evidence/RS_firmware_patch_flash_2026-07-25/).
- [ ] **RS-5.9 Harness MQTT path is dead now that tractor WiFi is off** —
  `run_live_radio_monitor.ps1:150` starts `tx_smoke` with
  `-e LIFETRAC_MQTT_HOST=$HostIp` (192.168.1.79), a LAN hop from tractor to
  bench PC. Tractor WiFi was disabled 2026-07-25 per MASTER_PLAN §8.13 and the
  tractor has no ethernet, so **the harness cannot run as written**. Re-point
  `tx_smoke` at the tractor-local broker (`image_tx_daemon`'s own default is
  `127.0.0.1`) — which is also the architecturally correct wiring, since the
  LAN-MQTT hop was itself a workaround for `adb reverse` being broken on this
  LmP build (ADB_TIPS §3.1). **Blocks RS-2.1 / RS-9.8 throughput runs.**
  **FIXED + VALIDATED 2026-07-25 (same session):** harness `-TxFeed local`
  mode — bench mosquitto on the tractor loopback (`bench_mqtt.conf`), synth
  publisher runs on-board in the `lifetrac-tractor-x8` image, `-TxFeed host`
  preserved as legacy. Three archived runs end-to-end, zero tractor LAN use.
  Shaken out en route: paho 1.x/2.x compat shim + `LIFETRAC_SYNTH_PREBUILD`
  replay mode in `publish_synthetic_frames.py` (the i.MX builds only
  ~3.3 fps — live-build synth silently de-saturates the measurement), and
  the base mosquitto's `127.0.0.1:1883` mapping restored (the stale
  deployed compose had lost it — RS-5.1-class drift, surfaced by
  rx_smoke's refused connect).
- [ ] **RS-5.6 Order-dependent SIL test — encode-mode cache** — found
  2026-07-25 while baselining. `tests/test_x8_encode_mode.py::
  EncodeCacheInvalidatesOnModeChangeTests::test_mode_flip_forces_full_re_encode`
  **passes in isolation (11/11) but fails in the full-suite run** — leaked
  module-level state between test modules, not a product defect. Suite
  baseline is otherwise **1008 passed / 1 failed / 2 skipped**. Fix the
  isolation (fixture-scope the encode cache) so the gate is trustworthy:
  this test guards encode-cache invalidation on mode change, which is exactly
  the path RS-1.3's encoder confirmation loop depends on, and an
  order-dependent red masks real breakage there.
- [x] **RS-5.7 RESOLVED 2026-08-16 — the shadowing package is renamed and
  the full suite runs with no exclusions.** The X8-side package is now
  `firmware/tractor_x8/x8_image_pipeline/` (the IP-W2-10 rename;
  base-side `base_station/image_pipeline/` is unchanged). All four dark
  modules collect and pass, and the order-dependent
  `test_mode_flip_forces_full_re_encode` passes in-suite: **pytest
  1158 passed, 0 failed, 0 excluded** (was 1110 with 4 ignores + 1
  deselect). CI's exclusion list is deleted; `run_tests.ps1`'s per-file
  isolation is no longer load-bearing (kept as a debugging aid). The
  harness merge-hack is retired too: `run_live_radio_monitor.ps1` used to
  merge both same-named packages into one on-device directory — they now
  coexist under distinct names, image_tx_daemon still importing base
  `image_pipeline.frame_format` and camera_service importing
  `x8_image_pipeline.*`. NOTE for the next bench session: the on-device
  trees under `/tmp/lifetrac_strict` and `/tmp/lifetrac_camera` are
  rebuilt by the harness at launch, but anything ELSE that was hand-pushed
  to import `image_pipeline.ipc_to_h747` (e.g. a manually started
  camera stack) must be re-pushed after this lands. Original item follows.
- [ ] **RS-5.7 (original) Test-env bootstrap for the SIL suite** — four modules cannot
  even collect from a clean checkout: `test_data_saving_measures.py`,
  `test_ipc_to_h747_roundtrip.py`, `test_link_adaptive_budget.py`,
  `test_x8_tile_encode_cache.py` fail on `No module named
  'image_pipeline.fragment'` / `'.tile_cache'`, because
  `base_station/image_pipeline/` shadows the different
  `firmware/tractor_x8/image_pipeline/` package of the same name; a fifth
  needs `LIFETRAC_FLEET_KEY_HEX` set. Add a `conftest.py` path fix (or rename
  one package) + a documented dev-key default so `pytest tests/` runs green
  without hand-set environment. Until then ~4 modules are silently unexercised.
  **2026-07-29 escalation — the CI gate for this suite has never worked, so
  none of the above was ever going to be caught.** `arduino-ci.yml` runs
  `python -m unittest discover -s tests` after `setup-python` but **never runs
  `pip install`** (grep for `pip install`/`requirements` in the workflow returns
  nothing). Latest branch run: `Ran 964 tests ... FAILED (errors=55)`, of which
  **49 are missing third-party imports** — `paho` ×25, `fastapi` ×19,
  `cryptography` ×3, `pytest` ×2 — 3 are the `image_pipeline` shadowing above,
  and **zero are assertion failures**. So "Base station protocol tests" has been
  red on every commit for reasons unrelated to any code change, which is exactly
  why the shadowing and the missing dev key persisted unnoticed.
  Consequences to fix together:
  - Add a dependency install step (and a `requirements-dev.txt` if none exists)
    so the job can actually fail *informatively*.
  - **Right now the only trustworthy CI gate in this repo is
    `L072 firmware static checks`** (`make check` + the two owner guards),
    which does pass — it needs no Python deps. Treat every other job's colour
    as unknown until this lands, and do not read a red badge as a regression.
  - A fifth victim of the same shadowing: `test_x8_encode_mode.py::
    EncodeCacheInvalidatesOnModeChangeTests::test_mode_flip_forces_full_re_encode`
    **passes in isolation and fails in-suite** (`No module named
    'image_pipeline.tile_cache'`), because whichever `sys.path` entry wins is
    decided by the 53 test files that mutate `sys.path`. It is an
    order-dependent failure, not a logic defect — do not "fix" the assertion.

- [x] **RS-5.8 CLOSED 2026-08-01 (branch `post-batch1-cleanup`).** Decision:
  under the unified layout the enforceable hazard is the app load image
  growing into the CFG region, so the budget is **[MM_APP_BASE, MM_CFG_BASE)
  = 184 KB** — `MM_APP_SIZE` (192 K nominal) is not the guard. The checker now
  evaluates exactly that (`app_size = MM_CFG_BASE - MM_APP_BASE`), and the
  Makefile banner was reconciled to the same wording ("APP = 184 KB (unified;
  boot merged, RS-5.8)"), one source of truth. Passes locally at 23,036 B
  load-image / 184 KB. This should turn the months-red "L072 cross-compile"
  CI job green for the first time. Original item follows.
- [ ] **RS-5.8 (original) The L072 flash size budget has never actually been enforced.**
  `tools/check_size_budget.py` (added `e599269b`, 2026-05-05) is run by the
  "L072 cross-compile" CI job after `arm-none-eabi-size`, and that job has been
  **red for months** — so the guard against overflowing the 192 KB part has
  been decorative. Two independent bugs:
  1. **FIXED 2026-07-29** — macro values carrying a trailing C comment reached
     `ast.parse()` verbatim: `#define MM_FLASH_SIZE (192 * 1024) /* 0x30000 */`
     (`include/memory_map.h:30`, unchanged since 2026-05-10) produced
     `SyntaxError: invalid syntax`. Now stripped by `strip_c_comments()`.
  2. **OPEN — schema drift.** The script evaluates `MM_BOOT_BASE` and
     `MM_BOOT_SIZE`, and **neither exists in `memory_map.h` any more**; the
     unified flash-layout remediation removed the separate BOOT region. Present
     today: `MM_FLASH_BASE/SIZE/END`, `MM_APP_BASE/SIZE`, `MM_CFG_BASE`,
     `MM_RAM_*`, `MM_STACK_SIZE`. Note `MM_APP_SIZE == MM_FLASH_SIZE` (192 KB)
     while the Makefile's own banner still prints "BOOT = 4 KB / APP = 180 KB /
     CFG = 8 KB", so the two disagree about the layout as well.
  This needs a decision, not a mechanical patch: what should the budget assert
  under a unified layout — app-vs-CFG-base headroom, or total-vs-flash? Pick it
  deliberately, then reconcile the Makefile banner to match so there is one
  source of truth. Until then treat firmware size as unguarded and check it by
  eye (`mingw32-make all` prints Total; it was 37890 → 38326 bytes on
  2026-07-29 with the ERP + FHSS-seed fixes).

- [x] **RS-5.10 Failing boot units on the bench boards — RETIRED 2026-10-12
  (operator decision).** Three units were enabled and failed at every boot
  that was captured (base: 10-04 and 10-10; tractor: 10-10):
  `lifetrac-base.service` (with its 1800 s drop-in) and
  `lifetrac-base-compose.service` on the base, and
  `lifetrac-tractor-compose.service` on the tractor. Each failed for an
  incidental reason, and that failure was the only thing keeping a radio
  daemon from starting at boot without a GO. So they were retired, not
  repaired: `disable` without `--now`, `reset-failed`, unit files moved to
  `/etc/lifetrac-retired/20261012T212515Z/`; then the dead video-test
  containers removed and the tractor's video-test compose file renamed. The
  first boot after it (2026-10-18) confirmed it on both boards (RS-5.19). Record:
  [`bench-evidence/board_state_2026-10-12_unit_retirement/README.md`](bench-evidence/board_state_2026-10-12_unit_retirement/README.md);
  rules: [BENCH_BOARDS.md](firmware/x8_lora_bootloader_helper/bench_tools/BENCH_BOARDS.md),
  "Retired boot units". Follow-ups RS-5.11 – RS-5.20; none needs a radio GO.
- [ ] **RS-5.11 Redesign the production base unit before it is installed
  anywhere** —
  [`base_station/systemd/lifetrac-base.service`](base_station/systemd/lifetrac-base.service)
  is not installable as written.
  - No build on the boot path:
    `docker compose -p design-controller up -d --no-build --remove-orphans`,
    a pinned prebuilt tag built once by `deploy_base.sh`, `pull_policy: never`,
    and at most one `build:` service (today three export
    `lifetrac-v25:latest`).
  - `-p design-controller` on ExecStop too (today a bare `docker compose down`).
  - A positive opt-in such as `ConditionPathExists=/etc/lifetrac/production`,
    so a bench board shows "skipped", not "failed".
  - Drop the 1800 s `TimeoutStartSec` drop-in.
  - **Blocked on** a Method-G base radio daemon replacing `lora_bridge` (KISS
    at 115200 baud, which the L072 firmware does not implement), and on
    deciding where E-stop / control TX lives.
- [ ] **RS-5.12 `docker-compose.yml:54` uses a single `$`** — so compose fills
  in `LIFETRAC_LORA_DEVICE` / `LIFETRAC_MQTT_HOST` from the host `.env` when it
  parses the file. The base's config resolved to
  `lora_bridge.py "/dev/ttymxc3" --mqtt ""`, while the device is mapped into
  the container as `/dev/ttyACM0`
  ([capture](bench-evidence/board_state_2026-10-12_unit_retirement/base/00_failure_journal_2026-10-11.txt),
  "compose images"). A real bug, but fix it (`$$`) **only together with
  RS-5.11's `lora_bridge` replacement**: today it is what keeps `lora_bridge`
  off the radio.
- [ ] **RS-5.13 Decide on the tractor's `lifetrac-camera.service`** — a fourth
  path that maps `/dev/ttymxc3` at boot. It reads "disabled", but a udev
  `SYSTEMD_WANTS` rule starts it, and it `BindsTo` the C2 camera device. Not
  touched on 10-12; it needs its own operator decision.
- [ ] **RS-5.14 Tractor: 335 anonymous docker volumes** — counted in the 10-12
  preflight. Probably leftovers of repeated mosquitto `docker run`s (cause
  unverified). Cleanup candidate; deleting them needs the operator's OK.
- [x] **RS-5.15 Delete the May one-off scripts — DONE 2026-10-14.** The 24
  repo-root scripts and
  `firmware/x8_lora_bootloader_helper/tractor_restart_video_test.sh` are
  deleted: each opened with "DO NOT RUN on a bench board" (or "bench base")
  and installed the retired units, started a radio daemon, removed the bench
  broker, or built on the base over the flown image. The last commit that has
  them is `cfb93d8`. BENCH_BOARDS.md "Retired boot units" rules 1, 4, 6, 7
  and 8 now only list the removed names.
- [x] **RS-5.16 `firmware/tractor_x8/systemd/*.service` marked obsolete —
  DONE 2026-10-14.** The four April sketches (camera, logger, params, time;
  `a90ae759`, 2026-04-27) are installed on neither bench board. Each now
  opens with an "OBSOLETE - DO NOT INSTALL." header, like the `deploy/`
  units, and `SETTINGS_REFERENCE.md:588-590` read `deprecated`. The tractor's
  installed camera unit is still
  `firmware/x8_lora_bootloader_helper/lifetrac-camera.service` (RS-5.13).
  Rows 580-584 (`logger_service`, `params_service`) still read `live`
  although nothing else runs them; check them with RS-5.11.
- [ ] **RS-5.17 Runbooks still assume `lifetrac-base` is installed** —
  `HIL_RUNBOOK.md:45`, `:815`, `hil/_common.ps1:100` and
  `FIRMWARE_UPDATES.md:50` tell the reader to watch
  `journalctl -u lifetrac-base`. Rewrite them when RS-5.11 lands.
- [x] **RS-5.18 Disarm the base's video-test compose file — DONE 2026-10-14
  (bench kit, operator OK; run on the base the same day).**
  - `deploy_base.sh` ships only `base_station/ firmware/ Dockerfile
    docker-compose.yml`: no `docker-compose.video-test.yml`, no `deploy/`
    (an old `deploy/` goes with the clean; the backup keeps it).
  - Before the backup it renames an old `docker-compose.video-test.yml` in
    the deployed tree to `docker-compose.video-test.yml.RETIRED-<PC UTC
    date>`, only while every container made from that file is exited, and
    never runs `docker compose` on it.
  - First real run, at `f6e4b463`: the log shows the rename to
    `docker-compose.video-test.yml.RETIRED-2026-10-14`, and the tree after it has no `deploy/`
    ([log](bench-evidence/bench_session_2026-10-14/boot_deploy_images/12_deploy_base.txt), [after](bench-evidence/bench_session_2026-10-14/boot_deploy_images/13_base_post_deploy.txt)).
- [~] **RS-5.19 First run of the 10-12 guards on the real boards** — checked
  read-only on both boards on 2026-10-12
  ([base](bench-evidence/board_state_2026-10-12_unit_retirement/base/20_provision_check.txt),
  [tractor](bench-evidence/board_state_2026-10-12_unit_retirement/tractor/20_provision_check.txt)):
  `systemctl show -p Job --value <unit>` prints an empty line and returns 0
  for the retired (not installed) units, and
  `provision_bench_board.sh <role> --check` reads `ok` for the retire item.
  That run also found the script reading an ssh client warning as UART
  holders on the base; fixed (`LogLevel=ERROR`, marker-form check).
  **Since 2026-10-14** (Copilot review of #144) the retire check passes only
  units systemd cannot load (no unit file, or a mask that is a symlink to
  `/dev/null`) and requires `job=` exactly; `alias`, `indirect`,
  `generated`, `transient` and the `-runtime` forms are refused with a
  message, never changed.
  **Run on the boards since:** the stricter `--check` read `ok` for the retire item on both boards
  on 2026-10-14 ([base](bench-evidence/bench_session_2026-10-14/boot_deploy_images/00_prov_check_base.txt), [tractor](bench-evidence/bench_session_2026-10-14/boot_deploy_images/00_prov_check_tractor.txt))
  and at the first boot after the retirement, 2026-10-18 ([base](bench-evidence/bench_session_2026-10-14/power_cycle_2026-10-18/02_prov_check_base.txt), [tractor](bench-evidence/bench_session_2026-10-14/power_cycle_2026-10-18/02_prov_check_tractor.txt)).
  `deploy_base.sh` ran for real on 2026-10-14 with the video-test guard and
  rename (RS-5.18). Captured with it: `systemctl --version` on the base,
  250 (250.5+), and `ls -l` of the deployed tree top before and after
  ([before](bench-evidence/bench_session_2026-10-14/boot_deploy_images/11_base_pre_deploy.txt), [after](bench-evidence/bench_session_2026-10-14/boot_deploy_images/13_base_post_deploy.txt)).
  **Still unrun on a board:** the apply path (the `is-enabled` words after a
  real `disable`; no retired unit's `is-enabled` reply is captured yet) and
  the new refusals, so far exercised only against a fake board. Both fail
  closed; they first run on a second board pair. Not checked by the retire
  item: units moved by hand without a `daemon-reload`, and dangling
  `multi-user.target.wants` links (BENCH_BOARDS.md's `units_gone` guard).
- [x] **RS-5.20 The tractor's compose files reached the base** (found
  2026-10-14) — `firmware/tractor_x8/docker-compose.video-test.yml`,
  `docker-compose.video-test.v2.yml` and `mosquitto.video-test.conf` shipped
  to the base inside `firmware/`, which the base Dockerfile COPYs in full.
  Both compose files run `image_tx` on `/dev/ttymxc3` with
  `restart: unless-stopped` and publish no ports, so no broker blocks a
  manual `up` of them on the base. The tractor's production
  `docker-compose.yml` maps `/dev/ttymxc3` the same way.
  **Done in the bench kit 2026-10-14; run on the base the same day.**
  `deploy_base.sh` leaves `firmware/tractor_x8/docker-compose*.yml` and
  `mosquitto.video-test.conf` out of the tarball, so they are in neither the
  tree nor the image, and removes an old copy from the deployed tree (also
  with `--no-clean`; the backup keeps it). It stops before copying anything
  if a YAML file in the tarball, other than the base's own
  `docker-compose.yml`, names a `ttymxc` UART or `LIFETRAC_LORA_DEVICE`
  outside a comment, or uses `privileged` (any value),
  `device_cgroup_rules` or all of `/dev`. The files stay in git: the tractor
  image is built from its own archive. Renaming or deleting them in git is
  left to the design owner. **Closed 2026-10-14:** the deployed tree held all
  four files before the `f6e4b463` deploy and none after it ([before](bench-evidence/bench_session_2026-10-14/boot_deploy_images/11_base_pre_deploy.txt), [after](bench-evidence/bench_session_2026-10-14/boot_deploy_images/13_base_post_deploy.txt)).
  `build_tractor_image.sh` unpacks the tractor tree, compose files included,
  under `/home/fio/lifetrac_build/` and removes it just before its base-side
  `saved` line, which that day's build reached ([log](bench-evidence/bench_session_2026-10-14/boot_deploy_images/20_build_tractor_image.txt)).

### RS-6 — Keyframe elimination (K-phases, now LoRa-only)

> Per the 2026-07-25 architecture rule (**base→tractor strictly over LoRa**),
> the K-phase back-channels (`req_tiles` NACK, hash-beacon mismatch requests,
> connect-time sync) must be specified as **0xFB command-frame opcodes over
> the radio** — not MQTT topics to the tractor as originally sketched in the
> keyframe-elimination doc. Update that doc's §3/§5 accordingly before
> implementing. Airtime for the uplink is tiny (14 B bitmap ≈ 25 ms at
> control rates) but must be admitted through the same QoS/slot machinery.
>
> **Program direction (2026-07-25):** sustained broadcast throughput
> tractor→base is the primary objective — the link carries video-like imagery
> that is relayed over ethernet to the operator laptop and refined there.
> **Keyframes are explicitly not a requirement of the design.** Treat RS-6 as
> the intended steady state rather than an optional optimisation, and read
> RS-6.5 (`KEYFRAME_PERIOD_S` 60→15–20 s) as a stopgap whose value decays as
> K1 approaches — it buys perceived latency today at the cost of airtime that
> a keyframeless pipeline would not spend. Where an item's premise is
> keyframe protection (RS-4.1), re-justify it against this direction before
> spending bench time (see RS-4.1a).

- [x] **RS-6.0 DONE 2026-08-02 — K-phase doc revised for LoRa-only
  transport** (addendum v1.1 in
  [`../AI NOTES/2026-07-25_Keyframe_Elimination_Strategies_Copilot_v1_0.md`](../AI%20NOTES/2026-07-25_Keyframe_Elimination_Strategies_Copilot_v1_0.md)):
  K-B is recorded as substantially SHIPPED by F10's `0x6C` (the
  staleness-driven NACK, on air since 2026-08-01) with F11 removing the
  per-gap keyframe; K-C respecified as a downlink payload type whose
  mismatch response reuses `0x6C`; K-G's connect-time sync mapped to
  the retained cold-start request with a `req_tiles(all)` form proposed
  as an all-ones `0x6C` bitmap + flag; uplink budget accounted
  (<0.6 % duty even reporting continuously); the `0x60`/`0x62`
  namespace collision flagged for deliberate K1/K2 reconciliation
  (also documented in LORA_PROTOCOL.md's new shipped-0xFB table).
- [x] **RS-6.1 DONE 2026-08-02 — per-tile staleness visible end to end.**
  Audit found most of it had landed with F10: per-tile `age_ms` already
  rides `/ws/state` to the operator browser (state_publisher fills
  `age_ms_at_publish` server-side), and `staleness_overlay.js` renders
  the age veil (diag-gated `?diag=1`; server-authoritative ages by
  design). The genuinely missing piece — the ARCHIVABLE aggregate for
  K-phase exit scoring — is now published every stale-scan tick on
  `lifetrac/v25/status/tile_age`: {n_tiles, missing, p50/p95/max age,
  stale count vs the F10 horizon}. Published every tick even when quiet:
  a healthy link's p95 age IS the sweep-rotation measurement K1/K2 exit
  tests need. Residual note: the overlay's 1 s/5 s thresholds predate
  the sweep-rotation insight — tune when K1 sets a real staleness SLA.
- [ ] **RS-6.1 (original, superseded) Per-tile staleness histogram on RX** — prerequisite metric
  for every K-phase exit test: `age_since_applied` per grid cell,
  published on `link_stats`. The system currently cannot see tile
  staleness at all.
  **Scope raised 2026-07-25:** this is no longer only a K-phase exit metric.
  The delivery chain is tractor →(LoRa)→ base →(ethernet)→ operator laptop,
  where a further stage post-processes the tile stream into the video-like
  result. Per-tile age is the input that stage needs to decide what to
  interpolate, hold, or visually de-emphasise — without it the laptop cannot
  distinguish "this tile is genuinely static" from "this tile is stale".
  **Carry `age_since_applied` through the ethernet hop to the laptop, not just
  into `link_stats` on the base.** That makes RS-6.1 a dependency of the
  operator-side pipeline as well as of K1/K2, and moves it ahead of most of
  RS-6 in ordering.
- [ ] **RS-6.2 Phase K1 — keyframeless steady state** — adaptive Method-C
  sweep (`SWEEP_STEP` scales with spare frame budget) +
  `KEYFRAME_PERIOD_S=∞` + connect-time paced sync (K-G) via a LoRa
  `req_keyframe`/`req_tiles(all)` command. Exit: kill RX mid-stream,
  restart, canvas fully painted ≤15 s at FHSS rates with zero I-frames.
- [ ] **RS-6.3 Phase K2 — targeted repair** — K-C canvas-hash beacon
  (96×CRC-8 ≈ one fragment) + K-B `req_tiles` NACK over LoRa + K-F
  idle-airtime refresh. Exit: 20 % injected frame loss; P95 tile
  staleness ≤2× loss-free; repair bytes ≤1.2× (lost tiles × size).
- [ ] **RS-6.4 Phase K3 (conditional on field data)** — K-E XOR-heal /
  fountain tiles (repair with no uplink; wins for multicast), K-D
  receiver-state ARQ only if repair-byte overhead matters at fleet scale.
- [ ] **RS-6.5 Keyframe period stopgap** — until K1 lands: restore
  `KEYFRAME_PERIOD_S` 60→15–20 s in production configs + validate the
  RX self-heal (`req_keyframe` on reassembly failure) fires over the
  LoRa path — the largest *perceived*-latency win available today.

### RS-7 — Security & compliance runway (pre-field)

- [ ] **RS-7.1 AEAD for 0xFB command frames** — the strict-path control
  plane is **plaintext** (worst-case abuse = video DoS, never actuation —
  driving stays on the AEAD lora_bridge path). Before field deployment,
  move command frames into the same AES-GCM + nonce-store + replay-window
  envelope. Flagged in the `3b1fb347` commit message.
- [ ] **RS-7.2 DTS PSD/OBW lab measurement** — §15.247(a)(2) needs measured
  6 dB occupied BW ≥500 kHz and conducted PSD ≤8 dBm/3 kHz on the actual
  Murata module (+17 dBm into 500 kHz has ~comfortable margin on paper;
  chirp BW ≠ occupied BW by assumption). Spectrum-analyser session.
- [ ] **RS-7.3 FHSS spectrum verification refresh** — the existing
  Phase 2.LoRa.2 spectrum-analyser task predates the 50-channel/BW250
  slot-clock design (old text says 8-channel); re-verify ≤400 ms per-channel
  dwell per 10 s (measured ~118 ms/10 s on bench accounting) and no OOB.
- [ ] **RS-7.4 EIRP bookkeeping wired to HW ceiling** — antenna-gain CFG key
  exists; enforce the §15.247(b)(4) 1-for-1 conducted-power reduction for
  >6 dBi antennas in the ceiling clamp before any mast antenna is fitted.
  **Verified 2026-07-25 — considerably more scaffolding exists than "CFG key"
  suggests.** `CFG_KEY_ANTENNA_GAIN_DBI` is a live firmware key with default
  2 dBi, read into `req.antenna_gain_dBi`
  ([`host_cfg.c:294`](firmware/murata_l072/host/host_cfg.c)); every profile
  carries both `antenna_gain_dBi` and `hw_ceiling_dBm`; and
  `host_cfg_profile_validate()` already rejects negative gain and gain above
  `HOST_CFG_PROFILE_ANTENNA_GAIN_MAX_DBI` (30 dBi) with unit tests for both
  paths ([`cfg_profile.c:155`](firmware/murata_l072/bench/host_proto/cfg_profile.c)).
  **Correction (2026-07-25 firmware analysis): the arithmetic already exists —
  the enforcement is missing.** `host_cfg_profile.c:103` implements exactly
  the wanted rule (`Pmax = min(tier_ceiling − max(0, gain−6), hw_ceiling)`,
  floor 2 dBm) but uses it only as a pass/fail headroom check at profile-set;
  the computed ceiling is **never applied** to TX power, and the gain/ceiling
  CFG keys accept writes AFTER activation with no re-validation
  (`host_cfg.c:323`). Fix = wire the clamp output into the TX ceiling +
  re-run validation on those key writes.
- [ ] **RS-7.5 Field rendezvous/fallback hardening for profile switching** —
  the two-phase switch + independent revert watchdogs cover the bench; a
  field-grade design should add a fixed rendezvous profile (FHSS) both
  ends fall back to after N minutes of total silence, so no sequence of
  lost commands can strand the link permanently.
  **FLAW DEMONSTRATED ON AIR 2026-07-26 (run V,
  `radio_monitor_20260726_163103`): proof-of-life is spoofable by
  cross-profile garbage decodes.** A stale retained `{"profile": 1}`
  (operator-side config skew) made the base command a 2→1 switch mid-DTS
  stream; the tractor ACKed but never received CONF and reverted to DTS —
  while the base accepted a **53-byte wrong-grid decode that happened to
  pass CRC as "proof-of-life on profile 1"**, disarmed its revert
  watchdog, and confirmed itself onto FHSS permanently. Grids diverged
  for 29 minutes with the base fully confident (rx_frames froze at 28;
  every command gave up). **Fixes:** proof-of-life must require a frame
  that PARSES as a fragment/command (not merely CRC-valid), or ≥N frames
  within the window; and the silence-rendezvous fallback this item
  proposes would have healed the divergence in minutes. Also: retained
  control topics are exactly the "unaccounted actor" class RS-9 warns
  about — second occurrence (web_ui republish was the first).

### RS-8 — Crypto profile cutover (S5.1b: D13 GCM-64 implicit + D14 split-trust)

> **Context:** this work is *designed, implemented, and bench-validated — but
> not switched on.* [`lora_proto.py:601`](base_station/lora_proto.py) still pins
> `CRYPTO_PROFILE_DEFAULT = CRYPTO_GCM128_EXPLICIT` (**28 B/frame**: 12 B
> explicit nonce + 16 B tag). All three profiles are defined, the
> `encrypt_frame_gcm64_implicit` / `decrypt_frame_gcm64_implicit` codec exists,
> the fail-closed class enforcer `enforce_class_tag_boundary()` is wired, and
> [`bench_loopback_d13_d14.py`](base_station/bench_loopback_d13_d14.py) covers
> round-trip + MAC-tamper + boot-ctr mismatch + replay. Only the cutover is
> missing. Rationale and the full ten-scheme ranking:
> [`../AI NOTES/2026-05-18_TX_Power_Adaptation_And_Safety_Burst_Design_Copilot_v1_0.md`](../AI%20NOTES/2026-05-18_TX_Power_Adaptation_And_Safety_Burst_Design_Copilot_v1_0.md) §19;
> normative per-class table in [LORA_PROTOCOL.md](LORA_PROTOCOL.md) §traffic-class taxonomy.
>
> **Payoff (§19.4/§19.5):** 28 B → 12 B saves 12.80 ms per 16 B ControlFrame
> (256 ms/s at 20 Hz) and 5.12 ms per image fragment (~650 ms/s) —
> **~0.9 s/s reclaimed on a saturated link**, described in the source note as
> "effectively a free doubling of usable channel time." For scale, RS-3.1
> fragment batching is chasing +20–35 %. Two independent savings are stacked:
> the implicit nonce (−8 B net) is a **pure wire-format win with zero
> cryptographic cost** — the same construction DTLS 1.3/QUIC/IPsec use — while
> tag truncation 16→8 B moves forgery odds from 1-in-3.4×10³⁸ to 1-in-1.8×10¹⁹,
> both unreachable (§19.6: ~billions of years to expected forgery at 10
> attempts/s). **64-bit is the responsible floor for control traffic**; 32-bit
> is defensible only with receiver-side MAC-failure rate limiting + key
> rotation + authenticated reboot counter.
>
> **This section is no longer only an airtime optimisation — it gates RS-9.**
> The D14 image profile (+6 B vs +28 B) is what makes it affordable for the
> bridge's P3 lane to carry image traffic under the 25 ms fragment cap, which
> is the precondition for one process owning the radio and serving **both**
> image throughput and hydraulic control. Sequence RS-8.1 ahead of RS-9.3.

- [ ] **RS-8.1 Flip `CRYPTO_PROFILE_DEFAULT` to per-class selection** — route
  P0/P1/P2 → `CRYPTO_GCM64_IMPLICIT` (12 B) and P3 → `CRYPTO_IMAGE_PLAIN_CRC32`
  (6 B, no MAC) per the LORA_PROTOCOL normative class table, instead of one
  global default. `enforce_class_tag_boundary()`
  ([`lora_proto.py:474`](base_station/lora_proto.py)) already fails closed if a
  P0/P1/P2 frame is ever routed onto the unauthenticated D14 path, so the
  safety rail for this change is in place ahead of it.
- [ ] **RS-8.2 Firmware-side GCM-64 implicit codec** — the M7/handheld side is
  GCM-128-explicit only: [`lora_proto.h:242`](firmware/common/lora_proto/lora_proto.h)
  hard-codes `LP_NONCE_LEN 12` / `LP_TAG_LEN 16`, with no implicit-nonce path
  and no boot counter. **Note the header + `lp_crypto_real.cpp` are vendored
  into three trees** (`firmware/common/lora_proto/`,
  `firmware/handheld_mkr/src/lora_proto/`, `firmware/tractor_h7/src/lora_proto/`)
  — land the change in all three or dedupe first. Regenerate
  [`firmware/bench/crypto_vectors/vectors.json`](firmware/bench/crypto_vectors/vectors.json)
  and re-run `host_check.c` against `test_crypto_vectors.py`.
  **Scope clarification (2026-07-25): `murata_l072` needs NO crypto work.**
  Crypto Profile A is explicit (`config.h:24`): the X8/H7 owns AES-GCM, the
  L072 transports opaque bytes, `CFG_KEY_CRYPTO_IN_L072` is permanently
  unwritable, and the LoRa header reserves `schema_ver=2` for a future
  trailing MIC. D13 lands only in the host-side Python + the three vendored
  H7/handheld trees above.
- [ ] **RS-8.3 `boot_ctr` plumbing + nonce-reuse guard — highest-risk item in
  this section.** The implicit nonce is reconstructed from
  (`src` ‖ `boot_ctr` ‖ `seq`); a seq reset across reboot **without** a
  boot-counter bump reuses a (key, nonce) pair, and GCM fails catastrophically
  there — it leaks the authentication subkey H and enables arbitrary forgery,
  not just one bad frame. Needs non-volatile boot counters on the M7 and
  handheld mirroring the base's `NonceStore`
  ([`lora_bridge.py:214`](base_station/lora_bridge.py)), plus an explicit test
  that no reboot sequence can repeat a nonce.
- [ ] **RS-8.4 E-STOP sequence-zero replay bug — SAFETY, independent of the
  cutover.** Per §19.7 the base builds its E-STOP header with sequence `0`, so
  after any normal base traffic the tractor can reject the **legitimate**
  emergency stop as a replay. The 5-copy D4 safety burst makes it worse: all
  five copies carry the same sequence, so four are guaranteed rejects. Fix =
  monotonically increasing seq per burst copy. Flagged independently by two
  prior reviewers. **Land this before or with S5.1b**, not after.
- [ ] **RS-8.5 Close the 25 ms fragment-cap violation + re-measure** — §19.4
  computes a 32 B image fragment at **28.22 ms** on air under the shipped
  profile, against the 25 ms per-fragment cap in
  [IMAGE_PIPELINE.md](IMAGE_PIPELINE.md) C1 — i.e. **the current crypto profile
  breaches the cap by itself**, and GCM-128-*implicit* still misses at 25.66 ms.
  D13 lands at 23.10 ms. Capture post-cutover ToA evidence and update the
  cap-compliance claim. Sequence this with RS-2.1 so one re-baseline covers both.
  *(2026-07-25: RS-9.7 raises the P3 cap itself, superseding the 25 ms
  compliance framing for image fragments — the historical finding that the
  shipped crypto breached even the old cap stands as recorded; the 25 ms cap
  remains in force for P2 telemetry.)*
- [ ] **RS-8.6 Land RS-7.1 under D13, not GCM-128** — AEAD for the 0xFB command
  frames costs **12 B under D13 vs 28 B** under the shipped profile. Order
  RS-7.1 after this cutover so the strict-path control plane inherits the cheap
  envelope instead of being retrofitted twice.
- [ ] **RS-8.7 Record D13/D14 in [DECISIONS.md](DECISIONS.md)** — both currently
  exist only in the 2026-05-18 AI note and the LORA_PROTOCOL class table.
  S5.1b is a deliberate reduction in security parameter and belongs in the
  decision log, carrying the §19.6 caveat (64-bit floor for control; 32-bit only
  with rate-limiting + rotation + authenticated reboot counter) and the §19.2
  split-trust rationale for leaving image traffic unauthenticated.
- [ ] **RS-8.8 Correct the AES-256 claim in [CYBERSECURITY_CASE.md](CYBERSECURITY_CASE.md)**
  — §2 trust-zone table and §4.2 threat table both state **AES-256-GCM with a
  256-bit shared key**, but the implementation enforces a **16-byte** key
  (AES-128): [`lora_bridge.py:136`](base_station/lora_bridge.py) raises
  `"fleet key must be 16 bytes"`, matching the module and loader docstrings.
  AES-128-GCM is entirely adequate at SL-1, so **the fix is the document, not
  the code** — but that doc is the only written description of the shipped
  scheme. Refresh the §3 FR-3/FR-4 rows in the same pass once mixed profiles land.

### RS-9 — Single-radio ownership: image throughput **and** hydraulic control

> **Discovered on the bench 2026-07-25.** The program needs both sustained
> image throughput *and* base→tractor hydraulic control signalling. **Today
> those two requirements are mutually exclusive**, because one L072 / one
> `/dev/ttymxc3` is contended by two processes that each implement half the
> job:
>
> | | hydraulic control | image delivery |
> |---|---|---|
> | [`lora_bridge.py`](base_station/lora_bridge.py) | **yes in design** — `ControlFrame`, AEAD `pack_command`, nonce store, replay window. *As deployed: NO — transport dead at baud/framing/protocol level, T0-verified; see RS-9.3(c)* | **yes in design, but slow** — the pre-2026-07 path: `FT_TELEMETRY` topic `0x25` → AEAD-decrypt → CRC → `TelemetryReassembler` → `mqtt.publish(topic_name(0x25), …)` (`:345`) |
> | [`image_rx_daemon.py`](base_station/image_rx_daemon.py) | **none** — no `ControlFrame`, no `pack_command`, no AEAD; only 0xFB *video* opcodes | **yes, fast** — the strict path (1755 B/s DTS), raw `0xFC/0xFD/0xFE` fragment magics straight off the UART |
>
> Whichever process holds the UART, hydraulic control is either present or
> absent — `image_rx_daemon` cannot carry it at all. This is not a
> configuration choice.
>
> **Both image paths publish the same MQTT topic.** `lora_bridge`'s
> `topic_name(0x25)` and `image_rx_daemon`'s `MQTT_TOPIC_OUT` are both
> `lifetrac/v25/video/tile_delta`, which [`web_ui.py:896`](base_station/web_ui.py)
> picks up via `subscribe("lifetrac/v25/video/#")` → `_ingest_tile_delta()` →
> WebSocket fan-out. The strict path is a **drop-in replacement at the MQTT
> boundary** — the browser never knew which one fed it. **So RS-9.3 is not
> "build an image path into the bridge"; the bridge already has one and it is
> what the website used before 2026-07. RS-9.3 is "make the bridge's existing
> P3 lane fast enough to retire the bypass" — and `web_ui` needs no change
> either way.**
>
> **The mechanism already exists in the bridge.** `lora_bridge` imports
> `heapq`, builds a priority TX queue ("All TX goes through a…" — `:260`),
> classifies with `classify_priority()` (`:587`), and runs a single TX writer
> popping highest-priority-first (`:613`) — i.e. the **strict-priority drain
> P0→P1→P2→P3** that [LORA_PROTOCOL.md](LORA_PROTOCOL.md) specifies and that
> [MASTER_PLAN.md](MASTER_PLAN.md) §2 describes (`lora_bridge` = the
> LoRa↔MQTT gateway; everything else rides the internal MQTT bus).
> **The strict path is the deviation**, not the bridge.
>
> **Why it deviated — and note there are TWO overheads, not one.** Per image
> fragment the bridge path pays:
>
> 1. **AES-GCM-128-explicit — +28 B.** Per §19.4 this alone puts a 32 B
>    fragment at **28.22 ms, over the 25 ms per-fragment cap**.
> 2. **The `TelemetryFrame` envelope — +9 B** (5 B header + 2 B topic/length
>    tag + 2 B CRC), documented at
>    [`lora_proto.py:998`](base_station/lora_proto.py) where
>    `max_telemetry_fragment_payload()` adds it as a constant.
>
> **≈ +37 B/fragment** versus roughly +6–9 B for the strict path's raw
> fragment magics. RS-8 / D14 repairs **only the first** (image fragments →
> plaintext + 4 B seq + 2 B CRC32 = +6 B, 23.10 ms, under the cap, while
> P0/P1/P2 keep GCM-64 authentication). **So RS-8 is a prerequisite of RS-9
> but not sufficient on its own** — RS-9.3 must also decide whether P3 keeps
> riding the `FT_TELEMETRY` envelope or gets a leaner frame type. Budget both
> before predicting converged throughput.

- [ ] **RS-9.1 Tractor silently discards ControlFrames — SAFETY, fix first.**
  While `image_tx_daemon` owns the tractor L072, every received frame goes to
  `_dispatch_command()`, which calls `parse_command_frame()` and returns `None`
  for anything lacking the 0xFB magic — including a base `ControlFrame`. The
  handler then does a bare `return`
  ([`image_tx_daemon.py:474`](firmware/tractor_x8/image_tx_daemon.py)), so the
  frame is dropped with **no log line, no counter, no fault**. Combined with
  the base-side contention above, hydraulic control fails at *both* ends in
  strict-path mode, and the tractor end fails **silently**. Minimum fix
  (cheap, independent of any convergence work): count and log unrecognised
  RX frames by leading magic, and raise a fault if `ControlFrame`-shaped
  traffic arrives on a path that cannot deliver it. Nothing can actuate today
  (no OPTA RS-485 fitted), which is exactly why this must be closed **before**
  one is — a silent drop discovered in the field is the bad version of this bug.
- [ ] **RS-9.2 Decide and record the radio-ownership model** — the design
  intent (single owner, priority-drained, peers on MQTT IPC) is stated in
  MASTER_PLAN §2 and LORA_PROTOCOL's strict-priority-drain section, but the
  bench runs a second UART owner and no document acknowledges the split.
  Record the decision in [DECISIONS.md](DECISIONS.md) with the three
  candidates: **(a)** bridge owns radio, image pipeline submits/receives P3
  over MQTT (recommended — matches §2, restores P0 preemption);
  **(b)** image daemon owns radio and grows a control path (rejected on sight:
  duplicates AEAD/nonce/replay into a process that has none — see RS-7.1);
  **(c)** two-radio split, documented but explicitly not adopted for v25
  (MASTER_PLAN §8.17.1) — the fallback only if (a) cannot match strict-path
  throughput.
- [ ] **RS-9.3 Retire the UART bypass: make the bridge's existing P3 lane fast
  enough** — *not* new-path work. The bridge already reassembles topic `0x25`
  and publishes `lifetrac/v25/video/tile_delta`; that is what the website used
  before 2026-07, and `web_ui` consumes the same topic from either producer, so
  **no web-side change is required**. Three sub-decisions: (a) land RS-8.1 + D14
  so P3 costs +6 B rather than +28 B; (b) decide whether P3 keeps the
  `FT_TELEMETRY` envelope (+9 B) or gets a leaner frame type — the strict
  path's raw `0xFC/0xFD/0xFE` magics skip it entirely; (c) **replace the
  bridge's serial layer — found 2026-07-25: the bridge speaks KISS framing**
  (docstring [`lora_bridge.py:9`](base_station/lora_bridge.py), `kiss_encode`
  at `:649`; the compose comment "Bridge needs the SX1276 USB-CDC" is the
  fossil) from the USB-dongle era, while the current L072 firmware speaks the
  Method G HostLink COBS protocol (`TX_FRAME_REQ`/`RX_FRAME_URC`/CFG).
  **T0 VERIFIED 2026-07-25 — and worse than framing: THREE stacked
  incompatibilities, each independently fatal.** A/B + quiet-window counter
  experiment on the base L072 (evidence:
  [`bench-evidence/T0_bridge_transport_2026-07-25/`](bench-evidence/T0_bridge_transport_2026-07-25/)):
  (1) **baud** — the deployed bridge opens `serial.Serial(port, 115200)`
  against the L072's 921600 host UART; (2) **framing** — KISS vs COBS;
  (3) **protocol** — transparent-dongle assumption vs the Method G command
  set. Measured: bridge running → the L072 ingests ~500 B/s of framing
  garbage (+6,531 B / +5,258 line errors in one 15 s window; **2.09 M bytes /
  1.77 M line errors accumulated**, `HOST_PARSE_OK` frozen at 366 — all 366
  from prior harness HostLink probes, proving the firmware parses fine when
  spoken to correctly); bridge stopped → 20 s quiet window shows **+0
  errors**. The bridge decoded **zero** frames in 68 min of runtime.
  **Conclusion: as deployed the bridge provides no control path at all — it
  only pollutes the control UART — so "bridge running = hydraulic control
  maintained" was false; there is currently NO base→tractor hydraulic control
  path on this bench by any process.** Bridge container stopped 2026-07-25
  (`sudo -n docker start design-controller-lora_bridge-1` restores).
  Side-finding for RS-4: the L072 absorbed ~2 M garbage bytes with zero
  parse corruption, zero queue-full, and a responsive AT shell — the W1-7
  IDLE-recovery design holding under sustained abuse. Fix: port the bridge
  onto `HostLink` @ 921600 — the same transport the daemons use, so the
  profile/CFG machinery arrives with it. Then move
  `image_rx_daemon`'s reassembler/profile/stats logic behind the bridge's
  priority queue so P0 hydraulic frames preempt image fragments, and delete the
  second UART owner.
  **Port contract now documented (2026-07-25):** full wire spec + ten client
  rules (no-ACK error model, three no-reply requests, VER-matched-by-type,
  CFG replay after every reset — nothing persists — etc.) in
  [`../AI NOTES/2026-07-25_Method_G_Firmware_Analysis_Claude_v1_0.md`](../AI%20NOTES/2026-07-25_Method_G_Firmware_Analysis_Claude_v1_0.md) §2.
  Until RS-4.12 lands, the ported bridge MUST replicate the per-fragment
  `_ensure_rxcont` workaround or it re-inherits the run-31 deafness bug.
- [ ] **RS-9.4 Converge tractor image TX symmetrically** — same change on the
  tractor: one process owns `/dev/ttymxc3`, drains by priority, and routes
  non-image frames to their handlers instead of dropping them (closes RS-9.1
  structurally rather than by instrumentation).
- [ ] **RS-9.5 Interlock until convergence lands** — today nothing prevents
  starting `lora_bridge` and `rx_smoke` against the same device; the loser
  fails at `open()` with a bare errno, or worse the harness runs believing
  control is live when it is not. Add a mutual-exclusion guard (advisory lock
  on the device, or a compose/harness pre-flight) that **fails loudly and names
  the conflict**. Related: RS-4.8 — note that `design-controller-image_rx-1`
  exists as an *orphan* container on the base, so `image_rx` was a compose
  service at some point; promoting the daemons back into compose is restoring
  a prior arrangement, not new design.
- [ ] **RS-9.6 Measure the converged path against the strict-path baseline** —
  exit criterion for RS-9.3/9.4: sustained goodput at profile 2 within a few
  percent of the 1755 B/s strict-path number, with P0 latency under
  bidirectional load bounded by the RS-9.7 worst-case predictions
  (~150 ms DTS / ~230 ms FHSS — the 25 ms cap is superseded). **Do not
  assume the loopback MQTT hop is the cost** — the FHSS slot-clock and DTS
  profile machinery live in the image daemons, so some of the strict path's
  advantage may not be crypto-related. If the gap is real and irreducible,
  escalate to RS-9.2 candidate (c).
- [ ] **RS-9.7 Raise the P3 fragment air cap — PINNED 2026-07-25 (operator
  decision): the P0 response budget is ≤500 ms.** The machine operates at very
  low ground speed; §8.15's E-stop <500 ms p99 becomes the *single* hard
  latency gate (it was already the safety-case pin — this stops over-delivering
  on P3's account, it does not loosen the case). With that budget the 25 ms
  telemetry cap is obsolete for P3, and the useful maximum is pinned by
  physics, not latency:
  - **DTS BW500:** the 255 B frame ceiling (`TX_FRAME_BODY_MAX` 247 + hop
    header) caps a fragment at ≈89 ms ToA (≈7.7 ms preamble/header +
    0.32 ms/B, per §19.4's measured points). Raising the cap past ~90 ms buys
    nothing.
  - **FHSS BW250:** 200 ms slot − 12 ms head-start − 15 ms guard ≈ 173 ms —
    the existing `IMAGE_FRAG_AIR_CAP_MS = 170` is already at the ceiling
    (≈241 B frame at 0.64 ms/B). Do **not** raise past the slot; `SLOT_MS`
    is FCC-load-bearing (RS-3.2).
  Worst-case P0 arithmetic at max caps: DTS ≈ 89 ms in-flight + ~17 ms own TX
  + turnaround ≈ **~110–150 ms**; FHSS ≈ 170 + slot wait + 33 ≈ **~230 ms**
  (~430 ms with one lost slot) — all inside 500 ms with margin for the LAN
  and Modbus legs of joystick→valve. Concretely: P3 through the bridge rides
  `IMAGE_FRAG_AIR_CAP_MS` fill-the-frame semantics (automatic if RS-9.3(b)
  chooses raw-magic pass-through); `TELEMETRY_FRAGMENT_MAX_AIRTIME_MS = 25.0`
  stays for P2. Costs to budget: per-fragment loss probability scales with
  ToA (an 89 ms frame has ~3.5× the exposure of a 25 ms one), so RS-4.2's
  PHY-derived reassembler timeout graduates from nice-to-have to **required**,
  and the coarser loss granularity is absorbed by repair (RS-4.1a, RS-6).
  This also kills the adaptive-cap design sketch — a static max-fill policy
  per profile suffices. Record the 500 ms pin in [DECISIONS.md](DECISIONS.md)
  alongside the RS-9.2 ownership entry.
  **Operator update (2026-07-25, later same day): the P0 budget may rise to
  ≤700 ms if needed** — pinned to permit the RS-2.3 firmware TX ring at
  depth 4. Resulting math: DTS worst case ~390 ms (inside even the old
  500 ms); FHSS max-fill with host in-flight ≤3 ≈ ~560 ms (needs the 700 ms
  budget), in-flight ≤2 ≈ ~400 ms (holds the old 500 ms). **Open tension to
  record in DECISIONS.md:** §8.15 pins E-stop <500 ms p99 as the *field
  acceptance gate* — either keep FHSS in-flight ≤2 when field-gating, or
  formally revise §8.15 to 700 ms; don't leave the two numbers disagreeing
  silently.
- [ ] **RS-9.8 Verification soak at max caps** (replaces the cap-sweep
  experiment — RS-9.7 decides the cap, so the bench work shrinks from "find
  the cap" to "verify the model"): P3 saturation + continuous P0 control-lease
  traffic at max fragment size, both profiles, ≥30 min — fold into the RS-1.2
  bidirectional soak, same run. Pass: E-stop first-copy p99 <500 ms (§8.15),
  control-lease refresh never starves, measured P0 queue delay matches the
  ~150/~230 ms predictions, per-class PER within the LORA_PROTOCOL loss
  policy. Fail → shrink the cap stepwise (90→60→45 ms at DTS) before
  considering RS-9.2 candidate (c).

### RS-10 — Settings coverage: parameters we have never exercised (added 2026-07-29)

Derived from [`SETTINGS_REFERENCE.md`](SETTINGS_REFERENCE.md), which catalogues
810 settings with a `file:line` each. That inventory made two things visible
that no single-file review had: a set of knobs that *look* configurable but are
inert, and a set of harness legs we believed were tested but never actually
flew. Both classes are listed here because both cause false confidence.

**Reading rule for this section:** "never flown" claims come from the 70
archived `params.txt` files (§11 of the reference). A missing key in an old
`params.txt` means the knob did not exist in that script version, **not** that
it was zero — so absence of evidence here really is absence of testing.

#### Highest value first

- [x] **RS-10.1 Preamble length sweep — CLOSED 2026-07-29, NOT SUPPORTED.**
  RS-11.1's loss attribution ran and the gate answered **no**: of 67 attributed
  fragment losses, **index 0 took 1 (1.5%)** where uniform loss would predict
  7.7%, and the distribution instead climbs monotonically toward the end of the
  train (indices 8–11 hold 55% of all loss). The first fragment after a train
  boundary is the *least* lossy position, so the RXCONT re-arm-gap mechanism
  that preamble length would widen the window for is **not** our failure mode.
  Firmware **F4 must not be flashed on this rationale** — cycle saved.
  **Retracted:** this item previously called preamble "the single highest-value
  PHY experiment we are not running," reasoning from `rx_decode_err = 0`. That
  result shows losses are pre-header-lock; it says nothing about *where in the
  train* they occur, and collapsing one to the other was unjustified. Evidence:
  [`bench-evidence/RS_11_1_loss_attribution_2026-07-29/RESULTS.md`](bench-evidence/RS_11_1_loss_attribution_2026-07-29/RESULTS.md).
  Superseded by RS-11.4.

- [ ] **RS-10.1b (superseded context) original rationale.** The single
  highest-value PHY experiment we are not running. Measured 2026-07-29: a
  ~3.5% one-way fragment loss floor persists with the base radio **completely
  silent**, at `rx_decode_err = 0` — packets lost before header lock, i.e. a
  receiver-readiness problem. Preamble is the only knob that widens the catch
  window for a re-arming receiver, and it costs +1.0% airtime at 12 symbols /
  +2.0% at 16, against +19% for the cheapest coding-rate step. **GATED ON RS-11.1(b)** — confirm the loss actually clusters at fragment
  index 0 before spending a firmware cycle on preamble; the re-arm-gap
  mechanism is currently assumed, not shown. Then blocked on firmware **F4**:
  `RegPreambleMsb/Lsb` (0x20/0x21) are never written today (chip POR = 8) and
  are not in the REG_WRITE allowlist. **Both halves must
  land together** — the airtime invariant *assumes* 8 symbols, so writing the
  register without feeding the value into `sx1276_airtime_compute` breaks the
  ToA prediction the dwell accountant reconciles against. Pass: fragment loss
  floor drops below 2% at ≤+2% airtime. Evidence:
  [`bench-evidence/RS_0_12_phase_sweep_2026-07-29/RESULTS.md` §7.4](bench-evidence/RS_0_12_phase_sweep_2026-07-29/RESULTS.md).
- [ ] **RS-10.2 Coding rate — hold 4/5, and do not re-litigate at bench range.**
  Recorded so this is not re-opened on intuition: CR is per-profile settable
  (`PhyProfile.cr_den`) and fully plumbed, and we deliberately keep 4/5.
  Across ~19,000 received frames in ten runs, `rx_decode_err` and
  `reassembler_decode_err` were **zero in every run**; with explicit-header
  mode (header already protected at 4/8) and payload CRC on, that means we have
  never observed one packet of the class FEC repairs. The ladder costs
  +19/+38/+57% airtime. **Field-range test to run:** log
  `rx_decode_err / rx_frames` at increasing distance and find where it leaves
  zero. That ratio crossing ~1% is the trigger to try CR 4/6 — nothing else
  is. Held in reserve: a DITTO at CR 4/8 (13.376 ms) still fits inside the slot
  budget reserved for a FULL frame at 4/5 (14.144 ms), so the safety-critical
  repeat can be armoured for free if control-frame bit errors ever appear.
- [ ] **RS-10.3 Verify the ERP clamp actually limits power** — **firmware fix
  LANDED 2026-07-29** (`host_cfg.c`: activation programs `min(configured,
  erp_max)`; `CFG_KEY_TX_POWER_DBM` writes capped at the active allowance; 4
  new `cfg_profile_wire.c` cases, one of which was confirmed to fail on the
  pre-fix code). **The on-air half is still open** — unit tests assert what the
  firmware asks the PA for, not what the antenna radiates. Sweep declared `antenna_gain_dBi` across
  0 / 6 / 9 / 12 dBi and confirm conducted power drops accordingly — read back
  `RegPaConfig` (0x09) and cross-check against the `tx_power_dbm` field in
  `HOST_TYPE_TX_DONE_URC`. Then verify the ordering hazard is closed: write
  `CFG_KEY_TX_POWER_DBM` (0x01) to 17 dBm *after* activating a profile whose
  clamp is lower, and confirm the write is clamped rather than honoured. This
  is the regression test for a regulatory property, so it belongs in the
  permanent bench script, not a one-off.
- [ ] **RS-10.4 Two-node FHSS collision test** — **firmware + host fix LANDED
  2026-07-29** (`CFG_KEY_FHSS_FARM_ID` 0x17 / `CFG_KEY_FHSS_NODE_ID` 0x18, wired
  through `host_cfg_profile_req_t` and provisioned by
  `configure_regulatory_profile_if_needed()` before `CFG_KEY_REG_PROFILE`;
  harness exposes `-FhssFarmId` / `-FhssLinkId` via the shared `$profEnv` so
  both ends cannot diverge). **The two-pair measurement is still open.**
  Before the fix, every node derived the identical hop permutation from a
  hardcoded `(0,0,0)` seed. With distinct `node_id`s, run two tractor↔base
  pairs simultaneously under p1 and measure per-pair PER against the
  single-pair baseline. Pass: no systematic degradation — collisions become
  statistical (~1/50 per dwell) instead of total. Also confirm the base and
  tractor stay in step when the seed is non-zero, since that path has never
  been exercised.

#### Harness legs we believed were tested and were not

- [ ] **RS-10.5 `AlignedPump 0` has never been flown.** The parameter exists
  specifically as an A/B toggle and its comment describes restoring the
  pre-fix idle-drain-only behaviour, but all 13 recorded uses are `1`. The
  aligned-pump path is therefore **unproven against its own control**. Run the
  0 leg at the current operating point before treating window-aligned command
  TX as established.
- [ ] **RS-10.6 `TxFeed host` has never been exercised** since the knob was
  added — all 38 recorded uses are `local`. The 31 earlier runs used the
  then-hardcoded host wiring, so the LAN-broker feed path has had no coverage
  since it became optional. Worth one run purely to prove it still works
  before we need it.
- [ ] **RS-10.7 Phase sweep flew exactly once.** `ProbePhaseSweepMs` and
  `ProbeSizesB` were exercised in a single 600 s run
  (`20260729_094545_e43d07cf`) — and that run's aggregate was later shown to
  be *depressed by its own ack traffic*. The window-shape result (delivery
  decaying from ~32% at offset 0 to ~2% at 100 ms) should be re-measured with
  `ProbeEcho 0` now that we know the echo was destroying the channel.
- [ ] **RS-10.8 `ParityGroup` only ever 0 or 4** — never 2, 3 or 8. Parity
  costs airtime on every train, so the group size is a real throughput knob
  that has had a two-point sweep. Include `parity_recon` counts in the read-out
  (all runs so far report 0 reconstructions, which suggests parity has never
  actually saved a frame — worth confirming before keeping it on).
- [ ] **RS-10.9 `TrainGapMs` and `TxPrepareAhead` were never varied
  independently** — they move in perfect lockstep (40↔1, 0↔0) across all 21
  runs that set either. Their individual contributions are therefore
  unattributed. Decouple them for one 2×2.
- [ ] **RS-10.10 `TxPipelineDepth` effectively untested** — 38 runs at depth 2,
  exactly one at depth 4, none at 1 or 3. The firmware TX ring holds
  1 transmitting + 4 parked, and the P0 latency math (RS-9.7) wants ≤3 at
  FHSS. Sweep 1–4 at both profiles and confirm the latency model.

#### Settings that are inert — decide wire-up or deletion

Each of these reads as configurable and is not. Leaving them in place is a trap
for whoever tries to use one; the decision for each is *wire it or delete it*.

- [ ] **RS-10.11 `CFG_KEY_FHSS_ENABLE` (0x05) is validated, stored, and never
  read.** Setting it to 0 does **not** stop hopping — hopping is decided purely
  by which profile is active. Either make it gate hopping or remove the key.
  This one is actively dangerous: an operator could believe they disabled
  frequency hopping.
- [ ] **RS-10.12 `HOST_TXQ_P0_RESERVED` is referenced by zero lines of C**
  (`config.h:58`). The designed priority reservation — a control lane that lets
  an engine-kill latch jump parked image fragments — was never implemented.
  This is firmware roadmap **F5**; the define should not sit there implying it
  works.
- [ ] **RS-10.13 `CFG_KEY_HOST_BAUD` (0x0B) accepts a value and answers
  DEFERRED, but nothing re-inits the UART** — not even after reboot, since the
  value is never persisted. Either persist it and read it in `main.c`, or
  reject the key.
- [ ] **RS-10.14 IWDG constants and `CFG_KEY_IWDG_WINDOW_MS` (0x0D) exist with
  no watchdog driver behind them.** Tracked as N-20; noted here because the
  presence of the key implies a watchdog that does not exist.
- [ ] **RS-10.15 Chip-POR PHY registers we have never characterised** — sync
  word (POR `0x12`, never written; must match the H7 peer), LNA gain / LNA
  boost, OCP, PA ramp, PA_DAC, and `RegIrqFlagsMask`. AgcAutoOn is forced on,
  so manual LNA gain is inert anyway, but the rest are untested defaults on a
  link we are about to take to field range. At minimum: confirm the sync word
  matches both ends, and characterise LNA boost at range where it might matter.

- [ ] **RS-10.19 `SX1276_TX_PLL_SETTLE_US` comment contradicts its value by 5x.**
  `radio/sx1276_tx.c:32-45` explains the budget as "the 200 us budget here is a
  4x conservative envelope" over the datasheet's ~50 us PLL lock (rev 7
  §4.1.4), but the define immediately below is `1000UL`. Costs nothing on the
  image path today — the settle is gated on `s_hop_freq_hz != 0` and DTS zeroes
  that at `:191`, so profile 2 skips it entirely — but it is 1 ms per fragment
  at FHSS (p1), and the mismatch will mislead whoever tunes it. Decide which
  number is intended, then characterise on the bench under the actual Murata
  TCXO as the comment already asks. Surfaced 2026-07-29 while evaluating a set
  of proposed SX1276 register optimisations.

#### Reproducibility gaps in the evidence trail

- [ ] **RS-10.16 Record what the harness currently omits.** `params.txt`
  captures 22 keys but not: container image tags (hardcoded `latest`, so no run
  records which image it actually ran), `LIFETRAC_SYNTH_PREBUILD`,
  `LIFETRAC_FHSS_WIDE_MASK`, or the derived broker hosts. The `latest` tag is
  the serious one — the 2026-07-29 session began with a base board that had **no
  image at all** after a reboot, and nothing in the evidence bundle would have
  revealed a silently different image. Also note `git_sha` records repo HEAD,
  not the script version, so working-tree edits are invisible.
- [ ] **RS-10.18 Post-activation 0x15/0x16 drift vs the ERP allowance.** The
  2026-07-29 ERP fix enforces `conducted <= allowance` for the two routes it
  set out to close: activation programs `min(configured, erp_max)` into the PA,
  and `CFG_KEY_TX_POWER_DBM` writes are capped. It does **not** make
  `CFG_KEY_ANTENNA_GAIN_DBI` (0x15) / `CFG_KEY_HW_CEILING_DBM` (0x16) writes
  re-clamp: those keys are sampled into the profile request only at
  `cfg_set(CFG_KEY_REG_PROFILE)`, so a host that declares 25 dBi *after*
  activation, without re-activating, leaves the enforced allowance derived from
  the older declaration. This is the documented pre-existing contract
  (`host_cfg_keys.h:25-31` — those keys are validator inputs, and the profile
  validator is the authoritative gate), not a regression, but it is a real gap
  between what an operator declares and what the PA is limited to.

  **Do NOT close it by recomputing the allowance from the live cfg table** —
  an adversarial review of the fix established that this is strictly worse.
  0x15/0x16 accept the full type range with no validator, so
  `power_clamp(30, hw=1, gain=30)` returns the 0 no-headroom sentinel; because
  the clamp sites are guarded `erp_max != 0U`, a host could write `0x16=1` and
  **disarm ERP enforcement entirely**, then write 0x01=17. Sourcing the ceiling
  from `s_active` is deliberate: it is the only state with a proven
  non-sentinel invariant, since `validate()` rejects NO_POWER_HEADROOM before
  `stage()` will store a request.

  The correct shape is therefore to *reject* rather than *skip*: make 0x15/0x16
  writes re-derive the allowance and refuse the write (or force re-staging)
  when it would fall to the sentinel, so the clamp can never be disarmed.
  Needs a decision on whether 0x15/0x16 should become re-staging triggers.
- [ ] **RS-10.17 Add an INFO-level link-margin line.** RSSI and SNR are
  published to `link_stats` on MQTT but only written to `rx_daemon.log` at
  DEBUG, so no archived run carries link margin. Every range test will want it,
  and it is the companion signal to the RS-10.2 coding-rate trigger. Small fix,
  do it before the first field run.

### Firmware Batch 1 status (2026-07-30): MERGED + ACCEPTED ON AIR

F6/F7/F8/F9 merged on PR #87 (`47cff1b7`) against the verified maps in
[`FIRMWARE_BATCH1_MAPS.md`](FIRMWARE_BATCH1_MAPS.md), host suites green
(27 bench targets, 1079 python). Flash session ran 2026-07-30; all five
acceptance steps passed — full record in
`bench-evidence/FW_BATCH1_acceptance_2026-07-30/RESULTS.md`:
1. [x] Flash H7 FIRST (relaxed RX_FRAME parser), then L072 — done in that
   order; Method-G rx_frame_count live throughout.
2. [x] Re-pushed `method_h_stage2_tx_probe_v2.py` to both X8s.
3. [x] FHSS two-board run: phase_telemetry valid=all, epoch exactly 1/10 s,
   slot_off 14–18 ms (= 12 ms designed head-start + honest delays)
   (verifies F7+F8).
4. [x] Forced 30 s silence: demotion, then resume at Δepoch=2 within one
   acquisition — impossible pre-F6 (verifies F6).
5. [x] flag=0 build: arming + profile switch clean, 0x1D/0x83 write
   FORBIDDEN via committed `f9_gate_probe.py`, 360 s soak (verifies F9).
   Default flipped to 0 on `post-batch1-cleanup` as the follow-up commit;
   bench builds now need `EXTRA_CFLAGS="-DHOST_ALLOW_REG_WRITE_DIAG=1"`.

### Post-Batch-1 cleanup (2026-08-01, branch `post-batch1-cleanup`)

- [x] **RS-5.8 budget decision + fix** — see the RS-5.8 closure above.
- [x] **F9 default flip** — `HOST_ALLOW_REG_WRITE_DIAG` now defaults 0 in
  `config.h` after the passed soak; boards currently run the flag=1 bench
  build (diag surface needed for bench work).
- [x] **F10 — `0x6C` CMD_OP_TILE_STALE end-to-end.** The measured-harmful
  reassembly-timeout keyframe self-heal (+1.88 pts loss, −16% frames, +31%
  timeouts) is now default-OFF (`LIFETRAC_KF_ON_REASM_TIMEOUT=0`); its
  legitimate job is covered by the receiver-driven stale-tile report:
  web_ui scans `Canvas.arrived_ms` every 3 s for tiles >20 s stale (horizon
  must exceed the encoder sweep rotation — a static-scene receiver cannot
  tell "static" from "lost" except via the sweep's periodic re-ship) and
  publishes a u16le base_seq + tile bitmap (14 B at 12×8 ≈ 15.4 ms on air,
  84× cheaper than the keyframe it replaces); image_rx_daemon radiates one
  copy per report (level-triggered, no retry); the tractor folds marks into
  the existing age-escalation by back-dating `tile_last_seq`, so repairs
  ride the next scheduled frame at zero extra image airtime. Keyframe
  requests remain for cold start / base_seq mismatch / mode change only.
  10 new tests; suite 1089/2446 subtests green.
- [x] **F10 VERIFIED ON AIR 2026-08-01** — full record in
  `bench-evidence/F10_tile_stale_acceptance_2026-08-01/RESULTS.md` (raw
  daemon logs in `radio_monitor_20260801_182119_0697e5dd/`). Camera feed,
  DTS profile 2, production web_ui scanning on the base board. All legs
  passed: cold-fill acceleration; zero false positives on a healthy link
  (threshold 30 s > the bench's 24 s sweep rotation); 18-frame timed
  outage repaired in 27 s with marks clearing 3–9 s after appearing (sweep
  counterfactual: up to 24 s/tile); repair-loss re-marks absorbed by the
  level-triggered design; `reassembler_timeouts=0`, no keyframe used for
  any tile repair. Also surfaced (recorded in RESULTS §6): a pre-existing
  `Canvas.apply` silent-desync bug (filed as its own task), the
  dual-broker retained-override trap (bench rule: clear retained control
  state on BOTH brokers between campaigns), and the deployment rule
  `LIFETRAC_TILE_STALE_AFTER_MS ≥ ~1.25 × n_tiles/(SWEEP_STEP × fps)`.
- [x] **F11 DONE + VERIFIED ON AIR 2026-08-02 (branch `f11-kf-on-seq-gap`)
  — web_ui's per-gap keyframe request demoted, default OFF.** The
  gap-tolerant apply requested a keyframe on EVERY base_seq gap, including
  a single lost delta frame; F10's stale reporting made it redundant.
  Implementation: structured causes on CanvasUpdate (`seq_gap`,
  `tile_error` — no reason-string matching), suppression only for
  pure-gap requests under `LIFETRAC_KF_ON_SEQ_GAP=0`; cold start, grid
  mismatch, and tile-decode errors always pass through. On-air A/B in
  `bench-evidence/F11_kf_on_gap_2026-08-02/RESULTS.md`: gate-off, 4
  induced gaps + 2 natural single-frame losses → 6 suppressions, ZERO
  keyframe requests, canvas fully healthy (short gaps re-swept below the
  stale horizon; gap stragglers repaired by 0x6C in 1–2 report periods);
  ungated cold-start request verified live mid-stream. Control = the F10
  surgical window (every gap requested, two keyframe trains granted).
  Default flipped to 0 after the pass, per the measure-then-flip
  protocol; `=1` restores the old behaviour.

### RS-11 — Next-session sequencing, and the one instrument that gates it (added 2026-07-29)

#### RS-11.0 Correction: where the dead time actually is

**A dead-time decomposition offered on 2026-07-29 was wrong and is retracted
here before it can propagate.** It derived "≈16 ms per fragment of unexplained
host scheduling" by dividing whole-run `util` by fragment count. That is the
same error RS-0.14 already caught and corrected (see "The gap geometry was
wrong by ~9x" in that section) — promoting a per-FRAME host-turnaround number
to a per-fragment radio window — committed again in a new form. Recording it because this repo has now been bitten twice by exactly
this arithmetic.

The measured truth, re-confirmed against today's C2b run
(`radio_monitor_20260729_104808_4d33b499`): the RX daemon's own `air_gap:` line
reports `dt_med=104908us len_med=247B`. Against a 255 B on-air ToA of
99.904 ms that is **5.00 ms of inter-fragment dead air** — matching the
previously recorded 4.87–5.01 ms across 8 runs and 6 SHAs. Not 16 ms, not
44 ms.

So the dead time is **not spread across fragments — it is concentrated in the
train boundary**, exactly as RS-0.14 found (242.6 ms every 1850 ms in the
record run; today's `dt_p95=219387us` is that boundary showing up in the tail).

Two consequences for what is worth doing next:

1. **The host-handoff lever is already built and already measured.** RS-3.10
   (cross-train prepare-ahead) shipped 2026-07-26 and replaced the ~44 ms
   accidental gap with `LIFETRAC_TRAIN_GAP_MS` (default 40) spent actively
   listening inside `_drain_rx_frames`. It was null on goodput *by
   construction*, because the designed 40 ms ≈ the accidental 44 ms it
   replaced. There is no hidden 15% sitting in the host path.
2. **What remains is the gap-tuning policy trade, and RS-3.10 already owns
   it**: 40 → 15 ms is worth roughly +7–8% goodput against a narrower command
   window. That A/B was queued for "the next session" on 2026-07-26 and has
   still not run. It is the actual throughput item, and it is a *policy*
   decision, not an optimisation — see RS-11.2.

#### RS-11.1 The instrument is contaminated — fix this first, it unblocks three things

- [x] **RS-11.1 Log the received fragment index alongside the air-gap sample —
  DONE 2026-07-29** (`image_rx_daemon.py`; `air_gap_by_class` + `lost_frag_idx`
  log lines, 15 unit tests). First run measured the train boundary cleanly for
  the first time (**213.9 ms** median, vs 40 ms of designed `TRAIN_GAP_MS` — so
  ~174 ms is host turnaround prepare-ahead is not hiding) and confirmed the
  contamination it was built to remove: `post_loss` gaps sit at 210.3 ms and
  boundaries at 213.9 ms, 4 ms apart, and 65 of 220 oversized samples (30%) were
  losses masquerading as boundaries. It also closed the F4 gate — see RS-10.1.
  Original description follows.

- [x] **RS-11.1 (original) Log the received fragment index alongside the air-gap sample.**
  The `air_gap` histogram cannot currently distinguish a **train boundary**
  from a **lost fragment**, because both produce an oversized inter-arrival
  gap: a single loss makes the next observed Δt ≈ 2× ToA ≈ 200 ms, landing in
  the same `<200`/`<400` buckets as a real boundary. At today's ~3.4% fragment
  loss over ~1900 fragments that is ~60 contaminating samples, and C2b's
  histogram shows 17 samples above the 120 ms bucket where only ~6 train
  boundaries should exist. **Every boundary-size number derived from this
  histogram is therefore an upper bound, not a measurement.**

  The fix is small and entirely host-side: the reassembler already knows which
  indices arrived and which are missing (`image_pipeline/reassemble.py:127`
  computes exactly that for parity reconstruction) — it simply never logs it.
  Emit the fragment index with each gap sample, then a gap is attributable.

  This one change unblocks three separate questions:
  - **(a) Sizes the train boundary honestly** — the input to RS-3.10's gap
    tuning. Right now we would be tuning against a contaminated number.
  - **(b) Answers whether the 3.55% loss floor clusters at fragment index 0**
    of each train. That is the RXCONT re-arm-gap hypothesis, and it is
    currently assumed rather than shown.
  - **(c) Gates F4 (settable preamble).** F4 is the proposed fix for the
    readiness floor, but if the missing indices turn out uniformly distributed
    rather than boundary-clustered, preamble is the wrong target and a firmware
    cycle would be spent for nothing. **Do not flash F4 before (b) answers.**

  No firmware required. This is the cheapest high-value item on the list.

#### RS-11.2 Then the gap-tuning A/B — as a policy decision, not a tweak

- [x] **RS-11.2 Gap sweep DONE 2026-07-30 — the trade dissolved; keep 40 ms.**
  Six saturated runs (15/40/80 ms, n=2 each, smooth pacing): goodput flat
  1977-2001 B/s, delivery at ceiling everywhere. Under smooth pacing the
  transmitter is pacing-limited, not gap-limited, so the +7-8% estimate (made
  against the bucket) no longer applies. Headline side-result: pooled
  single-copy in-stream command delivery is **628/629 = 99.8%** vs 91.1% under
  the bucket — smooth pacing's 17 ms inter-fragment gaps exceed the 10.3 ms
  command ToA, so every gap is now a command slot. Firmware Batch 2 (the TDMA
  slot) is hereby demoted from prerequisite to optimisation (+0.2 points
  measured ceiling); Batch 1 unaffected. Evidence: L-series in
  [`bench-evidence/RS_11_1_loss_attribution_2026-07-29/RESULTS.md`](bench-evidence/RS_11_1_loss_attribution_2026-07-29/RESULTS.md).
  Original item follows.

- [x] **RS-11.2 (original) Run RS-3.10's queued gap sweep with the new evidence in hand.**
  `LIFETRAC_TRAIN_GAP_MS` 40 → 25 → 15 → 60, at the pinned operating point
  (v3 / DTS / 3000 B / `ProbeEcho 0` / `KfRequestDisable 1`), n=2 per point
  because the run-to-run spread is 0.52 points (§7.3 of the 07-29 results).

  **The reason to re-run it now rather than in 2026-07-26's terms: the trade's
  exchange rate changed today.** The 40 ms default was chosen when forward
  command delivery was believed to be 53–57%. That figure was depressed by our
  own ack traffic; with echoes off it is **91.1% [85.8, 96.4]**, and at
  p = 0.911 two copies give 99.2%. So the command window may be substantially
  over-provisioned, and airtime bought back from it is now much cheaper in
  delivery terms than it looked. Score both axes in the same run — goodput
  *and* tractor-side probe delivery — or the trade cannot be evaluated.

  Pass criterion is a decision, not a number: pick the gap that holds two-copy
  command delivery ≥99% while maximising goodput, and record the chosen point
  in `CONTROL_PLANE_DESIGN.md` as a policy with its evidence.

#### RS-11.4 Why does loss rise with position inside a train? (opened 2026-07-29)

- [x] **RS-11.4 CLOSED 2026-08-02 — question mooted by re-baseline; new
  dominant mechanism found.** The prescribed train-length sweep ran
  (3000/1500/750 B, n=2, `bench-evidence/RS_11_4_train_length_sweep_2026-08-02/RESULTS.md`):
  the D1 in-train index gradient is GONE under smooth pacing (in-train
  attributed loss 67 → 2–8/run) — the cumulative mechanism was the
  token bucket, fixed 2026-07-30 before this sweep ran. The remaining
  dominant loss is a **per-train-boundary event** (~0.20–0.25
  events/boundary, ~1.3–1.8 fragments each): raw loss scales INVERSELY
  with train length (4.9% at 13-frag → 10% at 4-frag) and times out
  23–34% of trains. **Correction, same session:** an initial read of
  "2–8 attributed vs 118–190 raw" was an ANALYSIS error (the
  `lost_frag_idx` histogram resets every 10 s window; summing windows the
  instrument attributes 68–143 ≈ 55–75% of raw, residual ~40–60/run).
  The corrected per-index histograms localize the boundary event to the
  **SECOND-TO-LAST fragment of the train at every train length** (30% /
  50% / 75% of attributed loss at 13/7/4-frag; index 0 near-baseline —
  RX-re-arm-at-start is dead). TX_DONE + synth size-mix accounting shows
  the tractor radiated everything, and 17 command TXs/run can't explain
  50–105 penultimate losses — the drop is base-side or never-demodulated.
  Also: retained 0x63 pending-ack retries on ack-less benches are
  BOUNDED — 17 attempts in ~10 s then an explicit GAVE UP (a first
  "radiates forever" read was an averaging artifact, corrected on
  review). Stop quoting the ~3.5% floor; the real cost is 11–18% of
  trains losing their penultimate fragment. Follow-up is RS-11.5.
- [x] **RS-11.5 CLOSED 2026-08-02 — root cause: noise-floor corruption
  on the antenna-less bench link.** The leg-G corrupt-reception capture
  (RX_CRC_DUMP_URC, both boards flashed) measured the truth directly:
  our fragments arrive at **−97 dBm mean / ~0–6 dB SNR** (the bench
  deliberately runs with no antennas — HIL_RUNBOOK) and the ~4% loss is
  ordinary noise-floor single-bit corruption ("WEBP"→"WMBP"-class
  flips, uniform across positions). Firmware, daemons, and protocol
  each exonerated by direct measurement en route (legs A–G; the
  penultimate "position lock" was an attribution-observability
  artifact — dump-level truth is uniform). Fix = the pending ANTENNA
  installation; after it, re-run one 300 s leg and re-baseline (expect
  ≪1%). Until then: bench numbers carry ~4% inherent fragment loss;
  RS-4.1 parity is the interim software mitigation if needed; CR-4/5
  revisit resolved (bench regime, not field signal). Diagnostic
  instrumentation retained: TX FIFO readback, RX_CRC_DUMP_URC,
  RXCONT_ARM + TX_POWER_DBM knobs, stats probe. Full record:
  `bench-evidence/RS_11_4_train_length_sweep_2026-08-02/RESULTS.md`.
- [x] **RS-11.6 LEG 1 DONE 2026-08-16 — Taoglas swap is a NULL; the
  residual floor is INTERFERENCE, not link margin.**
  (`bench-evidence/RS_11_6_antenna_swap_2026-08-16/RESULTS.md`, archive
  `radio_monitor_20260816_122735_9c891670`.) Taoglas TD.95.6H31 blades
  installed on both carriers, swapped in place, operating point
  identical to leg H: loss 5.9% vs 5.4%, corrupt RSSI −65.8 vs −64.3 —
  indistinguishable. **The 868-vs-915 detuning was never the limiter.**
  The new `rx_rf` healthy-frame instrument then produced the decisive
  measurement: healthy frames arrive at **−69 dBm / +5.0 dB SNR**,
  corrupt frames at **−65.8 dBm / +0.3 dB SNR** — i.e. corrupt packets
  are ~3 dB STRONGER but ~5 dB WORSE in SNR (one capture at −43 dBm /
  −10.8 dB). Path loss cannot do that; a second emitter adding energy
  during reception can. This explains every null in RS-11.5 (TX power,
  switch fix beyond its +33 dB, antenna tuning): none of them change an
  interferer.
- [x] **RS-11.6 item 1 DONE 2026-08-16 — the interferer has a HARD 7.085 s
  CADENCE.** Desk analysis, no bench time
  (`bench-evidence/RS_11_6_temporal_2026-08-16/RESULTS.md`, tool
  `tools/crc_dump_temporal.py`, tracking issue #98). Swept all five
  archives carrying `crc_dump` (429 captures, not just leg 1's 86 — the
  instrument shipped 2026-08-02). Selecting the captures that are BOTH
  stronger than their run's RSSI reference AND below −5 dB SNR
  (reference = the rx_rf healthy median for leg 1, the only archive
  carrying that instrument; the four earlier archives fall back to their
  corrupt-capture median — correction per PR #99 review, the first wording
  said "healthy median" for all five) isolates
  the interferer population, and its arrival times fit a fixed grid:
  **7.0842 s** (`…0802_172500`, R=0.986) and **7.0853 s**
  (`…0816_122735`, R=0.987) — agreement to 16 ppm across runs **14 days
  apart**, every event within 0.076 of an integer cycle. Also present
  pre-RF-switch-fix (`…0802_132817`, 7.1447 s), so it predates and
  survives that fix. SNR signature stable at −10.0/−10.8/−10.8 dB.
  **Not bursty** — Fano 0.68–1.04 and CV 0.79, i.e. UNDER-dispersed,
  which is duty-cycled-emitter behaviour. **Self-interference ruled out
  in all five runs**: the base sends its commands in the first 10 s
  window and nothing for the remaining ~290 s while corruption
  continues. **Not locked to any cadence of ours** (fragment ToA, slot,
  synth frame, train boundary, stats window all null). Two corrections
  to the leg-1 record go with this: (a) the −65.8 dBm corrupt mean pools
  four regimes — warm-up, bulk, noise-floor tail, and the interferer at
  −43…−47 dBm; the interferer sits ~26 dB above the healthy median, not
  3 dB; (b) the first ~60 s of every run is a warm-up regime that no
  prior analysis excluded. Methodological note recorded in-document: an
  initial whole-population "best period 3.5458 s" was a RENEWAL
  ARTIFACT (a fold scan peaks at ~the mean inter-arrival with no clock
  present) and is retracted — the shuffled-interval null that catches it
  is now part of the tool.
- [x] **RS-12 CLOSED (search phase) 2026-08-17 — mechanism found, host fix
  validated, bench floor 5.9% → 0.9% (leg L, single post-fix
  strict-hold verification leg — see the precision note below).** The penultimate-fragment loss was
  an L072 URC-overwrite race: the SHORT final fragment (~36 B remainder,
  ~20 ms ToA) rides fire-on-TX_DONE ~42 ms behind the penultimate, giving
  its 255 B URC a 2.8× tighter emission deadline; misses are silently
  overwritten (no counter). Fix: `-NoParkLast 1` +
  `LIFETRAC_NO_PARK_LAST_GAP_MS=80` (strict hold, falls through to the
  event body so commands keep flowing — PR #108 review catch).
  Confirmed, with the arms stated precisely (review catch, PR #109):
  plain hold n=3 interleaved (1.8±0.2 vs ctrl 3.3±0.1); strict hold has
  ONE leg per build — leg K 1.5%/32 timeouts pre-fix, post-fix
  verification leg L **0.9% / timeouts 22 / published 154, campaign
  bests** (archive `radio_monitor_20260817_195107_dde2c8a7`, recorded
  in RS_12_noparklast_ab_2026-08-17/RESULTS.md §6 addendum); cost ~−6%
  offered (tuning headroom recorded). ENV-GATED, not default: command-plane
  interaction has zero bench exercise with live mid-train traffic.
  **Update 2026-08-22 (RS-3.3 leg 3): first live-traffic exercise — 11
  injected REQ_KEYFRAME landed in-leg (22 ×2-copy receptions; the
  injector emitted 12 of 24 configured before teardown stopped it — 1
  post-leg, 12 never sent) dispatched during active image TX, loss
  0.2%.
  Bounded twice: trains were 1–2 fragments, so the strictly-MID-TRAIN
  arrival case is still thin; and the hold setting is
  transcript-attested, not archive-recorded (params/daemon-log
  instrumentation added in PR #111). The motion leg on the instrumented
  build is the remaining gate before any default-flip discussion.**
  **Update 2026-09-07 — DEFAULT-FLIP DECISION: DO NOT FLIP (for now).**
  Three sessions of live evidence since: (a) 2026-08-24 paired legs
  (`RS_12_instrumentation_verify_2026-08-24/`, PR #112) — the archive
  now records the hold and the mechanism flips WITH it: no_park_last=1
  → loss 1.5 %/penultimate 6 %; =0 → 3.3 %/35 %. Transcript attestation
  retired. (b) 2026-09-06 motion leg (`RS_3_3_motion_leg_2026-09-06/`,
  PR #114): camera + moving scene + 104 live commands, loss 0.3 %,
  0 timeouts, 49 short-final trains all delivered. (c) 2026-09-07
  long-train attempt (`RS_3_3_long_train_leg_2026-09-07/`, PR #114):
  145 live commands (102 TILE_STALE + 43 kf) → **loss 4.1 %, 14
  timeouts, lost index = penultimate-of-two in 12/14, RF corruption
  unchanged (9 dumps), and 16 corrupt-capture URCs missing** — the
  RS-12 overwrite signature reappearing DESPITE the hold's 206 ms
  spacing. Reading: **URC-path contention from command/ack URCs — a
  second writer to the single pending-URC slot that the hold cannot
  address.** n=1, direction strong. The hold fixes the ride; only the
  firmware fix (double-buffered URC path / min inter-fire spacing)
  fixes both writers, and the flash session's `rx_urc_lost` counter
  discriminates them. The flash session is therefore now the decisive
  item, not a confirmation.
  REMAINING → flash session (see RS-12.9): rx_urc_lost counter
  (prediction is binary: ==0 strict-hold, ≈timeouts control) + real fix
  (double-buffer the URC path or firmware min inter-fire spacing).
  **CLOSURE 2026-09-12 (flash session + evening gate; see RS-12.9's two
  session outcome blocks and RS-12.10/11/13):** the flash session found
  NO second writer (`rx_urc_lost` 5/1/6, `rx_pretx_drained` 0 across three
  legs) — the URC path was never the loss site and the double-buffer idea
  is withdrawn. The camera-path loss (this entry's 09-07 4.1 %) was the
  base deafening itself: the rx daemon's idle drain fired on its 0.25 s
  poll timeout right where the next train's first fragment lands. Fixed on
  the host (RS-12.11, PR #118): 3.1 % → 1.0 %, first-of-two losses 14 → 0.
  The synth-train penultimate-of-13 lock remains a separate, no-hold-only
  effect: not FIFO coalescing (`rx_fifo_skip` 0 vs 29, RS-12.10), not
  base-TX-coincident; the hold removes it (RS-12.13 makes the hold
  length-conditional so it costs the camera path nothing).
  Evidence: bench-evidence/RS_12_bulk_floor_2026-08-16 (full search
  narrative incl. both recorded wrong turns),
  RS_12_depth_ab_2026-08-17, RS_12_noparklast_ab_2026-08-17. Original
  opening entry follows.
- [x] **RS-12 (original opening entry) — the clustered bulk loss floor
  (campaign opened 2026-08-16,
  issue #107). SUPERSEDED — kept for the record only; see the CLOSED
  entry above. ⚠️ WORDING SUPERSEDED (review catch, PR #108): the
  "NEVER-DEMODULATED" phrasing below reflects the opening desk finding
  and was overturned by the final mechanism — the radio DOES demodulate
  the penultimate (full ToA at TX, rx_ok counts it); its URC is then
  silently overwritten when the short final fragment rides fire-on-
  TX_DONE 42 ms behind it. Mechanism + validated fix (NoParkLast):
  bench-evidence/RS_12_bulk_floor_2026-08-16 §7 and
  RS_12_noparklast_ab_2026-08-17. Loss floor now 1.5%.** With the interferers escaped (902.5 MHz), the remaining
  ~3.3 % is the RS-11.4 clustered process. **Opening desk finding: the
  penultimate losses are NEVER-DEMODULATED, not corrupted** — at 902.5,
  corrupt captures with readable frag headers are ~uniform across indices
  (idx-11 = 9 % ≈ 1/13) while attributed losses concentrate at idx-11
  (35 %). Combined with the RS-11.5 exonerations (TX FIFO readback clean,
  receiver-side by role swap, power-independent) the target is: a
  base-board receiver-deafness mechanism, phase-locked to the
  second-to-last fragment, invisible to the crc_dump instrument. Plan in
  #107: n=2 @ 902.5 → train-length sweep @ 902.5 → stats-probe deltas
  (incl. the never-read tx_done_early counter) → software-only
  activity-modulation legs (ethernet flood on the gigabit-marginal base
  cable, USB, CPU) → hands only after the coupling path is named.
#### RS-12.9 — next-session sequencing (written 2026-08-17 at shutdown)

**SESSION 2026-09-12 OUTCOME — FLASH SESSION FLOWN (PR #116 firmware on
BOTH boards, bench build `-DHOST_ALLOW_REG_WRITE_DIAG=1`; evidence
`bench-evidence/RS_12_urc_counters_flash_session_2026-09-12/`).** Three
pre-registered legs, base brackets: A synth/no-hold 3.2 % loss, 57
timeouts, penultimate-of-13 35 %, **`rx_urc_lost`=5, `rx_pretx_drained`=0**;
B synth/hold 1.5 %, penultimate 3 %, **1 / 0**; C camera+injector/hold
4.8 %, 25 losses all idx-0-of-2, **6 / 0**. Predictions A and C FAILED,
B passed trivially: the two instrumented URC-path sites carry none of
the loss and the drain-before-TX guard never fired. **New join
(`tools/rs12_deaf_join.py`, lost fragment vs nearest base command TX,
tractor TX_DONE confirmed for every lost fragment): leg C 21/25 lost
within ±150 ms AFTER a base TX (10.7× baseline), 09-07 leg 12/16 (8.7×)
→ the 09-07 4.1 % is BASE COMMAND-PLANE DEAFNESS (M2), not URC
contention — reading withdrawn.** Leg A's penultimate-of-13 lock (M1) is
NOT base-TX-coincident (0/10) and is removed by the hold; its site is
still uninstrumented because the edge counter is structurally blind:
`rx_service` clears RegIrqFlags AFTER the FIFO read, DIO0 is level-held,
a second RxDone in the same pass makes no edge, and FifoRxCurrentAddr
then yields the LAST packet (the final) — the penultimate vanishes. →
RS-12.10 below. NO_PARK_LAST default: STILL do not flip. Bench facts:
the committed production L072 binary refuses `-ForceFrfHz` /
channel_survey (F9 gate, `HOST_ALLOW_REG_WRITE_DIAG=0`) — bench legs
need the bench build on BOTH boards; the X8 WDOG is armed by u-boot
(60 s, PMIC reset), closing /dev/watchdog0 without 'V' reboots the board
(tractor, 5.10 kernel), and re-inserting x8h7_drv after openocd OOPSes
the base 6.1 kernel — flash pipeline now `REVIVE_MODE=reboot` (reset
run, magic close, deliberate reboot; /tmp re-push + tractor-camera stop
afterwards). 927.5 clean again (0 hot / −94). Radios parked after.

**SESSION 2026-09-12 (evening) OUTCOME — RS-12.11 + RS-4.15 GATE PASSED, RS-12.10 FLOWN
(PRs #117 firmware, #118 host; evidence `bench-evidence/RS_12_11_command_timing_2026-09-12/`).**
The camera-path loss is the base deafening itself: the rx daemon's idle-link
drain fired on its 0.25 s poll timeout, 250–300 ms after the last fragment,
exactly where the next 2-frag train's first fragment is due (82 of 145
commands in the control leg), and a 100 ms fragment overlapping the TX deaf
window is not demodulated. Fix (RS-12.11, `cmd_timing.py`): idle drain only
after 1.5 s of quiet (`LIFETRAC_IDLE_DRAIN_QUIET_S`), aligned pump also opens
on a train's last-index fragment. RS-4.15: stale horizon = max(20 s, 1.5 × the
slowest recent tile-refresh interval) capped 120 s + 10 s repeat guard.
Gate legs (camera + kf_inject 15 20, hold): control D 3.1 % / 15 timeouts /
14 of 15 losses first-of-two / 102 TILE_STALE; fix E **1.0 % / 2 timeouts / 0
first-of-two / 13 TILE_STALE**, 609 vs 578 frames delivered, idle drain held
603 times. NO_PARK_LAST default still not flipped (both legs under the hold;
the hold was never the camera-path defect). RS-12.10 counters flown but the
first bench build had a serializer slip (fields shifted one slot; fixed with
a producer-side layout test `check-stats-layout`); the corrected build's
`tx_deaf_*` / `rx_fifo_skip` readings are in the RS-12.10 section of the
evidence. Both boards on the RS-12.10 bench build; radios parked after.

**SESSION 2026-09-12 (night) OUTCOME — RS-12.14 GATE FLOWN (leg J), BENCH QUIESCED.**
Leg J (profile 1, keyframes on + injector, mitigated daemon): sends 281 → 65,
loss 62.8 → 38.8 %, published 226 → 365 — a strict improvement that does NOT
meet the 2 % gate; the follower still lost lock 4× (7–29 s), each 1–2 s after
a command the tractor received ⇒ RS-12.15 sharpened to FHSS clock authority
(firmware, next flash session). PR #121 (host mitigation + evidence, CI
green) open — merge decision with the operator. Evidence
`bench-evidence/RS_12_14_keyframe_storm_2026-09-12/` (RESULTS.md carries the
quiesce table). **Bench left QUIESCED 23:55 UTC:** Linux up on both boards,
radios `PARK_OK 0x80` both (`night_park_*.txt`), no UART holders,
`bench_webui` stopped and removed (8090 closed), tractor
`lifetrac-camera.service` inactive, base mosquitto left up, /tmp tooling
intact. Both L072s still carry the RS-12.10 BENCH build (e8ad8424…), not the
production binary — reflash before any field use. Tractor clock is unsynced
(reads Aug 30). Resume = run the harness (no unpark step); nothing radio-side
without a fresh GO. Queue: (1) RS-12.15 firmware (clock authority + tractor
RX slot follow) = flash session; (2) RS-3.11 encoder decision; (3) hail
candidates 926.75 / 925.25; (4) emitter hunt; (5) PM-1.

**RADIO TESTING PLAN 2026-09-15 (written 2026-09-14 at shutdown).**
State: both L072s run the FLOWN v2 bench build `5a160e4a`, radios `PARK_OK
0x80`; the PR-head bench build `0c1bb0a9` and the old RS-12.10 `e8ad8424`
are staged in `/tmp/lifetrac_p0c` on both boards (tmpfs — gone if a board
reboots; re-push per `firmware/x8_lora_bootloader_helper/bench_tools/BENCH_RUNBOOK.md`);
base image = main `3a0cb524` (behind both PRs). PRs #125 (firmware) and
#124 (host) are green and mergeable — **merge first**, #125 then #124; both
edit TODO.md, so merge main into the flight branch before #124 if it
conflicts. Every leg needs GO; radios stay parked between legs.
  1. ~~Confirmation leg on `0c1bb0a9`~~ **DONE 2026-09-15 (leg U).** Both boards
     flashed to the shipped build, same camera workload as leg T: **537 frames
     published over 268 s (2.00 fps) vs leg T's 477, ZERO lock-loss gaps**, air
     loss 10.5 % (674 fragments sent → 603 decoded; first quoted 11.1 % against
     `radio_tx_ok` 678, which counts the command plane too), tractor
     `clk_demotion_kept`=5 / `reset`=0 / `tx_first_anchor`=1, and the **first
     `fhss_dec_rej_locked_out` ever captured on air (1)**. The flown-vs-shipped gap
     is closed; no further leg needed for #125. NOTE: the leg report first printed
     "99.8 % loss / published=1" — an artifact of the daemon stats thread crashing
     1 frame in (RS-12.17), not a result. Evidence: RESULTS.md "Leg U" section.
  2. **Deploy the merged base tree** (recipe in the runbook) so the base's
     daemons carry the shared gate without the harness push.
  3. **RS-12.16 items 1–3 implemented + SIL green before the bench**, then
     RS-1.4 live: selector = Auto, force loss, watch DTS→FHSS inside the
     dead-air window and the promote-back after 60 s healthy.
  4. **Residual 20.9 % (first quoted 20.7 %) on the camera keyframe
     storm** (leg T): analysis first — train length vs the profile-1
     slot budget, command load — no code until the mechanism is named.
  Prep every session: camera aimed at the screen (two `/dev/video1` frames 1 s apart must
  differ), moving content in a normal browser window with the player fullscreen (Esc leaves it; never
  `firefox --kiosk`, BENCH_RUNBOOK prep 7; was: via Firefox kiosk, since banned), stop `lifetrac-camera.service` +
  `docker stop tractor-camera`, clear retained on the base broker, `rs115` pre-brackets
  both boards, re-push `/tmp/lifetrac_strict` + `/tmp/lifetrac_p0c` after ANY reboot.

- [ ] **RS-12.16 — Auto radio-profile policy is blind to the failures we
  measured (added 2026-09-14, from the RS-12.15 camera A/B).**
  `web_ui.AutoRadioPolicy` judges the link from link_stats sample age (≤ 20 s)
  and reassembler timeouts (≤ 2.5 per 10 s). Replayed against leg S (old fw,
  camera, 40.2 % loss (first quoted 39.0 %), lock-loss blackouts of 53.2 s +
  21.9 s): peak timeout rate 1.0 per 10 s, sample age never stale (the daemon
  publishes zero-samples through dead air) → the policy would have read the
  whole leg HEALTHY. Timeouts are a weak signal with parity + the 09-12 stale
  horizon: lost frames produce silence, not timeouts. Also: before PR #125
  the policy's fallback (DTS→FHSS) was the BROKEN profile; on v2 it is sound
  (leg T: 0 gaps on the same workload). Own branch after #125/#124 merge;
  SIL in `test_web_ui_radio_profile.py`.
  1. **Dead-air input** (web_ui only): `rx_frames_seen` not advancing for
     ~10 s AFTER the link was streaming within the last 60 s → unhealthy.
     Normal fragment gaps < 1 s, lock losses 20–53 s; the "was streaming"
     gate keeps an idle tractor from flapping the profile.
  2. **Loss-rate input** (small daemon change): the reassembler knows
     fragments expected per frame (header total) → publish a rolling
     missing/expected in link_stats, so a 20 % link is visible, not just a
     dead one.
  3. **Keep the timeout input** — it still covers its own failure mode.
  4. **RS-1.4 live validation** with the new inputs (plan item 3 above).
  Manual selector: no change needed — ids, labels (FHSS 50ch BW250 / DTS
  BW500 / bench 915) and the two-phase switch are unchanged; #124's gate
  work is transparent to the UI.

- [x] **RS-12.17 — `_stats_worker` dies mid-leg on a `None` gap-sample list
  (found 2026-09-15 during leg U; FIXED in PR #126, `52ac74f3`: the by-class block now sits inside `if samples:`, SIL `base_station/tests/test_air_gap_by_class_sil.py`).** `image_rx_daemon.py:1723` takes
  `samples = getattr(self, "_gap_samples", None)` and guards the air-gap
  block with `if samples:`, but the RS-11.1 `air_gap_by_class` block
  (~:1798) reuses `samples` while sitting **inside the phase-telemetry
  `if`** — so any window with phase telemetry and no gap samples raises
  `TypeError: 'NoneType' object is not iterable` and kills the thread.
  Leg U lost it one frame in: no further `stats:` lines for the rest of the
  leg, and because `rs12_leg_report` reads every figure off the LAST
  `stats:` line it reported "99.8 % loss, published=1" for a leg that
  published 537 frames — a false catastrophe on the campaign's headline
  metric. Blast radius is the stats line only: `_link_stats_worker` is a
  separate thread, so link_stats (and the auto-profile input) kept flowing.
  Fix: move the `by_class` block inside `if samples:` where its own comment
  says it belongs, plus a SIL case driving `_stats_worker` with phase
  telemetry and an empty/None sample list. Pre-existing (`base_station/` is
  byte-identical between the leg T and leg U commits), so it is NOT a
  regression from RS-12.15. `rs12_leg_report` already hardened: it detects
  the dead thread and prints log-derived counts instead (2026-09-15).

- [x] **RS-12.18 — Auto policy never learned the daemon reverted a switch
  (leg V 2026-09-15; FIXED on PR #127).** The daemon reverts on its own (no
  tractor ACK in 12 s, or no frames on the new profile in 45 s); the policy
  believed FHSS for 63 s while the link was on DTS, so a bad link in that
  window would have met no action. `AutoRadioPolicy.observe_active()` now
  re-syncs from `link_stats.radio_profile` after a 20 s sustained
  disagreement (longer than the phase-A handshake) and treats the revert as
  a switch for hysteresis. 3 SIL cases.

- [ ] **RS-12.19 — the 45 s profile-switch proof-of-life window races the
  outage that triggered the switch (leg V).** Auto degrades to FHSS BECAUSE
  frames stopped, and the base's follower needs 20–30 s of frames to lock —
  so `PROFILE_REVERT_TIMEOUT_S` (45 s from the switch) can fire before FHSS
  ever gets a frame. **Correction (PR #127 review):** the leg V pause was
  requested as 30 s but actually lasted 44.6 s (20:51:15.4 → 20:52:00.0):
  the watcher's sampling loop added ~2.4 s of SSH latency to every 5 s
  tick. Only ~13.5 s of FHSS traffic fell inside the 45 s window; a true
  30 s pause would have left ~28 s, and whether that suffices for follower
  lock (20–30 s) is UNDETERMINED. On this leg the instrument artifact is
  the dominant cause of the phase-B failure, so RS-12.19 is a hypothesis,
  not a finding. Both sides still reverted within ~1 s of each other (the
  base no-frames and tractor no-CONF timers both start at the switch), so
  convergence was clean. Options: start the window from the first frame
  ATTEMPT on the new profile, or lengthen it when the switch was
  auto-triggered by dead air. Needs a leg with a DEADLINE-scheduled pause
  (<= 15 s, unpause independent of any sampling loop) to separate the
  artifact from the design limit.

- [ ] **RS-12.20 — the loss-rate input is blind to whole-frame loss (leg V).**
  The reassembler booked 0 missing of 385 expected while the harness measured
  26.6 % fragment loss: a single-fragment frame that never arrives never opens
  a partial, so nothing is booked. `frags_missing` measures unrecovered
  INTRA-frame loss on multi-fragment traffic only. Complementary signal: a
  `frag_seq` gap detector (missing sequence numbers between arrivals) — the
  RS-11.1 `lost_frag_idx` instrument already does this per window but resets;
  make a monotonic variant and feed it to the policy alongside frags_missing.
  Operator note (also from leg V): selecting Auto with no daemon running
  pins FHSS within 60 s under the existing stale-link rule — arm Auto after
  the daemons are up, and disarm to a concrete profile at session end.

- [ ] **RS-12.21 — the bench park is not a persistent off state without
  firmware support (PR #125 review, 2026-09-15).** `radio_park.py` writes
  STANDBY→SLEEP through the diag register path and reads back 0x80, but
  the firmware's scan walker (`scan_dispatch_action` ADVANCE_CHANNEL), γ-1
  retune (`sx1276_rx_tick`) and slot follower (`sx1276_rx_slot_follow`,
  LOCKED only) all call `sx1276_rx_arm()` and re-arm RXCONT after the write
  — receive-only, no emissions, but the readback is transient and the
  runbook called it authoritative. Empirically the park has held (both
  boards read 0x80 one hour after the post-leg-V park) because it is issued
  after the daemons are down and the scan SM has exhausted into FAILED
  (absorbing: 500 ms/channel, hard FAIL at 30 s per attempt, 3 retries ⇒
  up to ~2 min). Done 2026-09-15: `radio_park.py` re-reads after a 1.5 s
  settle and prints PARK_OK only if still asleep (else PARK_TRANSIENT,
  exit 5); the runbook states the real contract and requires a read-only
  `radio_state.py` re-check. TODO: a firmware park command — host opcode
  setting a `host_parked` flag that gates every arm path, puts the modem
  to SLEEP, cleared by a host RXCONT write (`sx1276_rx_note_external_arm`)
  or reset; host-check pinned; flashed and verified at a GO. Until then
  PARK_OK means "asleep now and nothing re-armed it", not "cannot wake". **Open, 2026-10-24 (FHSS leg 2b_f3, [RESULTS](bench-evidence/bench_session_2026-10-24/RESULTS.md), Anomalies): the base never LOCKED during a leg (counters); leading hypothesis (H1, unverified): its cold-start scan ran out into the same absorbing FAILED and the follower then never hopped.** Observed: its first frame came 138.0 s after its profile activation, past the 4 x 30 s scan budget (1 of 27 archived profile-1 legs past 120 s). The base heard 5 of the tractor's 606 frames, on channels consistent with a receiver parked on the walker's last channel and then on each PROBE's TX channel (44, 6, 6, 18, 18); by the firmware a follower in FAILED never hops (the slot follower needs LOCKED + an adopted grid, or originator authority). Base Δ`clk_demotion_reset` 0 and Δ`fhss_dec_aligned` 0 (never LOCKED); post `radio_state` 4 on both boards (2 on the other five legs); the tractor sent all 606 normally. The base's 0x0D faults are not logged (`image_rx_daemon.py` drops FAULT URCs), so the FAILED entry is inferred. SIL, 2026-10-24 (no radio): `check-rx-scan-failed-follower` (`firmware/murata_l072/bench/host_proto/rx_scan_failed_follower.c`, the real `sx1276_rx.c` / `sx1276_tx.c`, in `make check`) reproduces the mechanism under H1's premise (no frame for the 120 s budget) and pins it as a known defect: four 0x0D (sub 20 21 22 A3), FAILED, STANDBY on ch 9; then frames are adopted but never LOCK or hop, each later catch is on the previous PROBE's channel, never ALIGNED, ends in RX_CONT. That is a model, not a hardware observation: the base's faults are still unlogged. It also pins a tractor twin (RS-12.15): an originator in FAILED that adopts a command heard in a camera stall loses authority and self-follow for good. Walker model over the 27 legs: about 7-8 % per 2 fps one-fragment leg (4-10 % by leg), 21-31 % at 1 fps, under 1 % at 2.4+ TX/s; the base tick at 610-1400 ppm slow moves it by under 2 points; a six-leg 2 fps round loses a leg 34-40 % of the time (model output; the archive has 1 of 8 such legs). Options (a)-(d) with their SIL results, the 0x0D code collision and the HSI16 clock item: [FHSS_SCAN_FAILED_OPTIONS.md](firmware/murata_l072/FHSS_SCAN_FAILED_OPTIONS.md). Recommendation for the design owner: (b) + the loss-timer fix + a 2 s dwell, flashed with this row's park command (which (b) needs) and a new code for TX_FIFO_RB_MISMATCH; the fix and the dwell also change the tractor's RS-12.15 decay window (memo section 5). Next, no radio: log the base's FAULT URCs (0x0D decoded), the acquisition check in the leg report, a pass-rule clause for a leg whose base never locks. Radio only on a new GO (first: a forced-FAILED leg on main). **Built 2026-10-25; flashed on both boards and verified on the bench 2026-10-25** (the design owner's decision of 2026-10-24, [DECISIONS.md](DECISIONS.md) D-FHSS1: memo section 5 item 2, with the decay-window trade-off of item 3 accepted; branch `fhss-scan-recovery-2026-10-24`): scan option (b) + L + d2; this row's firmware park command, `HOST_TYPE_RADIO_PARK_REQ` 0x04 answered by `RADIO_PARK_URC` 0x84 {status 0 PARKED / 1 already / 2 refused, RegOpMode} (a `host_parked` flag gates every RX arm path and SLEEPs the modem; a host raw RXCONT, a profile activation or a reset ends it; a TX_FRAME_REQ while parked gets ERR_PROTO; VER/READY capability bit 7); and the 0x0D split (TX_FIFO_RB_MISMATCH on 0x0F, a compile-time duplicate check of the fault codes). `HOST_PROTOCOL_VER` / `HOST_WIRE_SCHEMA_VER` unchanged: additive changes (host_types.h). Pinned by `check-radio-park`, `check-rx-scan-failed-follower` and `check-rx-reverse-delivery`; host side `radio_park.py` (the firmware path by the VER bit, a 2.5 s settle) and `rs12_leg_report.py` / `rs13_probe_score.py` (`--scan-image`: on this image a final 0x0D is a 30 s report). Bench `0daae27978089eb97ab35c18718b62b0`, production `2c5e055abff95126309a62409fafc654`, 25 324 B each (the same from a clean copy of the tree and after `mingw32-make clean`). **Flashed and verified 2026-10-25** on the operator's GO by memo section 6.1 ([RESULTS](bench-evidence/bench_session_2026-10-25/RESULTS.md)): tractor then base with `flash_l072.sh`, `Verify OK` and `flash_rc=0` on both; `radio_park.py` `PARK_OK` with `cap_bitmap` 0x000000FF, `path` firmware, PARKED on both, still 0x80 at the check-only 2 min 52 s later. R1 (2c_r1, a 300 s cold-start leg): base `cap=0x000000FF`, ACQUIRED 11.0 s after its profile-1 activation (599 of 609 fragments), no 0x0D or 0x0F line on either board during the leg, Δ`tx_fifo_rb_bad` 0, PROBE 204/204; the leg-end firmware park still read 0x80 2 min 11-16 s later with profile 1 active, so the park gate holds (a post-bracket probe caught the tractor's scan sending a final 0x0D 5 s before that park). R2 (2c_r2, the leg-X shape, 480 s): tractor 0x0D `name=RX_SCAN_FAILED` sub 0x00/0x01/0x02/0x83 at L072 uptime 33.6/63.6/93.6/123.7 s, `-InjectOn fault:0x0D:final` fired on the 0x83 line only, 93/95 base commands heard in scan FAILED; parks held (0x80 at 15:02:35Z / 15:02:55Z). Both boards now run bench `0daae279`; the flown `e083ae46` copy is the rollback image. The leg-6 defect (a follower stranded in an absorbing FAILED) is fixed in the firmware; T2 (ten 180 s cold-start legs) flew 2026-10-25 and passed ([RESULTS](bench-evidence/bench_session_2026-10-25_t2/RESULTS.md)): 10 of 10 starts ACQUIRED, first frame 11.0-62.4 s after activation (median 11.1 s), none past 120 s, every leg-end park `PARK_OK` on the firmware path, 0x80 on both at the end. The harness starts both boards the same way every leg, so T2 sampled a few start phases: the random-phase cold-start rate on air is still to measure (it needs a random delay between the tractor reset and the base's activation, not built). T1 (forced FAILED; needs a harness option to delay the tractor's stream, not built) and T4 with camera stalls are still to fly, each on its GO.

- [x] **RS-12.11 — base command scheduler vs fragment arrivals: DONE 2026-09-12
  (PR #118, gate passed, see above).**
- [x] **RS-4.15 — motion-aware stale-scan horizon: DONE 2026-09-12 (PR #118,
  measured-rotation horizon, 102 → 13 TILE_STALE per 300 s).**
- [x] **RS-12.12 — validated under the production FHSS profile 2026-09-12
  (evidence RS_12_12_fhss_validation_2026-09-12; branch rs12-12-fhss-validation).**
  Leg H (keyframe plane quiet): profile-1 healthy — 2.1 % loss, follower
  locked all leg, stale scan 17 sends; RS-12.11/RS-4.15 run clean. Leg G
  first attempt was CONTAMINATED by a retained `radio_profile=2` pin
  (clear_retained.py didn't cover it; now fixed) + a keyframe storm.
  → RS-12.14 below. (original entry:)
- [ ] ~~**RS-12.12 — validate RS-12.11 under the production profile (opened
  2026-09-12).** Both gate legs ran on profile 2 (DTS, 927.5 pinned). Under
  profile 1 the aligned pump meets the FHSS slot clock (base command TX
  near a slot boundary → follower skip-under-tx-busy, RS-4.14). Fly one
  camera + `kf_inject 15 20` leg with `-RegProfile 1` (no `-ForceFrfHz`),
  hold off, defaults otherwise; expect loss at the profile-1 floor and no
  first-of-two lock. Prepared 2026-09-12 evening; waits for the operator's
  GO. Then redeploy the base's compose tree/image (still 2026-07-26 code).
- [x] **RS-12.13 — length-conditional hold (PR #118, 2026-09-12).**
  `LIFETRAC_NO_PARK_LAST_MIN_FRAGS` (default 3): with the hold enabled, only
  trains of that many fragments or more hold their final fragment. Camera
  trains (1–2 fragments) are never held, so enabling the hold no longer
  costs the camera path anything; long synth/keyframe trains get the
  3.2 % → 1.5 % benefit. `LIFETRAC_NO_PARK_LAST` default unchanged (0);
  flipping it is now a low-risk call once RS-3.11 decides on long trains.
- [x] **RS-12.15 v2 (2026-09-14, PR #125 f7d98f8b…efd69f7d) — FLASHED + VALIDATED ON AIR (leg R counters; camera A/B legs S→T). Merge pending.**
  (Heading updated at shutdown 2026-09-14; the paragraph below is the design
  record and the FLOWN/BEHAVIORAL notes at its end are the result.)
  Review + legs O/P re-analysis: the DOMINANT mechanism is the LOCKED->SCANNING
  demotion resetting the FHSS clock unconditionally -- one accepted command
  LOCKs the streaming tractor, the 2 s loss timer demotes it and wipes its OWN
  TX grid, the next TX re-anchors "slot k+1 starts now"; dense synth trains
  re-sync inside the slot (leg L: 0 losses), sparse camera trains renumber the
  grid (legs I/J: 20-30 s rescans). v2: originator authority = sustained own-TX
  streaming (>= 8 on-air TXs each < 1 s apart, decaying 1 s after the last; round 3: adopt/demote policy in sx1276_rx_grid_policy with check-rx-grid-policy driving demote->TX->RX against the real consider_remote; sx1276_fhss_authority, check-fhss-
  authority incl. the demotion->TX->RX regression), the demotion edge resets
  only an ADOPTED clock, and STATS 168->208 adds the consider_remote histogram,
  clk_demotion_reset/kept, tx_first_anchor, tx_stream_streak_max so the next
  leg MEASURES it. Bench bin 5a160e4a (24860 B) + the byte-identical old
  RS-12.10 bin e8ad8424 are staged in /tmp/lifetrac_p0c on both boards; flash
  tooling re-pushed LF-clean. Boards still on v1 (2ee69f9c). Plan (needs GO):
  leg Q old fw on SPARSE synth (-SynthFps 1.5 -SynthBudgetB 400 + kf_inject
  bursts, fly from main) to reproduce the lock losses; leg R v2 same setup
  (fly from the branch) expecting clk_demotion_reset=0 and zero lock-loss gaps.
  FLOWN 2026-09-14 (legs Q/Q2/R): v2 flashed both boards (5a160e4a, Verify
  OK). The counter proof landed -- leg R (v2, dual injector, == old-fw leg L):
  the streaming tractor demoted 19x and KEPT its self-anchored clock every
  time (clk_demotion_kept=19, clk_demotion_reset=0, tx_first_anchor=1 for the
  whole leg); old fw would have reset the clock on all 19 (the lock-loss
  mechanism). Follower held (0 gaps). Legs Q/Q2 (old fw) did NOT reproduce a
  lock-loss GAP on synth -- the steady publisher never pauses TX > 2 s nor
  delivers enough reverse-path commands, so the dense TX re-syncs the base
  through every clock reset; the behavioral gap only appears under the camera
  keyframe workload (I/J), not drivable this session (ffmpeg wiped). So v2's
  mechanism is proven feed-independently by the counters; the behavioral A/B
  awaits a camera-motion leg. Radios parked 0x80.
  BEHAVIORAL A/B DONE 2026-09-14 on the CAMERA (operator aimed it at the screen; railroad video via Firefox
  kiosk, since banned): leg S (old fw) reproduced the break -- 40.2 % loss (events-based; first quoted 39.0 %), 2
  lock-loss gaps (53.2 s + 21.9 s = 75 s dead); leg T (v2, same workload) ELIMINATED it -- 0 gaps, 20.9 % loss
  (first quoted 20.7 %). Combined with leg R's counters (clk_demotion_kept=19/reset=0) the fix is proven
  mechanistically AND behaviorally. Boards on v2, parked. RS-12.15 v2 recommended for production. Evidence
  RS_12_15_clock_authority_2026-09-14/RESULTS.md (GO-validation + Camera behavioral A/B sections).** Errata
  2026-10-18 (RS_12_15_clock_authority_2026-09-14/ERRATA.md): the tractor L072 restarted at the start of legs P
  and Q2, the two legs flown without a flash before them; no figure was affected. Leg R's negative loss line was
  a log-window artifact, not a reset. The 09-14 loss figures depend on the counting method (O's 0.3 % reads 2.2 %
  over the shared window); rs12_leg_report.py should score loss over the window both logs cover (ERRATA §3). Done 2026-10-19 (bench kit, no radio): a `shared-window loss` line under the old line, which now ends `[whole logs]`; on the committed archives it reproduces both columns of the ERRATA §3 table.
  Round 4 review (after the legs): leading-grid originator now hands STALE (epoch-drift barrier kept; forged
  epoch+2 host-pinned REJECTED); wire-sync enforces the 10 new offsets; PRODUCTION build/firmware.bin rebuilt +
  committed (589c1203). Boards run bench 5a160e4a (flown); PR-head bench = 0c1bb0a9 -- delta not exercised on air
  (0 SNAPPED on the originator), confirmation leg optional at the next GO. Staged on both boards.
- [~] **RS-12.15 v1 — FHSS clock authority: FIRMWARE IMPLEMENTED + FLASHED
  2026-09-14 (commit 23ba5122, branch rs12-15-clock-authority, PR pending);
  BEHAVIORAL A/B still PENDING. A self-anchored originator (own-TX clock,
  no adopted grid) read as UNANCHORED, so it snapped/re-anchored to its
  follower's lagged echo of its own grid and walked the shared grid a slot
  off (the lock-loss mechanism). Fix: it now adopts a remote grid only when
  that grid LEADS its own (sx1276_fhss_clock_rx_leads(), monotonic-earlier
  = convergent + recovery-safe; follower/recovery paths unchanged; no wire
  change). SIL green (rx_leads golden vectors), -Werror clean, both L072s
  flashed (Verify OK, md5 2ee69f9c, 24328 B) and boot healthy (radio_state
  4). Legs O/P (new fw, synth profile-1 storm): follower ROCK-SOLID (0 lock
  losses, max frag gap 0.6 s), loss 0.3 % / 4.9 % vs old-fw leg L 7.8 % --
  NO REGRESSION but NOT a fix A/B: the synth path does not reproduce the
  break (leg L old-fw also had 0 lock losses; the break was only ever on
  CAMERA legs I/J, un-reflyable on old fw now). Evidence
  RS_12_15_clock_authority_2026-09-14. NEXT (needs GO): a camera-motion leg
  on new fw, OR an RFCO_SUMMARY capture showing the originator now logs
  consider_remote=LOCKED_OUT on received commands (feed-independent proof).
  The reverse-delivery half below still stands.**
- [x] **RS-12.15 (reverse-delivery half) — the tractor's RX does not follow
  the slot clock between trains (opened 2026-09-12 from RS-12.12/14 data).**
  **FIX CODED 2026-10-14 (de2ae16 + f9cc98b; review fixes 65963c1, 1b45cfa),
  SIL green, merged in #152 (`3c8ced60`); ON AIR 2026-10-18 (below).** On v2 the
  self-anchored TX clock survives demotion, but `sx1276_rx_slot_follow` still
  ran only while LOCKED, so between trains the tractor listened on its last TX
  channel or the scan walker's (v2 legs R/T/U: 19/72, 2/43, 7/49 commands
  heard). Fix: follow = (LOCKED && adopted) || originator authority. While
  streaming (>= 8 own TX each < 1 s apart) the tractor's own clock drives its
  receiver in any scan state and the walker leaves the synth alone. Followers
  are unchanged (they never hold authority). The rule reads a fresh ms clock.
  LOCKED on the own grid without authority (the RS-13 decay window) no longer
  follows. The final scan FAIL still commits FAILED and sends its fault, but
  it no longer parks the receiver under authority (the follower would re-arm
  only at the next slot boundary). A walker step skipped under authority
  still starts a fresh window for the FAIL sub-byte's IRQ and CRC flags.
  `check-rx-reverse-delivery` (10 SIL sequences, real sx1276_rx.c/tx.c): 17/59
  -> 59/59 between trains, 15/28 -> 28/28 (leg H shape), 159/182 -> 182/182
  (leg I shape), 10/33 -> 33/33 in scan FAILED, 0/1 -> 1/1 with a command on
  air at the final FAIL; FAIL sub-bytes after a CRC error match main's; the
  follower's radio calls are identical to pre-fix; the remaining misses are
  half-duplex collisions. Limit: authority only, so at 1 fps, or ~3.5 s after
  a >= 1 s stall, it is the old behaviour.
  **BENCH (no radio) — DONE 2026-10-14:** bench `e083ae46a64686031b39866eca42e094`,
  production `148de24e1f9acce417c46c2c69a5be6b` (24 972 B each, same after a clean rebuild; the
  toolchain re-made 0c1bb0a9 / 589c1203 on main first); README, `l072-bench-md5.yml`, `build/firmware.bin`.
  **ON-AIR — DONE 2026-10-18** (operator's GO; [RESULTS.md](bench-evidence/RS_12_15_reverse_delivery_2026-10-18/RESULTS.md)):
  both L072s flashed with bench `e083ae46` (tractor 15:50Z, base 15:52Z; Verify
  OK, flash_rc=0; STATS-OK, radio_state 4), profile 1; delivered = tractor
  d(radio_rx_ok) / base d(radio_tx_ok) from the brackets (`scripts/deltas.py`).
  (V) camera + kf_inject 15 x 20, A/B vs T/U: **22/23 = 95.7 %**, loss 0.6 %
      (6/949), max gap 0.8 s, 608 published, tractor clk_demotion_kept 20.
  (W) as flown: the injector (reading the harness's 2-line tail) fired 2 min 41 s
      late, after the scan failed out (0x00-0x83); all 27 later commands heard (27/27); loss 10.6 %.
  (W2) W re-flown, trigger from rx_smoke's own log, dual_inject 250, A/B vs R:
      **72/72 = 100 %**, loss 3.7 % (45/1230), max gap 0.5 s, kept 72.
  (X) 480 s, KF requests off: scan faults 0x00/0x01/0x02/0x83 ~30 s apart, the
      last 117 s after MONITORING; then dual_inject 120: **36/36** (0x63 only) heard
      in scan FAILED, loss 6.5 % (130/2010), max gap 0.6 s, kept 0 (no LOCK while FAILED).
  Every leg: tractor clk_demotion_reset 0, tx_first_anchor 1 (no echo adopted),
  fhss_dec_snapped 0, fhss_dec_rej_epoch_drift 0; base tx_stream_streak_max 1; no
  gap over 3 s; stop rule never tripped. The 2026-10-14 plan and PASS/STOP criteria (>= 60 % delivered vs
  v2's 26 / 4.7 / 14 %, max gap <= 1 s, loss not worse than leg U's 10.5 %, ...; in full: `git show 3c8ced60:LifeTrac-v25/DESIGN-CONTROLLER/TODO.md`, lines 2820-2835, restated in RESULTS.md "Scored legs") are met
  on V, W2 and X; W as flown had 10.6 % with its injector late, and W2 re-flew it. Boards stayed on `e083ae46` until 2026-10-25.
  Open for the design owner: closing the decay window (a grid-policy change
  that touches the F6 recovery tier; the 1 fps gap is the same question); a
  lead tolerance in the originator's leading-grid test if validation shows the
  tractor adopting (the SIL margin is ~0.5 ms); whether self-follow should also
  run in scan FAILED, as it does now (if not, the final FAIL's park comes back
  with it); and the half-duplex collisions that remain (D-VS9's reserved
  control slot). 2026-10-24 (FHSS leg 2b_f3): the base never LOCKED and heard 5 of 606 frames; leading hypothesis: a follower in scan FAILED has no such escape (open, RS-12.21). SIL 2026-10-24 (`check-rx-scan-failed-follower`, no radio) widens the self-follow question: in FAILED an originator still adopts any accepted header, only a LOCKED -> SCANNING demotion clears adoption, FAILED never has one, and an adopted node holds no authority; so one camera stall plus one command heard in it ends self-follow for good (SIL-E3, 50 runs with stalls: authority on 3.8 % of passes, 36.6 % of commands received; main before FAILED under the same stalls, i.e. the decay window: 22.1 %, 53.2 %; in FAILED without stalls: 100 %, 80.7 %). Options (a) and (b) bring it back to main's pre-FAILED behaviour (decay-window phase restarts included); the recommended image (b + loss-timer fix + 2 s dwell) also moves that pre-FAILED decay window itself (SIL-E3, 200 runs: commands received 53.2 → 59.1 %, authority 22.1 → 14.4 % of passes, own-grid renumberings +24 %; the base's cost of a renumbering is not modelled; memo section 5); a host re-activation watchdog must not run on the tractor (it restarts its grid at epoch 0). The L072s tick on HSI16, not the ±2 ppm TCXOs `sx1276_fhss_clock.h` assumes: base vs tractor L072 -2366 to -3210 ppm on 2026-10-24 (-4122 to +871 ppm over 27 legs), so size the lead tolerance and the 12 ms head start against that. See [FHSS_SCAN_FAILED_OPTIONS.md](firmware/murata_l072/FHSS_SCAN_FAILED_OPTIONS.md). 2026-10-25: the recommended image (b + L + d2), adopted by the design owner 2026-10-24 ([DECISIONS.md](DECISIONS.md) D-FHSS1), is **flashed on both boards and verified on the bench 2026-10-25** (RS-12.21 row; [RESULTS](bench-evidence/bench_session_2026-10-25/RESULTS.md)): FAILED no longer exists for a node without originator authority, which answers "should self-follow also run in FAILED" (FAILED is held only under authority); the decay-window question stays open (the trade-off accepted, memo section 5 item 3). On air 2026-10-25 (memo section 6.1): R2, the leg-X shape on the new image, met this row's 2026-10-18 criteria: tractor scan faults 0x00/0x01/0x02/0x83 about 30 s apart, the last 113 s after MONITORING; then dual_inject 120: **93/95 = 97.9 %** (0x63 only) heard in scan FAILED (leg X: 36/36), loss 2.5 % (44/1769), max gap 0.9 s; tractor clk_demotion_reset 0, clk_demotion_kept 0, tx_first_anchor 1, fhss_dec_snapped 0, fhss_dec_rej_epoch_drift 0; base tx_stream_streak_max 1; stop rule not tripped. R1 (PROBE 204/204) met them too. T4 with camera stalls (this image's decay window) comes later.
  **SHARPENED 2026-09-12 (RS-12.14 gate leg J): the dominant mechanism is FHSS
  CLOCK AUTHORITY, not reverse delivery. Every follower lock loss in the three
  profile-1 legs starts 1–2 s after a base command the TRACTOR RECEIVED (H: 1
  received, 0 losses; I: 49, four up to 64 s; J: 15, four up to 29 s; unheard
  sends cause nothing). Reading: the tractor (anchor) re-anchors its clock
  from the base's command headers — the base's lagged follower copy (F6
  2026-07-30: a self-anchored grid has no authority to refuse a remote one) —
  its TX slots shift, the base's follower is a slot off within LOCK_LOSS_MS
  (2 s) and re-acquires in 20–30 s. FIX (firmware, next flash): the streaming
  node must not re-anchor from a follower's headers (mark follower-originated
  frames non-anchoring, or let the anchor refuse remote grids while it
  streams). Interim: profile-1 field operation with
  LIFETRAC_KF_REQUEST_DISABLE=1. The reverse-delivery half below stands.**
  Base→tractor command delivery on profile 1 was 1/17 (leg H, healthy link)
  and 49/281 (leg I) vs 56/58 on profile 2. The base DOES hop its command TX
  with the tractor's grid (277 distinct hop/channel pairs in 281 sends), so
  the miss is on the listening side: `sx1276_rx_slot_follow` runs only while
  the scan SM is LOCKED, LOCK demotes 2 s (`SX1276_RX_SCAN_LOCK_LOSS_MS`)
  after the last valid frame, and a node that mostly transmits rarely
  receives one — so between trains the tractor listens on the SCAN WALKER's
  channel, not the clock's. Receptions come in bursts right after a lucky
  hit (10/5/1/6/1/13/10/3 per 30 s in leg I) — the LOCKED intervals. Fix
  (firmware, next flash session): let the TX-self-anchored node's follower
  run on its own valid clock without scan LOCK (or treat own TX as the anchor
  event / lengthen LOCK_LOSS for the anchor). Until then every keyframe
  request on profile 1 costs several retries, which is what RS-12.14 bounds.
- [ ] **RS-12.14 — keyframe self-heal storm destroys the FHSS follower
  (opened 2026-09-12, from RS-12.12 leg I).** With keyframe requests enabled
  on profile 1, a few early misses trigger self-heal requests; each is a base
  TX that skips the follower under tx-busy (RS-4.14); the follower loses lock
  (64 s gap) and the leg collapses to 62.8 % loss / 226 published vs leg H's
  2.1 % / 572 with the plane quiet. RS-12.11 does NOT cover this: the keyframe
  retries ride the pending-command pump (frame-completion / train-end), not
  the idle drain it gates (idle_drain_deferred=271 that leg, yet 281 sends went
  out). Fix options: (a) rate-limit / back off the KeyframeRequester on a
  marginal FHSS link (RS-4.14 successor); (b) gate the pending-command pump the
  way RS-12.11 gated the idle drain; (c) lean harder on the 0x6C stale-tile
  repair (RS-4.15) and drop per-gap keyframes on FHSS. INTERIM: run field
  profile-1 with LIFETRAC_KF_REQUEST_DISABLE=1 or a heavy rate limit. Not a
  regression from this session's work — pre-existing RS-4.14 loop, first
  measured on the production profile here. **MITIGATION LANDED 2026-09-12
  (branch rs12-14-keyframe-storm): exponential retry backoff (0.4→8 s cap),
  30 s give-up cool-down per opcode, and a 1 s minimum gap between ANY two
  base commands while a stream is active (`cmd_timing.py`, env knobs in
  SETTINGS_REFERENCE). GATE FLOWN (leg J, RS_12_14_keyframe_storm_2026-09-12): sends 281 → 65,
  loss 62.8 → 38.8 % — a strict improvement, NOT the 2 % target: the follower
  still lost lock 4× (7–29 s), each 1–2 s after a command the tractor
  received → RS-12.15 (clock authority) is the real fix.
  Review round (PR #121, 2026-09-14): ONE shared send gate now covers
  every command path incl. the idle drain (it had drained two commands
  60 ms apart during a lock loss) and extra copies queue behind it; the
  harness's new `-RxExtraEnv` was shadowed by a same-name local
  (PowerShell is case-insensitive) — fixed, it had never been flown, so
  no leg is affected.**
  FLOWN 2026-09-14 (bench-evidence/RS_12_14_shared_gate_2026-09-14, legs K
  and L, profile 1, synth feed): the merged daemon is healthy on air
  (leg K 4.8 % loss, follower locked, rx_fifo_skip 0) and the spacing
  invariant holds under a deliberate two-opcode storm (leg L: 401
  injected commands, 73 on air, every pair >= 3.48 s, none under any gate
  threshold -- the leg-J 60 ms idle-drain pair cannot recur). The
  active-hold counter cmd_gate_held stayed 0 on profile 1 (the lossy
  link's pump opens slower than the 1.0 s gate). Legs M/N then moved to
  profile 2 (clean, 927.5): leg M (2 fps) still 0 -- train cadence ~1.5 s
  > gate; leg N (5 fps, small trains) drove the pump faster than 1/s and
  cmd_gate_held reached 524 with spacing clamped to 1.12 s -- the spacing floor holds; the counter counts closed-gate CHECKS (incremented before the due check), so active arbitration needs the new cmd_gate_deferred counter + a rerun (PR #124 review). cmd_copies_deferred stayed 0 in all four legs
  (only the profile-switch/CONF copies=2 path defers; none flew -- SIL-
  only). Leg M (profile 2, no follower) absorbed all 144 received commands at 3.0 % while profile 1 collapsed under fewer -- consistent with the follower-clock-authority hypothesis but NOT an isolating control (command loads unmatched: 144 vs 49; camera I is a different operating point). Secondary: on profile 1 loss scaled with commands the
  tractor RECEIVED (leg K 8 -> 4.8 %, leg L 49 -> 7.8 %).**
- [x] **RS-12.10 — FLOWN 2026-09-12 evening (PR #117): `rx_fifo_skip` = 0 over
  2,366 packets with 29 penultimate losses in the same leg (F) → M1 is NOT
  FIFO coalescing at the base; base deaf window per command = ToA + ≤1.9 ms
  (18.2 ms mean, 19.6 ms max), tractor per fragment 102 ms mean / 111.5 ms
  max, re-arm ≤4.3 ms → no slow re-arm exists, the lever is WHEN the base
  transmits (RS-12.11). M1 next instrument is RF-side (RSSI/SNR during the
  penultimate, or a third radio), not another host counter. Two traps met:
  an additive-tail serializer slip (now pinned by `check-stats-layout`) and
  the harness pushing probe helpers from its own branch (labels must ride
  the branch you fly). Original entry:**
  **RS-12.10 — instrument the invisible coalescing (next firmware
  item, replaces the URC double-buffer idea).** (1) `rx_fifo_skip`: in
  `sx1276_rx_service` compare `FifoRxCurrentAddr` with previous
  `current+len (mod 256)`; a mismatch = a packet completed unserviced.
  (2) `loop_pass_max_us` (+ coarse histogram) on the base: what holds a
  pass past ~80 ms right after a fragment. Additive stats tail as usual.
  Then re-fly leg A: prediction `rx_fifo_skip` ≈ penultimate losses.
- [x] ~~**RS-12.11 — base command scheduler vs fragment arrivals (M2, the~~ *(DONE 2026-09-12, see the evening outcome above; original text kept:)*
  **RS-12.11 — base command scheduler vs fragment arrivals (M2, the
  real camera-path loss).** Do not fire a command when a fragment is due
  within (command ToA + TX→RX turnaround); measure the turnaround
  (dt cluster says the base is deaf ~100–200 ms after a TX — far longer
  than PLL settle). Gate: re-fly leg C, expect the idx-0 losses to go
  with the commands, `rs12_deaf_join.py` enrichment → ~1×.


**SESSIONS 2026-08-24 → 2026-09-07 OUTCOME (three sessions; PRs #112,
#114).** 08-24: archive instrumentation VERIFIED on air (hold recorded
in params + daemon log AND the mechanism signature flips with the
flag); `rs12_leg_report.py` train-length bug found and fixed (it read
train length from CORRUPT dump headers — one garbage byte hid a 35 %
lock as 0 %; legs are MIXED-length, never assume uniform; mixed-length
penultimate ambiguity now printed); 2nd chantab survey 50/50 hot and
**the survey-ranked top pick (927.25) LOST 2.3× on a link leg** —
device-A ticker sitting on it (5 hits/−55 dBm) while 927.5 read 0/−94.
New RS-11.8 gate: no channel or hail constant from passive ranking;
LINK LEG is the gate. 09-06: MOTION LEG flew — 0.3 %, 0 timeouts, image
watched live on the base website, canvas archived; 49 2-frag trains
under the hold all delivered; trains 560×1 + 49×2, none longer (dark
room). 09-07: LONG-TRAIN ATTEMPT with bright scene + injector fixed to
start on first published frame (39/40 kf in-leg) — **keyframes are
~500 B at the current encoder point regardless of scene (max 497 B;
trains 1×258 2×359 3×6)** → long camera trains are an ENCODER-CONFIG
axis, see RS-3.11 below; and **loss 4.1 % / 14 timeouts under 145 live
commands with penultimate-of-2 losses 12/14 = URC contention from
command/ack traffic** → NO_PARK_LAST default: do NOT flip (RS-12 entry
above). Bench facts learned: the HARNESS SWD-RESETS THE TRACTOR L072 AT
LAUNCH (background, not always completing — explains the 08-22 tractor
bracket; base brackets only); quiesce-instead-of-halt held 13 DAYS
(only `/tmp` age-cleaned by tmpfiles); YouTube autoplay chains to
unrelated videos between legs — re-navigate before every camera leg;
stale-scan floods under motion (101/102 TILE_STALE per 300 s, RS-4.15
below); 927.5 read its FIRST non-zero (1 hot/−72) on 09-07 after 6/6.
**Remaining queue, reprioritised:** (1) FLASH SESSION — now decisive:
`rx_urc_lost` + firmware URC double-buffer fix, discriminates the two
writers; (2) RS-3.11 encoder-config decision if ≥10-frag camera trains
are wanted as evidence; (3) RS-4.15 motion-aware stale-scan horizon;
(4) link tests of hail candidates 926.75 / 925.25; (5) emitter hunt.
Radios parked in LoRa SLEEP (0x80 both) after every leg; boards
quiesced. Original 08-22 outcome block follows.

**SESSION 2026-08-22 OUTCOME — items 1, 2, 5, 6 DONE; 3 and 4 remain,
plus one new residue.** Wake-up ran clean after two hardware wrinkles
(base first boot hung pre-adbd/ethernet — one power cycle cured; tractor
rebooted collaterally, `/tmp` re-pushed). Item 2 flew THREE legs
(0.0% / 0.3% / 0.2% — kf-off, kf-idle, kf + 11 injected REQ_KEYFRAME
in-leg [22 ×2-copy receptions] dispatched during live traffic = first
command-plane evidence for NO_PARK_LAST; hold setting
transcript-attested, archive instrumentation added in PR #111). NEW
RESIDUE (scope corrected 2026-08-23: multi-frag camera trains per se
flew 2026-07-31 with 2.4 KB keyframes — what has never flown is that
combination WITH the strict hold): the static scene compresses so well
that every keyframe fit a single fragment — **multi-fragment camera
trains under the hold need scene MOTION (operator's hand) during a
leg**; injection recipe `kf_inject.py` is in the evidence dir
(insufficient alone on a static scene, demonstrated by leg 3 itself). Item 5: CONFIRMED — both
carriers expose their charger (`bq24190`/`bq24195`) with `online` under
`/sys/class/power_supply/`. Item 6: ran — ticker-dominated, see
RS-11.8. Also: same-day synth control 1.6%/penultimate 3% (fix holds),
`seq=` publish logging verified on air, 4th survey made 927.5 **clean
4/4** (sole stable channel), main CI red-since-#108 healed. Evidence:
`RS_3_3_camera_first_flight_2026-08-22/`, `RS_11_8_chantab_2026-08-22/`,
`RS_11_6_channel_survey_2026-08-22/`; PR #111. Boards left QUIESCED
2026-08-22 night: Linux up, radios verified in LoRa SLEEP (0x80
readback both) — no reboot consequences apply on resume; harness
re-inits the radio at launch, no unpark needed. Original block follows.

Boards were powered down cleanly 2026-08-17 night (containers stopped,
`shutdown -h`). **Morning consequences (documented, expected):** `/tmp`
wiped on both boards (harness re-pushes lifetrac_strict itself;
`lifetrac_p0c` flash tooling must be re-pushed manually), and the
production `tractor-camera` container returns holding `/dev/ttymxc3`
(mimics an L072 wedge; the harness stops it at launch — check if probing
manually). Recommended order:

0. **Before anything (added 2026-09-12):** (a) on the tractor stop the
   unit AND the container — `systemctl stop lifetrac-camera.service` then
   `docker stop tractor-camera` — a bare `docker stop` is undone by the
   unit within the same boot; (b) LF-normalize every `.sh`/`.cfg` before
   pushing (git autocrlf rewrites them in the working tree; bash on the
   board then sees `\r` in every path); (c) bench boards run the
   `make bench` binary (`build/firmware_bench_diag.bin`), never the
   committed production `build/firmware.bin`, which refuses the carrier
   pin; (d) the harness pushes its probe helpers from the branch it runs
   in — a firmware wire change must ride that branch or every post-leg
   bracket parses only the old fields; (e) flash with
   `REVIVE_MODE=reboot` (FLASH_RUNBOOK.md) and expect the /tmp re-push.
1. **Wake-up check**: `rs116_health_probe.py` both boards, then a
   same-day channel spot-check (the hopper reshuffles in hours; 927.5 MHz
   was the only 3/3-clean channel — verify before trusting).
2. **RS-3.3 camera legs** — `-TxFeed camera` at the current best
   operating point (`-ForceFrfHz <today's pick> -NoParkLast 1`).
   *(⚠️ "first flight" framing and the NEVER-been-on-air claim below
   were WRONG — review catch 2026-08-23: RS-3.3 flew 2026-07-31 with
   2.4 KB multi-fragment keyframes, `RS_3_3_real_camera_2026-07-30/`.
   The correct value of this item was: first camera legs at the RS-12
   operating point + first live-traffic NO_PARK_LAST exercise.)* The
   encode-to-fit packer, carry fix, age-escalation and liveness valve
   ~~have NEVER been on air~~; flying them on the 0.9%-loss link (leg L,
   `radio_monitor_20260817_195107_dde2c8a7`) attributes any failure to
   the path, not the link.
3. ~~**Flash session**~~ DONE 2026-09-12 (see outcome above): rx_urc_lost counter + firmware URC
   fix (RS-12 above), ~~RS-3.6 formal gate~~ *(already cleared
   2026-07-25 — review catch, see the RS-3.6 entry)*, read
   tx_done_early on the tractor across a leg.
4. Optional: the emitter hunt (two targets, `hunt_sniff.ps1`, device B at
   923.5 MHz / −30 dBm / exact 10 s tick is the easy one).
5. Free while boards are idle (no air time): check whether the X8 kernel
   exposes the Max Carrier charger under `/sys/class/power_supply/` —
   adapter-present would give power management an Opta-independent rail
   signal (see POWER_MANAGEMENT.md, PR #110).
6. Optional if air time allows: first chantab-grid survey pass (RS-11.8
   below) — the production hop table has zero bench stability data.

**Bench ops ideas (2026-08-22):** (a) overnight **quiesce instead of
halt** — stopping containers and leaving Linux up preserves `/tmp`
tooling, keeps adb/SSH alive, and skips the tractor-camera container's
post-reboot return; the whole morning checklist above exists to undo a
full reboot. Cost: overnight power draw. Use halt when the bench sits
for days. (b) A **smart plug / relay on the bench supplies** would make
the morning power cycle remotely commandable — upstream of the boards,
touches no bench constraint.

- [ ] **RS-11.8 Chantab-grid channel survey (opened 2026-08-22, surfaced by
  PR #110 review).** All bench survey/stability data to date sits on the
  x.0/x.5 MHz grid, but the production FHSS table
  (`sx1276_fhss_chantab.h`, 50 channels) has centers 902.75–927.25 MHz —
  the x.25/x.75 grid. The grids are offset 250 kHz and share NO channel:
  none of the RS-11.6 findings (927.5 = only 3/3-clean channel,
  per-channel flip rates) map directly onto any channel production can
  actually hop or hail on. Action: on survey days, run
  `channel_survey_sniff.py --start-hz 902750000 --stop-hz 927250000
  --step-hz 500000` (tool needs no changes) alongside the x.0/x.5 pass,
  and accumulate `survey_compare.py --history` stability rankings on the
  chantab grid. Consumers: the POWER_MANAGEMENT.md hail-set constants
  (2–3 stable channels for wake rendezvous), and RS-11.7 v1's APPLY path
  (a production recommendation must be table-constrained). Open question
  recorded in PR #110: whether a band-edge table extension (e.g. adding
  927.5) is worth the regulatory review vs. picking from the existing 50.
  **First chantab pass DONE 2026-08-22 (`RS_11_8_chantab_2026-08-22/`,
  PR #111): ticker-dominated — 49/50 hot (1–7 hits; maxima mostly
  −44..−58 dBm with outliers −30/−35/−38) because the band-wide ~7 s
  ticker lands in nearly every 30 s dwell;
  single-survey discrimination on this grid is IMPOSSIBLE at the
  standard cut (the lone zero-hot 904.25 is a catch-probability fluke,
  flagged in RESULTS.md). Path forward: accumulate multi-survey history
  (ticker catches should decorrelate across passes) or add a
  ticker-aware metric. Same session, x.0/x.5 grid: 927.5 went clean
  4/4 — the SOLE stable channel anywhere (runner-up 1/4) — which
  strengthens the table-extension case considerably.**
  **Second chantab pass 2026-08-24 (`RS_11_8_chantab_2026-08-24/`, PR
  #112): 50/50 hot — the binary criterion is saturated on this grid.
  Continuous-metric ranking across both passes put 927.25 first; a
  link leg at 927.25 then lost 3.5 % vs 927.5's 1.5 % the same
  session, flat drop profile (interference), and paired 60 s
  spot-checks named the cause: 927.25 = 5 hits/−55 dBm on a clean
  7.02 s grid (device-A ticker ON it), 927.5 = 0/−94. An in-document
  recommendation of 927.25 was RETRACTED on the record. GATE: no hail
  constant is adopted from passive ranking — every candidate must pass
  a link leg (926.75 and 925.25 next). No production-table channel is
  emitter-free today while off-grid 927.5 is; table extension gets
  MORE attractive, not less. Do NOT fold hot-sum ranking into
  survey_compare as an automatic picker; surface hit cadence, noise
  floor, and an explicit no-clean-channel verdict instead.**
- [ ] **RS-3.11 Long camera trains are an encoder-config axis (opened
  2026-09-07).** The 09-07 long-train attempt — bright detailed moving
  scene, 39 delivered keyframe requests — produced no frame over 600 B:
  keyframes are ~500 B (2–3 fragments) at the current camera encoder
  operating point regardless of scene. The 2026-07-31 2.4 KB keyframes
  came from a different point (`byte_budget=2436`). If ≥10-fragment
  camera trains under the hold are wanted as evidence, choose the
  encoder axis to move (budget, quality, or resolution) and fly one leg
  with the injector; otherwise accept the synth 13-frag legs as the
  long-train record and close this. Evidence:
  `RS_3_3_long_train_leg_2026-09-07/` (PR #114).
- [x] **RS-4.15 Motion-aware stale-scan horizon — DONE 2026-09-12 (PR #118, measured-rotation horizon; opened 2026-09-07,
  successor to RS-4.14).** The FRESH web_ui/daemon stale scan floods
  TILE_STALE under a moving scene: 101 and 102 requests per 300 s on
  consecutive days (one every ~3 s), each a live command mid-stream
  costing image airtime and — per the 09-07 contention finding —
  contributing to URC-path pressure. The horizon rule (memory: must
  exceed the sweep rotation, ~30 s at the 2 fps bench point) is tuned
  for a static scene. Define a motion-aware rule (rate-limit stale
  requests under high tile churn, or suppress while the sweep is
  already covering the stale set) before field use.
- [ ] **PM-1 Production power-down / wake (design PR #110, opened
  2026-08-22).** Design in POWER_MANAGEMENT.md (revised same day — all 8
  review findings verified against source and addressed). Shape: Opta I1
  + battery_mv sensing, H747-owned debounce, farewell-then-halt bridged
  by the 18650, self-holding relay release with SHUTDOWN_REQ/ACK
  handshake + 300 s fail-safe cap, DISARMED-by-default persisted
  parameter (absence of the flag IS bench mode — no separate bench
  variable), base quiesce + hail-set rendezvous. Implementation
  prerequisites (none exist in firmware yet, verified 2026-08-22): Opta
  publishes I1 into `digital_inputs` (currently E-stop+mode bits only);
  H7 read block widened to cover 0x0101 (currently requests 0x0102×6
  only); `battery_mv` calibrated (currently raw ADC codes);
  SHUTDOWN_REQ/ACK opcodes on the X8↔H747 UART; farewell frame + ack in
  LORA_PROTOCOL.md; parameter-service delivery of the enable flag to the
  H747. Cheap bench checks (some radio-free): `/sys/class/power_supply/`
  exposure — **DONE 2026-08-22, CONFIRMED both carriers (base
  `bq24190-charger`, tractor `bq24195-charger`, each exposing `online` +
  `status`; whether `online` tracks VIN removal live still needs the
  drain evening; artifact `pm1_charger_sysfs.txt` committed in PR #112
  — `status` observed flipping Not-charging → Discharging overnight,
  so it is a live property)** — carrier-side VIN ADC availability, post-halt 18650
  drain (meter in series, an evening), harness confirmation that
  ignition sense lands on I1. Hardware decisions gated before production:
  supercap/LiFePO4 vs 18650 (outdoor cold-charging), crash-only rootfs
  posture (hard prerequisite for the self-holding relay topology).

- [ ] **RS-11.7 Operator spectrum survey in web_ui (proposed 2026-08-16).**
  Turn the channel-survey diagnostic into a field feature: a
  maintenance-mode button that pauses the RX daemon, sweeps 902–928 MHz
  (`channel_survey_sniff.py`), renders the per-channel map with a
  recommended center, and restarts the daemon. Two dwell modes offered
  honestly: quick floor scan (~2 s/ch, ~2 min — misses low-duty beacons)
  and beacon-safe (~30 s/ch, ~25 min — catches a 7 s-class beacon with
  ≥4 ticks/channel). **v0 scope:** survey + recommend only; APPLY stays
  manual via `-ForceFrfHz`/`LIFETRAC_FORCE_FRF_HZ` at session start; only
  runs when the link is idle; recommendation hard-clamped so the 500 kHz
  occupied BW stays inside 902–928. **v1 (sequenced behind
  dependencies):** a validated firmware CFG key for the DTS center
  (clamp + reg-write-gate + host tests — NOT the bench reg-write
  backdoor the survey tool uses), a coordinated two-end announce/
  switch/confirm channel change with a fallback channel, AEAD-gated once
  RS-7.1/8.6 land (an attacker who can move the channel owns link
  availability), persisted per-site config. Also add a site survey to the
  Phase 6 mast-install checklist — interferer populations are per-site
  and change over weeks, so at-install matters at least as much as
  daily. **Update 2026-08-17: the hopper reshuffles in HOURS (three
  surveys: 21%/19% of channels flip per interval), which promotes this
  feature to a field-measurement prerequisite; and
  `tools/survey_compare.py --history` already implements the v1
  stability-ranking logic (clean-in-N-of-M).** **Update 2026-08-22
  (4th survey, `RS_11_6_channel_survey_2026-08-22/`): 927.5 is now clean
  4/4 — the sole stable channel (runner-up 1/4); same-day flip rate 9%
  in ~4 h. The stability ranking, not the single-survey pick, is
  demonstrably the only trustworthy output — the v1 design should lead
  with it.** Motivation and first field data: RS-11.6 (the bench's own
  915.000 MHz squatter, found by exactly this sweep).
- [x] **RS-11.6 leg 2 DONE 2026-08-16 — the emitter is EXTERNAL, confirmed
  in raw energy with all radios silent.**
  (`bench-evidence/RS_11_6_idle_sniff_2026-08-16/RESULTS.md`; idle-harness
  archive `radio_monitor_20260816_153155_e1092868`.) Two idle legs, SHA
  e1092868: (2a) standard harness at `-SynthFps 0` — ONE crc_dump in 300 s
  (−108 dBm noise-floor class), nothing at the interferer signature; (2b)
  `air_coupling_rssi_sniff.py` sampling raw RegRssiValue at ~12.9 Hz —
  **13 samples at −43…−45 dBm on a hard 7.0733 s grid (R=0.983, resid RMS
  0.030 cyc)** with zero LoRa traffic in the air. Burst duration ≈25 ms
  (from catch statistics), which resolves 2a's null: a ~25 ms non-LoRa
  burst never triggers LoRa preamble detection alone — it only surfaces as
  crc_dump when it lands inside one of our 100 ms fragments. Fingerprint
  matches a battery 915 MHz ISM telemetry sensor (weather/temp/TPMS-class,
  ~7 s beacon, tens-of-ms OOK burst). **SECOND emitter found**: 174 weak
  excursions (med −102 dBm) on a 1.00003 s digital tick, not a subharmonic
  of the 7.08 s line; mostly harmless at ~24 dB below healthy signal but
  likely explains part of the weak-tail corrupt population (and the
  marginal 1 s concentration, p=0.016, in the traffic-run captures).
  Near-field-coupling and USB-3.0 candidates are DEMOTED for the periodic
  component (neither predicts a rigid 7.08 s clock with our systems idle;
  both remain candidates for the clustered bulk ~⅔ of the floor). NEXT —
  **the physical hunt, hands needed**: search the bench/room for a battery
  ISM sensor; use the sniffer as the live detector (line shows in ~70 s, so
  120 s sniffs per suspect removal — no 300 s loss runs needed). Original
  item follows.
- [x] **RS-11.6 leg 2+ (original) — SUPERSEDED by legs 2/2c/3 and the day-2 surveys (emitters characterized, frequency escape validated, hunt now optional; see entries above).** Original text follows.
  **Re-ordered 2026-08-16 by item 1**: hunt the 7.085 s line directly
  rather than watching the loss rate (loss needs a 300 s run and carries
  ~0.5 pt run-to-run spread; the periodic line is unambiguous and shows
  up in far less). (i) One IDLE capture with `rx_rf` + crc_dump and no
  traffic — if the line persists with our radios silent the emitter is
  fully external; highest value, needs no traffic. (ii) Switch suspects
  off one at a time and watch the line — anything on a ~7 s duty cycle
  near the bench, with the tractor's USB camera worth isolating
  specifically. (iii) The profile-0 A/B is now LOWER value and is
  confounded three ways (profile 0 is SF7/**BW125** fixed-915 vs profile
  2's SF7/BW500: frequency, noise bandwidth and per-fragment airtime all
  move together — see issue #98). **CORRECTION 2026-08-16: profile 0 is
  BW125, not BW250** — `host_cfg_profile_default_bw_hz()` returns
  `HOST_CFG_PROFILE_BENCH_BW_HZ` = 125 000. The BW250 figure came from
  `bench/host_proto/airtime_invariant.c`'s private profile table, which
  never cross-checked the runtime resolver and so predicted HALF the real
  ToA for profile 0; table fixed and the test now asserts the truth.
  **Consequence for the leg: at BW125 a 255 B fragment is 399 616 µs,
  19.6 ms OVER the 380 000 µs dwell cap; max payload that fits is 243 B.**
  The standard leg sends 255 B, so a profile-0 A/B at the usual size
  transmits over the cap and the airtime accountant may abort those TXs.
  Any profile-0 leg MUST drop to ≤243 B fragments.
  **Mitigation note (REVISED — the damage shape was measured):** CR 4/8
  and RS-4.1 parity were framed against a random floor, and an earlier
  read here said FEC would not help because a 26 dB-hot hit is
  overwhelming. That premise is now refuted: the interferer population is
  **100 % header-intact (28/28) and 96 % RIFF-landmark-intact**, versus
  85 %/25 % for bulk corruption — the hit damages a BOUNDED region inside
  an otherwise-clean packet, which is the case FEC is for. Both
  mitigations are live; sizing CR 4/8 honestly needs the damaged-symbol
  count, which requires TX-side reference logging (host-side, no
  firmware). Still, both should wait for (i)/(ii) — removing the emitter
  beats paying 25–37 % airtime to tolerate it. Original candidates
  follow. Two
  candidate sources, each one 300 s leg with the SAME prediction
  (corrupt-population SNR rises toward the healthy population's):
  (a) **near-field coupling from the carriers/harnesses** — physically
  reposition/separate the antennas from the boards (hands needed);
  (b) **USB 3.0 broadband noise at 900 MHz** — move both carriers to
  USB 2.0 ports or route cabling away from the antennas (hands, 5 min).
  Also worth one long idle capture with `rx_rf` + crc_dump running to
  characterise the ambient floor directly. Bench check while at it:
  confirm both Taoglas blades are fully seated/finger-tight on SMA —
  received power did not move at all on the swap, which a loose
  connector would also explain.
- [x] **RS-11.6 (original) — SUPERSEDED: the residual floor was two external emitters (escaped by carrier choice) plus the RS-12 URC race (fixed host-side); antenna repositioning no longer load-bearing.** Original text follows: Antenna-position experiment + re-baseline (updated
  2026-08-02 after the RF-switch fix).** The switch-mapping bug is
  FIXED (+33 dB verified, legs H–J); the residual ~4% floor (at
  17 dBm) is signal-proportional self-interference at bench geometry
  (corrupt packets pinned at ≈+2 dB SNR across 48 dB of signal
  change — multipath/near-field at close range with the detuned
  868 MHz Hermippe-III antennas). When hands are at the bench:
  reposition/separate the antennas (and consider US-band 915 MHz
  replacements), then one 300 s leg per change — the crc_dump
  instrument reads the effect directly. **Field deployment antenna
  (decided 2026-08-02): Taoglas TD.95.6H31 Blade, 868/915 MHz
  dual-band omni dipole, terminal mount — properly tuned for
  902–928 MHz; ~2 dBi-class gain is under the §15.247 6 dBi threshold
  (no ERP reduction; declare datasheet gain in the field profile's
  antenna_gain CFG at provisioning).** Meanwhile: bench runs at
  `-TxPowerDbm 17` get a free ~1.4× loss reduction; and add
  healthy-frame RSSI/SNR logging (currently only corrupt packets carry
  it) before deep-modeling the tail.
- [x] **RS-11.5 (original) — RESOLVED 2026-08-17 by RS-12: the slot-(total−2) loss was never on-air corruption; it was the L072 URC-overwrite race at the short-fragment ride (see RS-12). Kept for the diagnostic history.** Original: Fix the slot-(total−2) on-air corruption (diagnosis
  DONE 2026-08-02, RESULTS §6–§8; fix open).** The counter split and
  prepare-ahead A/B pinned it: **11–18% of trains lose per-frame slot
  total−2 to on-air CRC corruption at the base radio** (Δdio0 = Δrx_ok +
  Δcrc_err + Δtx_ok reconciles exactly; ring/host drops zero; CRC delta
  ≈ attributed loss). Eliminated: TX skips, host cmd TX, RX re-arm at
  start, prepare-ahead (A/B, spike unchanged), host drops, cumulative
  in-train. **Leg C (2026-08-02) also exonerated the RXCONT turnaround**:
  with `LIFETRAC_RXCONT_ARM=0` (new daemon env + harness `-RxcontArm`,
  production default 1 — NEVER ship 0, in-stream command delivery lives
  in those listening gaps) the radio sat in STANDBY between fragments
  and the spike was unchanged (idx11 22/66, Δcrc +62). Every
  software-layer candidate is now eliminated. **Legs D–F (2026-08-02,
  instrumented firmware flashed to the tractor, branch
  `rs115-fw-discriminators`) narrowed it decisively**: FIFO readback +
  duration in-firmware prove the TX digital path clean (2468/2468 and
  2613/2613 intact); the role swap shows corruption FOLLOWS THE
  RECEIVER (tractor-as-RX: 6.6%, uniform; base-as-RX: 3–4.5%,
  slot-(total−2) locked); a 12 dB power drop (new
  `LIFETRAC_TX_POWER_DBM` knob) changes nothing (overload refuted); the
  idle floor (~4 CRC/h vs 75–170/300 s active) refutes ambient
  interference. Diagnosis: ~4% of our own fragments arrive
  payload-corrupt at the receiver, both directions, power-independent —
  receiver-side host/board coupling or board EMI, shape board-specific.
  Next: physical separation/orientation test (needs hands at the
  bench), or RX-side firmware capture (IRQ flags + RSSI + corrupt
  payload dump) as the next flash increment. Also: (a) fix base
  gpio163 NRST (no longer resets the L072 — harness resets silently
  no-op; probe deltas are the workaround); (b) once fixed, revisit the
  CR-4/5 decision — its "zero CRC errors" basis was measured at the
  daemon layer, which structurally cannot see radio-CRC failures
  (radio-layer rate is 3.2–3.4%, past the ~1% revisit trigger). (The
  0x63 retry-bound item dissolved on review: the machinery already
  gives up after 17 attempts/10.3 s.)
- [ ] **RS-11.4 (original, superseded) Discriminate the cumulative-loss mechanism.** RS-11.1 measured
  fragment loss climbing monotonically with index inside a ~1.3 s train: index 0
  took 1 of 67 losses, indices 8–11 took 37 of 67. That is the *opposite* of
  the boundary-re-arm hypothesis and points at something **cumulative within a
  train** rather than positional at its edge. Candidates, none tested:
  - **PA thermal droop** — 13 x 100 ms of near-continuous keying; later
    fragments radiate slightly lower.
  - **Dwell / QoS throttling** — the airtime accountant or the 95%-duty DTS
    budget gate biting later in a train.
  - **Receiver-side backpressure** — the base's host pipeline falling behind as
    the train progresses, so RXCONT re-arm slips further each fragment.
  - **Intra-train clock drift** — the slot follower drifting across the train so
    later fragments land further from the expected window.

  **The cheap discriminator, and it needs no firmware:** vary train length
  (fragments per frame) and re-read the per-index loss rate. If loss tracks
  *elapsed time since train start*, it is thermal or dwell. If it tracks *index*
  regardless of train length, it is pipeline depth or backpressure. Sweep
  `SynthBudgetB` 3000 / 1500 / 750 (13 / 7 / 4 fragments) at n=2, and read
  `lost_frag_idx` per index rather than the aggregate rate.

  Re-measure on a build carrying the trailing-fragment fix — run D1 predates it
  and undercounts the final index, which understates the very trend being
  investigated.

  This is now the live lead on the ~3.5% loss floor, in place of F4.

#### RS-11.3 Recommended order for the next session

Sequenced by payoff-to-risk, and deliberately front-loading everything that
needs no firmware flash — the flash loop is the expensive one here, because
RS-5.2 records the tractor's `gpio163` reset is dead and L072 reset only works
through a fragile 7–10 s OpenOCD/SWD path that occasionally hangs.

1. **RS-11.1** — fragment-index logging. Host-side, minutes of work, unblocks
   everything below and gates F4.
2. **RS-11.2** — gap-tuning A/B. The real throughput lever (+7–8%), now with a
   changed exchange rate. Host-side.
3. **RS-3.3** — real-camera run. `camera_service` owns the encode-to-fit budget
   packer, carry fix, age-escalation and liveness valve, and **none of it has
   ever been on air** — the synth harness feeds pre-built frames straight to
   `image_tx_daemon`, bypassing it entirely. Highest chance of hiding a real
   defect; needs the camera rig rather than another harness run.
4. **RS-11.4** — train-length sweep to discriminate the cumulative-loss
   mechanism. Host-side, and it is now the live lead on the loss floor.
5. **Firmware Batch 1** — F6/F7/F8. **F4 is dropped**: RS-11.1 ran and the gate
   answered no (RS-10.1). F8 (phase telemetry in `RX_FRAME_URC`) matters
   independently — slot alignment is currently unverifiable from either host.
6. **RS-10.4 / RS-10.3** — the two-node FHSS collision test and the ERP
   antenna-gain sweep, once firmware carrying the 2026-07-29 fixes is flashed.

**Validity note for anything measured before that flash:** the ERP/FHSS commit
(`7c57b8e9`) is not on the boards. Measurements on the current build stay valid
for it, because at profile 2 with default seeds the new firmware is
behaviourally identical — ERP allowance 17 with 2 dBi declared, configured
power 14, so the PA is programmed to the same 14 dBm it already boots at, and
seed 0/0 reproduces the historical permutation bit-for-bit. That equivalence
holds **only** at profile 2 with default seeds; it stops being true at p1 with
distinct seeds.

**Pin the operating point explicitly on every command line.** Today's runs
were the second time a harness default silently changed the code path under
test; the `TxPipeline` v2/v3 default cost 38 points of command delivery across
~30 runs before `params.txt` caught it.

---

### RS-13 — Vector scene mode (VS1) — *Phase 1 prototype merged 2026-09-26 (#135); RS-13.1 bench campaign complete 2026-10-04 (#138 encoder fix, #139 evidence): GO for the RS-13.2 desk check*

Design: [VECTOR_SCENE.md](VECTOR_SCENE.md). Research and review record: [2026-09-22_Vector_Scene_Research_ClaudeOpus5_5_v1_0.md](../AI%20NOTES/2026-09-22_Vector_Scene_Research_ClaudeOpus5_5_v1_0.md). Decisions D-VS1–D-VS9 (D-VS3/D-VS3a withdrawn) in [DECISIONS.md](DECISIONS.md#vector-scene-mode--proposed-pending-ose-sign-off).

**What it is.** A new `TileDeltaFrame` codec (`6`, VECTOR) and encode mode (`EncodeMode.VECTOR = 9`) that sends the whole camera frame as layered, gradient-filled vector shapes in **one fragment** per frame (197 B body at FHSS, 237 B at DTS): horizon + sky/ground gradients, polygons in measured colours, trees as ellipses, edge lines, persistent shape IDs, a CAD self-model of the hood at the base. It is a floor below `mono_g4` in coverage per fragment, with no keyframe trains, so it cannot feed the FHSS keyframe storm (RS-12.12/12.14). Blocker IDs match [VECTOR_SCENE.md §10](VECTOR_SCENE.md#10-prerequisites-and-blockers).

**Status 2026-10-04 — RS-13.1 done.** Record:
[`bench-evidence/RS_13_vector_scene_2026-09-26/RESULTS.md`](bench-evidence/RS_13_vector_scene_2026-09-26/RESULTS.md)
(procedure [`RS13_VECTOR_LEG.md`](firmware/x8_lora_bootloader_helper/bench_tools/RS13_VECTOR_LEG.md)).
- On 09-26, step 1 (camera only, loss-free) failed with the shipped encoder:
  its DIGEST mirror drifted from the base store (A1–A5).
- #138 fixed the mirror and added several follow-on changes:
  - deterministic k-means;
  - store TTL hand-over fix;
  - a resync now also ends on 3 matching DIGESTs;
  - per-pixel relabel trigger;
  - perf rewrite, encoder p95 ≈ 478 → 223 ms on the X8.
- Step 1 now passes on every scene.
- Radio legs were flown in three rounds: 1 fps on 09-27 and 10-03, **2 fps on
  10-04**.
- At 2 fps, P1 (loss rule), P2, P3, P4, P5 and P7 pass on every leg. The
  tractor holds FHSS time authority (streak 607), and the forward switch and
  acks pass.
- Missed by the letter: P8's ±20 % band on 2a/2b (A17), and P6's return clause
  at 2 fps (A18).
- Review after the round: **no further radio test is needed now** (RESULTS,
  "Remaining radio tests").
- Every DTS leg flew on 915.000 MHz, the channel of the RS-11.6 emitter (A19).
  The procedure now pins a spot-checked carrier.

**RS-13.2 and the follow-ups from RS-13.1** (in order; radios only on an
explicit GO)

- [~] **A16 — loss repair on a saturated stream (first item). Fix merged
  2026-10-11 (#143; SIL only; flown on air 2026-10-19 but not exercised; one loss-opened episode scored on air 2026-10-24, PASS, thin):**
  - **What it does.** Every DEL is repeated once in the next frame. Every
    fourth frame a 25 % repair share goes to re-sends (repeat-pending shapes
    included, oldest statement first). In the store, a DEL naming an absent id
    is no longer an orphan.
  - **`a16_sil.py`:**
    - A16-like 0/100 at bw500 and at bw250;
    - recovery max 10 / 11 frames;
    - residual +0.3 / +0.8 %.
  - **Judge's adversarial SIL:** 0/40 at 2- and 3-frame bursts; under 5–12 %
    random loss, missing-shape runs are at most 7–14 frames.
  - **Re-run 2026-10-14 on the merged code** (`a16_sil.py`, summary
    `legs/a16_sil_summary_fix.json`; `legs/a16_sil_summary.json` stays the
    pre-fix record): A16-like 0/100 at bw500 and at bw250, recovery max
    10 / 11 frames, no unrecovered episode, `lossfree_out_of_step_frames` 0.
  - **Counters (done 2026-10-14):** `vector_stats` now carries cumulative
    `frames`, `epochs_by` (committed epoch starts per cause), `share_frames`,
    `share_resends`, `share_repeats`, `carousel_resends` and `del_repeats`;
    `tools/vector_dry_run.py tractor-log` totals them on a `counters` line.
    The payloads are byte-identical with and without them (encoder A/B over
    3,300 photo frames plus 1,280 A16, trigger-sweep and masked frames).
  - **Still open:** the repair share at V2 (VECTOR_SCENE.md §4.5.4 open item); on-air confirmation. The on-air check flew 2026-10-19
    in the VECTOR legs A2a, A2a2 ([RESULTS](bench-evidence/RS_13_range_edge_2026-10-19/RESULTS.md)) but did not exercise the fix: `bench_tools/rs13_digest_trace.py` found 0 loss-opened episodes, thin (digest 598 and 568 checked, 0 mismatched; the one loss, A2a2 row 268, opened no mismatch or resync). It still needs a lossy link: a distance test (no attenuation). 2026-10-24, FHSS VECTOR legs 2b_f1 / 2b_f2 / 2b_f3 ([RESULTS](bench-evidence/bench_session_2026-10-24/RESULTS.md)): the first loss-opened episode scored on air, 2b_f2 row 435 (1 frame), resync #437-#441 ended by DIGEST, back in step at #439 (+4 frames), isolated: 1 PASS, 0 FAIL, thin (1 < 3; `legs/round_digest_trace.txt`). Neither
    RS-13.1 A16 episode would be scored under the 25-row isolation rule (second loss 13 rows / 7.0 s
    later on 2a_r4, the 7.07 s emitter grid at 2 fps; 11 rows / 6.0 s on 2d_r4); the tool traces both and flags them `!! A16 shape`.
  - The original analysis:
  - A lost DEL leaves a ghost, which holds the base store in resync for
    ≥ 20 frames.
  - The store refuses CONFIRMs in resync, so CONFIRM-only shapes TTL-expire at
    the base while the encoder still counts them live.
  - The slot-7 carousel, packed last, never re-sends them, so the base stays
    shapes short until the next epoch start (~30 s, twice on air).
  - Reproduced off air: `bench-evidence/RS_13_vector_scene_2026-09-26/scripts/a16_sil.py`
    (shipped encoder 33/100 at bw500, 60/100 at bw250).
  - Fix both paths:
    - a guaranteed repair share that also covers repeat-pending shapes, which
      a plain κ floor misses;
    - and shorten the ghost resync, or keep CONFIRM-only shapes alive through
      it. Accepting a matching CONFIRM in resync is the cleanest SIL result,
      but it contradicts §4.3's tag guard, so it is a design decision.
  - Add SIL tests in `test_vector_sync.py`.
  - Acceptance: `a16_sil.py` 0/100 at both budgets, recovery ≤ ≈ 25 frames.
- [x] **Code guards (no radio).** (a)–(d) fixed with 32 unit tests, merged in
  #143. `make check-rx-grid-policy` sequences 10–11 (2026-10-14) pin the
  switch gap on the L072: at 2 fps a 1.038 s gap lets a base frame in the
  gap, or before the 8th frame after it (≈ 3.5 s), be adopted, and the next
  demotion then resets the tractor's clock; at 0.99 s the frame is refused.
  - Never batch codec-6 frames. The `-TxBatch 1` guard prices a frame with the
    4 B batch header, so near-full 243 B frames would go out as 2 fragments.
  - Clamp the VECTOR byte budget to one fragment until `link_budget` arrives
    (2a_r4 started at `byte_budget=2436`).
  - Fix the double epoch start on each VECTOR entry (`first`, then `forced`).
  - Pre-build the encoder so a mode switch never leaves a ≥ 1 s TX gap. 2d_r4
    had 1.038 s; on FHSS that breaks the strict authority streak. SIL case
    added (sequences 10–11 above).
  - **Found by that SIL case (design call for RS-12.15):** the guard covers
    the mode switch only. At 2 fps any own-TX gap of 1 s or more (a camera
    stall, a daemon restart) opens the same ≈ 3.5 s window, and an adopted
    tractor stays a follower until a demotion resets its clock. At 1 fps
    (`-SynthFps 1`) the tractor never holds authority. Whether the streak
    should resume rather than restart, or a recent originator get a grace
    period, is an RS-12.15 firmware decision.
- [ ] **A8 — relabel on air:** 12–14 relabels per 5-minute leg on the railroad
  video. Count exact triggers camera-only, and state a target rate before
  tuning. Exact counts now come from `vector_stats` `epochs_by` (the
  `tractor-log` `counters` line). **Camera-only counts 2026-10-15** (the step 1
  passes of the Images item, 2 fps, ≈ 125 s and 251–253 encoded frames per
  pass, [`step1/`](bench-evidence/bench_session_2026-10-14/step1/)):
  - bw250 video: relabel 0 of 3 epoch starts (first 1, safety 2);
  - bw500 video: relabel 19 of 24 (first 1, horizon 4);
  - both landscape passes: relabel 0 of 3 (first 1, safety 2).

  The two video passes saw different stretches of the video (10 s change
  29.26 % and 38.58 %), and the bw500 pass encoded at the 203 B clamp (Images
  item), so they are not a bw250 / bw500 comparison. Still to do: the target
  rate.
- [~] **Procedure:** amendments merged in #143
  (`RS13_VECTOR_LEG.md`, "Amendments 2026-10-10"; they apply from the next
  round). The P6 cap and P8 bound need the design owner's sign-off:
  - P8 as an absolute bound, p95 ≤ the 350 ms budget (A17);
  - P6's return clause to count the in-flight frame (A18);
  - write the FHSS P6 bound on paper.
- [x] **Images — both rebuilt and step 0/1 run 2026-10-14/15; the bw500 video
  pass at 243 B re-run 2026-10-19, closed** (no radio; record
  [`bench_session_2026-10-14/`](bench-evidence/bench_session_2026-10-14/); the re-run in [`RS_13_range_edge_2026-10-19/legs/`](bench-evidence/RS_13_range_edge_2026-10-19/legs/)).
  Planned: rebuild both images from a SHA with the A16 fix and the
  `vector_stats` counters (the deployed base `4623980c2dac`, `d3751286`,
  predated all VECTOR web_ui/store code), then run step 0/1 camera-only from
  `/app`, with a bw500 video pass as the P8 reference for bw500 legs. Never
  start `lora_bridge`.
  - **Base:** first real `deploy_base.sh` run, at `f6e4b463`:
    `lifetrac-v25:latest` = `0413f3c4dac3` (`:previous` = `4623980c2dac`);
    the broker recreated on `eclipse-mosquitto:2` `0db28dca6f11`
    ([log](bench-evidence/bench_session_2026-10-14/boot_deploy_images/12_deploy_base.txt),
    [after](bench-evidence/bench_session_2026-10-14/boot_deploy_images/13_base_post_deploy.txt)).
  - **Tractor:** `build_tractor_image.sh` built `b2a3c8070240` on the base
    (numpy 2.4.6, cv2 5.0.0), then its first adb call failed: adb 37 ends
    lines with `\r\r\n` and `adb_sh` stripped one `\r` (fixed in `fb96439c`).
    `--push-only` then loaded it on the tractor (`:previous` =
    `2727dfd36f9f`)
    ([build](bench-evidence/bench_session_2026-10-14/boot_deploy_images/20_build_tractor_image.txt),
    [push](bench-evidence/bench_session_2026-10-14/boot_deploy_images/21_push_tractor_image.txt)).
  - **Step 0:** the encoder suites inside the image, 47 tests OK
    ([log](bench-evidence/bench_session_2026-10-14/boot_deploy_images/30_step0_encoder_suites_in_image.txt)).
  - **Step 1** camera-only from the image's `/app`, all four passes PASS
    ([`step1/`](bench-evidence/bench_session_2026-10-14/step1/)). Encoder
    `ms_total` p95: bw250 video 275.1 ms (relabel 0), bw500 video 260.4 ms
    (`epochs_by` first 1, forced 0, horizon 4, safety 0, relabel 19 over 251
    frames; A8 above), bw250 landscape 248.3 ms, bw500 landscape 261.5 ms;
    both landscapes end with L2 = 0 (informational, as in RS-13.1).
  - **Caveat: both bw500 passes encoded at the 203 B cold-start clamp, not
    243 B.** `legs/step1_pass.sh` passes `LIFETRAC_FRAGMENT_PROFILE` but not
    `LIFETRAC_REG_PROFILE`, so camera_service logged "VECTOR budget 203 B (one
    fragment) until link_budget arrives (provisional 243 B)"
    ([log](bench-evidence/bench_session_2026-10-14/step1/step1_camera_service_bw500_moving.log));
    frame bytes max 203 on every pass. The bw500 video pass is therefore not
    yet the P8 reference for bw500 legs (superseded 2026-10-19: the re-run below is).
  - [x] **Done 2026-10-19:** the bw500 video pass (camera-only) re-run at 243 B with the fixed `step1_pass.sh` (its first run on the tractor),
    exit 0 `done` on the console ([RESULTS](bench-evidence/RS_13_range_edge_2026-10-19/RESULTS.md)). Bootcheck `byte_budget=243 B/frame (… phy=image_bw500)`, no `VECTOR budget … until link_budget` line in the camera log;
    251 VECTOR frames, wire p95 242 B / max 243 B, dry run PASS; encoder p50 / p95 / max 199.7 / 221.8 / 227.7 ms; epoch starts 6 (first 1, safety 1, relabel 4). It is the P8 reference for bw500 legs ([`legs/step1_*bw500_moving*`](bench-evidence/RS_13_range_edge_2026-10-19/legs/)).
- [ ] **RS-13.2 desk check:** the browser on the production compose (base:
  `mosquitto` + rebuilt `web_ui` only), replaying the round-4 captures. Merged in
  #143:
  - the `tools/vector_replay_publish.py` replay tool (23 tests);
  - `bench_tools/RS13_2_DESK_CHECK.md`;
  - a compose override.

  Running it needs the base image rebuilt with the renderer fixes of
  2026-10-14 (store, `web_ui`, `vector_renderer.js`, `app.js`; Step 1 checks
  the image for them). **Status 2026-10-18: set up, never replayed, torn
  down.** Step 1's image check found the fixes in `0413f3c4dac3` (counts 2 /
  2 / 3, both files present;
  [log](bench-evidence/bench_session_2026-10-14/desk_check/logs/step1_image_check.txt)).
  On 2026-10-15 the bench broker was stopped at 00:47:31Z and the desk stack
  (`mosquitto` + `web_ui`) brought up
  ([log](bench-evidence/bench_session_2026-10-14/desk_check/logs/step3_bringup.txt)),
  but the round-4 captures were never replayed. After the 2026-10-18 power
  cycle (`/tmp/rs13_2` gone with `/tmp`) it was torn down by project name and
  the bench broker started again at 15:37:28Z
  ([log](bench-evidence/bench_session_2026-10-14/desk_check/logs/step8_teardown_after_reboot.txt)).
  Re-stage it from Step 2 when it is wanted. The PC rehearsal found renderer
  gaps F1–F10 (Appendix A):
  - **Fixed 2026-10-14** (checked on the PC in Chromium at 1280×720 and
    1920×1080 over the 2a A16 window, plus console injections):
    - F1/F2: the banner and chips sit below the button bar and beside open
      side panels, and wrap instead of running off the edge;
    - F3: rule 1 (black "VECTOR?" and one refusal POST per fault episode, at
      most one per 10 s);
    - F5: the banner reads "· age · loss" from the store's new
      `frame_age_ms` and `loss` (seq gaps over 10 s);
    - F6: the "SAFETY DETECTOR: NO PIXELS" chip;
    - F8: the top line counts VS frames, and the "enc:" pill shows the
      received codec when the pin cannot produce it.
  - Also changed: a horizon without measured colours stays black instead of
    showing an invented sky (principle 4).
  - **Open, design owner's call:**
    - F4, rule 5 for old clients: `canvas_renderer.js`, `diagnostics.js`
      and `map.js` connect without `?schema=2`, so a web_ui-only rule 5 would
      black out today's console; the black tiles' badge (5 SYNTHETIC is
      proposed; the pre-#135 `badge_renderer.js` refuses 7) and their
      `age_ms` need choosing;
    - F7, the anchor chip on NO_HORIZON epochs (proposed: "epoch N · no
      horizon" instead of a climbing anchor age);
    - F9, no link-lost cue (proposed: a "NO FRAMES · N s" chip from 3 s,
      "NO VECTOR DATA · N s" from 10 s, the aged scene kept underneath);
    - F10 (harmless today).
- [~] **VECTOR_SCENE.md amendments** listed in #138, #138's DIGEST exit from
  resync (§4.3) and the A16 fix (#143): written 2026-10-14 as dated
  "Amended:" notes in the sections they change (§3.3, §3.4 rule 4, §4.2,
  §4.3; index in the status block), each checked against the code.
  - **Still open:** the design owner's sign-off, `c922efbb` (the DIGEST exit)
    in particular, since #138 kept it in its own commit so it can be dropped.
  - **Older spec text that disagrees with the code** (predates #138 and
    #143; left for the design owner):
    - §4.3 CONFIRM tag: "Otherwise it counts an orphan" contradicts the
      *Orphans and resync* bullet and the store, where only a tag that
      contradicts the stored state is an orphan;
    - §4.2 item 7: "κ = 25 % of the remaining budget"; the encoder treats κ
      as a duty cycle (one carousel frame in 1/κ, each up to κ of the frame);
    - §3.3: "the safety refresh of a static scene sends 2 or 3"; the encoder
      always sends 2;
    - §4.2 item 5: "by ΔD/bit"; the encoder orders item 5 by record kind and
      only new defines and redefines by ΔD/bit;
    - §4.3 new-epoch list: it omits the found / NO_HORIZON horizon flip, which
      also starts a range-0 epoch;
    - §3.5 key frames: "plus LAYER_CLEAR when it fits"; the encoder sends the
      anchor and LAYER_CLEAR as one unit;
    - the status line ("design proposal, not implemented"), DECISIONS.md's
      "None of these decisions is implemented", and §8.6's test table (no
      `test_vector_sync.py`) are out of date.
- [~] **Next radio session = the antenna legs** (re-scoped 2026-10-19). Each needs its own explicit GO; (1) flew 2026-10-19; (2)'s command-delivery legs flew 2026-10-24 (its switch leg has not); (3) has not. They fly
  on the antennas, as the 2026-10-18 RS-12.15 legs did. Order: (1) here, then (2) and (3), the next two items. Leg lines: `legs/leg_prep.sh <leg name>`.
  - [x] (1) **Done 2026-10-19** ([RESULTS](bench-evidence/RS_13_range_edge_2026-10-19/RESULTS.md)): §8.6 command delivery, VECTOR vs `mono_g4`, and the on-air check of the A16 fix (#143). The receive-only spot-check (51 channels, 49 hot) picked 927.5 MHz;
    the DTS legs A2c, A2a, A2c2, A2a2 flew 300 s each there (`-ReactiveFire 1 -ProbeEcho 0 -TxBatch 0`), FRF readback OK on both boards every leg. Command delivery: VECTOR 433/433 vs `mono_g4` 418/420, Fisher p = 0.242, NOT WORSE. P3 loss: 1/1228 vs 1/1230, p = 1.
    A16 not exercised: the one VECTOR loss (A2a2 row 268) opened no DIGEST mismatch or resync, 0 loss-opened episodes (thin; A16 item). Max K 1, no gap > 3 s; VECTOR encoder p95 247.2 / 261.3 ms (step-1 reference 221.8 ms, Images item). Correction 2026-10-20 (RESULTS, Anomalies): both `mono_g4` misses (PROBE seq 210) reached the tractor's radio after its log had been read (tractor `radio_rx_ok` 211 = base Δ`radio_tx_ok` 211 on A2c and A2c2), so 420/420 at the radio; the scored 418/420 and the verdict stand.
  - [-] not planned (no attenuation equipment, operator 2026-10-19): Round A's conducted 0 dB step and leakage check, and the Round B / C 3 dB walks of `bench_tools/RS13_RANGE_EDGE_LEG.md` (#143). The procedure stays for reference. No range data comes from the bench.
  - [x] Scoring helpers (2026-10-18, no radio; 41 SIL tests in `base_station/tests/test_rs13_scoring_sil.py`, 53 since 2026-10-19):
    `bench_tools/rs13_rf_extract.py` (level, R0, leakage, tracking, closing), `rs13_probe_score.py` (§8.6
    command delivery) and `rs13_digest_trace.py` (A16; replaces RS-13.1's `scripts/digest_trace.py`). They
    reproduce the RS-0.12 probe figures, the RS-13.1 A19 level (−64 dBm) and the old digest_trace rows. 2026-10-19: `bench_tools/bracket_deltas.py` (the kit copy of RS-12.15's `scripts/deltas.py`) judges `tx_first_anchor` by the leg's delta, reads the base streak as a since-boot mark, and applies the FHSS-only RS-12.15 criteria on FHSS legs only (SIL: `base_station/tests/test_bracket_deltas_sil.py`, 14 cases; an FHSS leg with no command (0/0, the RS-13 FHSS walk) scores delivery N/A). `rs13_probe_score.py` pools per (profile, codec) and prints a `tail:` line. `rs13_rf_extract.py --path antenna` gives the level only. `test_rs13_scoring_sil.py` now has 53 tests. 2026-10-22 (PR #161; done in code, tested offline only, not yet used on a flown leg): `rs13_probe_score.py` does not pool legs whose params `log_window` values differ (exit 1) and names a leg that is not `after_stop`; on a `-ReactiveFire 1` leg a `!!` line tallies base opcodes other than PROBE 0x69 (0x63 expected on a 2d switch leg); `--margin PP` adds a non-inferiority rule (one-sided 95 % Newcombe hybrid score lower bound of VECTOR minus `mono_g4` above -PP pp; the Fisher lines print unchanged, and a pool of legs not all `after_stop` gets a `!!` line under the margin verdict). `RS13_RESULTS_TEMPLATE.md` gains an RF-setup record (antennas, cables, positions) and a "Pass rule (written before leg 1)" section (margin, legs per codec, `-StopDrainS`, `log_window=after_stop` on every leg); RS13_RANGE_EDGE_LEG.md's template follows. 62 tests now. First use on flown legs 2026-10-24 (six FHSS legs, [RESULTS](bench-evidence/bench_session_2026-10-24/RESULTS.md)): `--margin 3` gave the pooled verdict (exit 0); `tail: none` and no `!!` opcode line on every leg; one `log_window` (`after_stop`) across the pool. 2026-10-24, after the round (done in code, tested offline only, not yet used on a flown leg): `rs13_probe_score.py` ends each FHSS leg's block with the base's acquisition by `rs12_leg_report.py`'s rule, one rule for both (PR #166 review: `base acquisition: ACQUIRED` or `NOT DETERMINED`, then the first image reception and the evidence; `!! base ACQUISITION FAILED` only on positive evidence, a cold or early final RX_SCAN_FAILED or no frame within 120 s of its profile-1 activation on an instrument known to be on that nothing contradicts (a lock shown, a FAULT_URC-logging daemon with no RX_SCAN_FAILED line), read up to any profile switch; a first image reception within the budget alone is NOT DETERMINED), and `--void-unlocked` leaves the FAILED legs out of the pool and lists them, never one NOT DETERMINED (only under a pass rule written before leg 1; a set it leaves with nothing to pool exits 1). On the 10-24 archives, for information only: 2b_f3 voided, VECTOR 379/379 vs `mono_g4` 542/543, bound −0.54 pp; the round stays scored as written. `rs13_digest_trace.py` places the capture's head on the tractor's TX log (the archive named by `leg<X>_params.txt`, or `--archive`; by the frame's transport seq off its `rx_daemon.log`) and times a capture with no clean +1 seq step by `synth_fps`. `bracket_deltas.py` prints `!! BASE NEVER LOCKED` (base Δ`clk_demotion_reset` 0 and Δ`fhss_dec_aligned` 0 while the tractor streamed, post `radio_state` 4 on both boards), and its STOP RULE line points at it; no verdict changes. `RS13_RESULTS_TEMPLATE.md`'s pass rule gains a "never locks" row, a proposal the operator agrees, changes or strikes before leg 1. Tests: `test_rs13_scoring_sil.py` 72, `test_bracket_deltas_sil.py` 17.
- [~] FHSS command-delivery and switch legs ("2d on profile 1"), after the
  RS-12.15 reverse-delivery firmware fix. Before it they would measure that
  defect, not VECTOR. Unblocked 2026-10-18: both boards ran `e083ae46`, and
  on profile 1 it delivered 95.7 % to 100 % of the base's commands per leg
  (RS-12.15 above). **Command-delivery legs flown 2026-10-24** (operator's GO; [RESULTS](bench-evidence/bench_session_2026-10-24/RESULTS.md)): profile 1, 2 fps, 300 s, `-ReactiveFire 1 -ProbeEcho 0 -TxBatch 0 -StopDrainS 4`, `mono_g4` and VECTOR interleaved, three legs each (2c_f1, 2b_f1, 2c_f2, 2b_f2, 2c_f3, 2b_f3), both boards on `e083ae46`, kit main `d28bc2ca`. Pass rule written before leg 1: `rs13_probe_score.py --margin 3`. Result: VECTOR 383/384 = 99.7 % vs `mono_g4` 542/543 = 99.8 %, −0.08 pp, one-sided 95 % Newcombe lower bound −0.99 pp > −3 pp: **NOT WORSE**. Leg 2b_f3 is in that pool but fired only 5 PROBEs (4 delivered): the base never locked FHSS on it (open, RS-12.21), so the VECTOR arm has 384 probes, not the ~424 planned; without it, for information only, 379/379, +0.18 pp, bound −0.54 pp. Full legs fired 161-203 PROBEs; the two misses (2c_f3 seq 115, 2b_f3 seq 3) were mid-leg, on the only two legs with tractor `radio_crc_err` 1. Base level −64 dBm / SNR 10 dB. Still open: the switch leg (2d on profile 1), on its own GO.
- [ ] A live web_ui leg (UI-driven switch, web_ui as an uplink actor), after the
  base image rebuild (done 2026-10-14, `0413f3c4dac3`).
- [~] **Bench-kit follow-ups found 2026-10-15 / 10-18 / 10-19 / 10-22 / 10-24** (no radio;
  the 2026-10-18 fixes are in code; first real-board runs 2026-10-19, [RESULTS](bench-evidence/RS_13_range_edge_2026-10-19/RESULTS.md); the 2026-10-19 fixes and the 2026-10-22 readiness-review fixes (log window, stop drain, evidence folder, scorer, results template) are PR #161 (merged, main `d28bc2ca`), first flown 2026-10-24 on six FHSS legs ([RESULTS](bench-evidence/bench_session_2026-10-24/RESULTS.md), "First flight of the #161 kit"; the first-flown-leg item below). Found 2026-10-24 (RESULTS, Anomalies and Next steps): the leg report's A7 head ("first frame heard at seq N") and its capture seq-gap count ignored the u8 seq wrap after a late acquisition (2b_f3: seq 8 was frame #264; 91/96 against `leg_replay`'s 226/231); `frag_gap_report.py` left out the head before the first frame and the tail after the last; the base daemon did not log FAULT URCs (the tractor only in its pipelined-TX wait); and `rs13_probe_score.py` withholds the pooled verdict when a leg fires no probe, so a leg whose base never locks was counted or not by chance. Done in code 2026-10-24 (tested offline only, SIL and replays of the committed archives; not yet used on a flown leg; the scoring-helper row above and the report row below): both daemons log every FAULT_URC as one `FAULT_URC: ... name=` line with the 0x0D decode (RX_SCAN_FAILED, TX_FIFO_RB_MISMATCH or AMBIGUOUS; `test_fault_urc_log_sil.py`, 37 tests); the head is placed on the tractor's TX log (by the frame's transport seq, PR #166 review); a capture with no clean +1 seq step is timed by `synth_fps`; `frag_gap_report.py` prints `head:` and `tail:` lines; and an acquisition check (`acquisition:` first image reception, then ACQUIRED / NOT DETERMINED / `!! ACQUISITION FAILED` on positive evidence only, `!! BASE NEVER LOCKED`, `--void-unlocked`) flags such a leg. The pass-rule clause for it is a proposal in `RS13_RESULTS_TEMPLATE.md`, for the operator to agree, change or strike before the next round's leg 1 (BENCH_RUNBOOK, "A leg", FAULT lines and Base acquisition):
  - [x] ~~`legs/step1_pass.sh` should pass `LIFETRAC_REG_PROFILE`~~ Fixed 2026-10-18 (1 = bw250, 2 =
    bw500). A pass whose boot log shows the `VECTOR budget` clamp line (the old grep missed it) prints a
    WARNING, keeps its files, ends `INVALID` and exits 6. First tractor run 2026-10-19 (bw500): `byte_budget=243 B/frame`, no clamp line, exit 0 `done` (Images item); the exit-6 path did not fire.
  - [x] ~~`legs/scene_check.sh` starts its 10.5 s window before the camera's first frame~~
    ([`preflight_moving`](bench-evidence/bench_session_2026-10-14/step1/preflight_moving_scene.txt)
    reached 7.2 s). Fixed 2026-10-18: the window runs until 10.5 s after the sixth frame
    (the 10 s pair's reference), at most 20 s after the first; no frame within 20 s, or
    fewer than 10, fails with a `NO-FRAMES` reason; the stale `/tmp/scene_check.jpg` is
    removed first. First run 2026-10-19: every scene file has the new line ("camera: first frame 0.5 s after opening /dev/video1",
    the sixth frame 0.2 s and the last 10.7 s after the first); 10 s change: preflight 57.01 %, legs 11.51 / 17.07 / 9.53 / 18.15 % (min 8 %).
  - [x] ~~The harness has no injector hook~~ (leg W's console-tail trigger fired 2 min 41 s late). Done 2026-10-18,
    not yet flown: `-InjectCmd "<script.py> args" [-InjectOn first_frame|fault:<code>[:<sub>|:final]]`, triggered
    on the base from rx_smoke's own log (`bench_tools/inject_watch.sh`) or by a ~2 s PC poll of tractor FAULT
    lines; archived `inject.log`, `inject_trigger.txt` (BENCH_RUNBOOK, "A leg").
  - **Base L072 reset: the gpio163 pulse does not reset it** (since at least 2026-08-02; base `radio_tx_ok`
    0→23→50→122→158 over legs V, W, W2, X, [deltas](bench-evidence/RS_12_15_reverse_delivery_2026-10-18/legs/)).
    The fault is between gpio163 (x8h7 line 3) and PF4: openocd on PF4 does reset it. The harness prints
    `BASE_L072_RESET unverified` and archives `base_gpio163_output=`; score base brackets post − pre
    ([`bracket_deltas.py`](firmware/x8_lora_bootloader_helper/bench_tools/bracket_deltas.py)). Next steps:
    BENCH_RUNBOOK, "L072 resets at leg start". 2026-10-19: `unverified` on all four legs. 2026-10-24: `unverified` on all six legs.
  - **Tractor L072 reset: judged at leg end since 2026-10-18** (`TRACTOR_L072_RESET`, `tractor_ocd_reset.log`, a
    per-leg `OCD_LEG=` tag). It missed on the first leg after each flash reboot (V; O, Q, R, S, T, U) and landed on P
    and Q2 ([ERRATA](bench-evidence/RS_12_15_clock_authority_2026-09-14/ERRATA.md) §1). First real run 2026-10-19: landed on A2c, A2a, A2a2; on A2c2 it matched candidate (c)'s signature, killed by SIGHUP before openocd started (`OCD_EXIT=129`, no openocd banner, [log](bench-evidence/RS_13_range_edge_2026-10-19/legs/legA2c2_tractor_ocd_reset.log); its counters carried over, `legA2c2_deltas.txt`).
    A2c2 was not the first leg after a boot, so that miss did not need a fresh boot; whether the first-leg misses are (c) too is unknown. Fix done offline (bench kit 2026-10-19), flown since 2026-10-24: the harness pushes `bench_tools/ocd_reset.sh` (LF-only), which sets `trap '' HUP` before it forks, and `inject_watch.sh start` does the same before its `nohup`; the offline test reproduces A2c2 with the old inline form and shows the script land (BENCH_RUNBOOK, "L072 resets at leg start", candidate (c)). 2026-10-24: landed on all six FHSS legs, each log with the openocd banner and `OCD_EXIT=0`, no 129 (boards up about 6 days, so not a first leg after a boot). 2026-10-25: R1 (`2c_r1`), the first leg after the flash reboot and the first such leg with the fix in, landed (own `OCD_LEG` tag, banner, PF_4 0 then 1, `OCD_EXIT=0`, [log](bench-evidence/bench_session_2026-10-25/legs/leg2c_r1_tractor_ocd_reset.log)); R2 landed too. One first-leg case; why the earlier first-leg misses happened is still not shown (none kept a log).
  - Seen again for RS-12.21: the post-leg parks took up to three attempts per board (`PARK_TRANSIENT` / `PARK_FAIL`
    while the scan SM was still walking) before `PARK_OK` (`legs/leg*_park.txt`); the end-of-round check read
    `0x80` on both ([check](bench-evidence/RS_12_15_reverse_delivery_2026-10-18/legs/session_end_radio_check.txt)). 2026-10-19: `PARK_OK` on the first attempt on both boards after every leg (`legs/legA2*_park.txt`). 2026-10-24: `PARK_OK` on the first attempt on both boards after all six legs; the end-of-round check-only read `0x80` on both, but 45-50 s after the last park, and that leg's (2b_f3) post brackets read `radio_state` 4 on both boards, so a later read-only `radio_state.py` check is due (RS-12.21).
  - [x] `legs/leg_prep.sh` writes every range-edge leg (profile, codec, probes and length from the tag; `--duration`,
    `--reactive-fire`; capture = leg + 180 s; legs/README.md, "Range-edge legs"), and `legs/stage_boards.sh` stages
    `channel_survey_sniff.py` (2026-10-18, no board). 2026-10-19: of these tags only A2c, A2a, A2c2, A2a2 were still planned; all four flew from it that day (first real run, `legs/legA2*_prep.txt`). 2026-10-22 (PR #161; done in code, tested offline only, not yet run on a board): it writes `-StopDrainS` (4 s on FHSS, 2 s on DTS; `--stop-drain S`, 0 < S <= 30, both codecs of a round on the same value), and the leg scripts refuse an `EVIDENCE_DIR` that holds files tracked by git (`leg_prep.sh` and `stage_boards.sh` exit 7 before any board action; `BENCH_EVIDENCE_APPEND=1` in the environment, on every script of the leg, for a deliberate append; a WARNING when the folder's date is not today; `leg_post.sh` only warns, so the folder never stops its park). The flight `bench.env` still points at the committed `RS_13_range_edge_2026-10-19/legs`: give the next session a new dated folder. Done 2026-10-24: the new folder `bench_session_2026-10-24/legs`; `leg_prep.sh` wrote `-StopDrainS 4` on all six FHSS legs (`stop_drain_s=4` in every params.txt).
  - [x] ~~`legs/leg_replay.py`: TypeError at line 68 (`dr.last_ts` None) after its first line on a capture with no VECTOR frame; `legs/leg_post.sh`: copy the archive's files and run the RS-13 scoring helpers.~~ Fixed 2026-10-19 (no board). `leg_replay.py` prints `digest_ok n/a (no VECTOR frame)`. `leg_post.sh` writes its report and gaps files whole: the old `tee | head -8` cut legs W, X and the four A2* reports at 1024 B. It keeps `leg<X>_replay.txt` and shows a non-zero exit, copies `tractor_ocd_reset.log`, `inject.log` and `inject_trigger.txt`, and runs the scorers into `leg<X>_{probe_score,rf,leak,digest_trace,deltas}.txt` with a `scorer exit codes:` line. `step1_pass.sh` keeps `step1_<tag>_transcript.txt`, ending `step1 exit=<rc>`. `leg_prep.sh` labels the A2* tags for the antennas and accepts an `RS_13_antenna_<date>` EVIDENCE_DIR. Not yet run on the boards. 2026-10-24: ran on six legs; reports whole (1347-1463 B), `scorer exit codes:` all 0.
  - [x] Harness leg end, pushes and clocks: done offline (bench kit 2026-10-19), first leg to confirm (BENCH_RUNBOOK, "A leg"). Log order: it stops the frame source, then the injector, waits out `-StopDrainS` (default 2 s), stops tx_smoke, then rx_smoke, and reads the daemon logs after the stop (`log_window=after_stop`, `stop_drain_s=` in params.txt; the 10-19 legs' +1 base send and `received > sent` were the old read-while-running window). Checked pushes: adb's `N file(s) pushed` line and exit status, then a board md5 of every pushed file against the PC copy (`deploy_md5.txt`, `tractor_deploy_md5=` / `base_deploy_md5=`); a failed push or an md5 mismatch stops the leg at `[DEPLOY]` before any daemon starts (an unreported md5 is a warning only), and the 25 `RemoteException` blocks per transcript should be gone (first leg to confirm). Clock offsets: `tractor_clock_offset_s=` / `base_clock_offset_s=` with their rtt in params.txt and a `CLOCKS` line in LEG CHECKS, read only (no clock is set). SIGHUP: `ocd_reset.sh`, tractor reset item above. 2026-10-22 (PR #161; done in code, offline tests only, not yet run on a board): the window is checked, not assumed. Each docker stop keeps its output and exit status (no more `Out-Null`); `log_window=after_stop` only when both daemon stops worked and both daemon logs hold their SIGTERM shutdown line, else `log_window=after_stop_unverified` with `log_window_detail=`; LEG CHECKS prints LOG_WINDOW green, red (a stop not confirmed) or yellow (a missing shutdown line) with a hint; `feed_stop=` records the frame source's stop (BENCH_RUNBOOK, "A leg", Log window). 2026-10-24, six FHSS legs: LOG_WINDOW after_stop verified on all six (both SIGTERM lines), every push md5-checked (106/106 `ok` per archive), 0 `RemoteException` blocks, both clock offsets numeric.
  - [x] Report and dry-run fixes 2026-10-19 (no radio): `tools/rs12_leg_report.py` prints a `shared-window loss` line (ERRATA §3), its FIRMWARE DROP subtracts the base's own count (the received > sent clamp had replaced it with the TX count: A2c and A2a printed 6, now 5 and 4), and it notes the log window when params.txt lacks `log_window=after_stop` (since 2026-10-22, PR #161, not yet run on a board's legs: on `after_stop_unverified` a `!! LOG WINDOW UNVERIFIED` note worded by `log_window_detail`, below the capture seq-gap line, so it can fall outside `leg_post.sh`'s 8-line excerpt, plus pointers on `received > sent` and FIRMWARE DROP). `tools/vector_dry_run.py` held non-VECTOR key frames to VECTOR's epoch-start limit (A2c rows 490 and 572 were counted over; a `mono_g4` key frame now gets the full limit). 2026-10-24: FIRMWARE DROP 0 on all six `after_stop` legs (`rx_urc_lost` deltas 2/1/0/3/8/1). 2026-10-24, after the round (done in code, tested offline only, not yet used on a flown leg; `test_rs12_leg_report_sil.py` 54 → 87 tests, new `test_frag_gap_report_sil.py` 8): `rs12_leg_report.py` places the `--capture` head on the tractor's TX log (`txdone_arrival`, by the params.txt clock offsets or, in older archives, the daemons' start times, matching the frame's transport seq off the base's `published` line, not its TileDeltaFrame seq, the camera's own counter (PR #166 review); after a u8 wrap it names the tractor's frame, 2b_f3 #264, and it reads AMBIGUOUS with no counting figure when it cannot place it or the two seqs differ, whatever the seq), adds a `tractor TX log:` line (2b_f3: 601/606 never reached the capture; the share withheld, the line in trains, when the TX log shows a batched train), times a capture with no clean +1 seq step by `synth_fps` (2b_f3: 226/231), and on profile 1 prints an `acquisition:` line (n/a on other profiles; the base's first image reception after its profile-1 activation against the 120 s scan budget) and a verdict line under it on positive evidence only (review; read up to any profile switch, and silence a lock, a FAULT_URC-logging daemon or the base bracket contradicts is NOT DETERMINED): `!! ACQUISITION FAILED` there and at the end of the report's first line, which `leg_post.sh`'s 8-line excerpt shows, else `confirmed acquisition: ACQUIRED` (a base-bracket demotion or ≥ 25 % of the tractor's fragments decoded) or `NOT DETERMINED`; the base's 0x0D `FAULT_URC:` lines listed; exit code unchanged; 2b_f3: 138.1 s, FAILED on its stats counter (`rx_frames=0` at +130.2 s) and its `frag_arrival` lines; legs 1-5: 15.3-75.0 s, ACQUIRED). `frag_gap_report.py` prints `head:` and `tail:` lines (2b_f3: 138.1 s after the base's activation and 131.6 s after the tractor's first txdone; 55.9 s before its last txdone, 62.7 s before the base daemon's stop); a leg with fewer than two fragments still gets no command-plane tally and exits 1. Replayed over every committed archive: no old line or exit code changes except on 2b_f3; after the review only the acquisition lines change (ACQUIRED on 38 FHSS archives, NOT DETERMINED on four 07-24 bring-up legs that decoded 0-4.2 % of the tractor's fragments and on a 07-26 leg that switched to DTS 7 s in, FAILED on 2b_f3 only), no head, TX-log or loss line.
  - [x] First flown leg on the 2026-10-19 kit (PR #161, with the 2026-10-22 fixes): confirm base brackets == base sends on air, received <= sent, TRACTOR_L072_RESET landed with banner, deploy_md5 all ok, no `RemoteException` block in the transcript, both clock offsets numeric, LOG_WINDOW after_stop (both stops confirmed and both SIGTERM shutdown lines), on a `-ReactiveFire 1` leg every base `command TX opcode=` 0x69 (except a 2d leg's 0x63), then the leg-end park and `power_up_guard.sh --check-only` at least ~2 min after the daemons stop (a park readback right after the stop is not authoritative; BENCH_RUNBOOK, "A leg", first flown leg) (and see whether FIRMWARE DROP falls to about the rx_urc_lost level, 0-2 on the 10-18/10-19 legs: a prediction, not a measurement). **Done 2026-10-24** (six FHSS legs; [RESULTS](bench-evidence/bench_session_2026-10-24/RESULTS.md), "First flight of the #161 kit"): base brackets = base sends on air and received <= sent on all six; TRACTOR_L072_RESET landed with the banner and `OCD_EXIT=0` on all six; deploy_md5 all ok; 0 `RemoteException` blocks (25 per transcript on 10-19); clock offsets numeric; LOG_WINDOW after_stop with both stops and both SIGTERM lines; every base command 0x69 (161/191/179/188/203/5); no PROBE tail; FIRMWARE DROP 0 on all six (the prediction held). Park: `PARK_OK` on attempt 1 after every leg; the check-only (15:44Z, both `0x80`) came 3 min 19-24 s after the last daemons stopped, as asked, but only 45-50 s after the last park, and that leg's post brackets read `radio_state` 4 (RX_CONT) on both boards; the later read-only re-check (`power_up_guard.sh --check-only`, 17:05Z, 80 min after the last park) read `0x80` on both. Not tested: a first leg after a boot (boards up about 6 days). Next first flown leg, for the 2026-10-24 acquisition changes (done in code, tested offline only, not yet used on a flown leg): `FAULT_URC:` lines in both daemon logs and no traceback; on an FHSS leg the base's 0x0D RX_SCAN_FAILED lines before its first frame (a prediction) and the report's `acquisition:` line with `confirmed acquisition: ACQUIRED` under it; the head placed by the clock offsets (by its transport seq) with its `tractor TX log:` line; `head:` and `tail:` in `leg<X>_gaps.txt`; a `base acquisition:` line in each FHSS block of `leg<X>_probe_score.txt` (BENCH_RUNBOOK, "A leg", first flown leg after the 2026-10-24 acquisition changes).
- [ ] **Production camera unit, 40 B VECTOR cold budget** (found 2026-10-18,
  no radio). The tractor image `b2a3c8070240` has no `lora_proto.py` (its
  build context is `firmware/tractor_x8`), so without the bench's `/work`
  mount `camera_service` holds VECTOR to its `n_fragments * 40` = 40 B
  fallback until a `link_budget` arrives: the boot-started unit logged
  "VECTOR budget 40 B (one fragment) until link_budget arrives (provisional
  None B)"
  ([log](bench-evidence/bench_session_2026-10-14/power_cycle_2026-10-18/01_tractor_camera_stop.txt)).
  No harm today (it boots in mode 0 and is stopped at every bench power-up).
  Before any production VECTOR leg, put `lora_proto.py` in the tractor
  image, or make `camera_service.py` (its link-budget code imports
  `lora_proto` itself) and `x8_image_pipeline/fragment.py` stop depending on
  it.
- [ ] Production-stack VECTOR legs, after B1, RS-9.2/9.4 and a production-legal
  DTS carrier (RS-11.7). The boards run the bench (register-write diag) L072
  build.

**Phase 0 — decisions**

- [ ] OSE sign-off on D-VS1 to D-VS9 (D-VS3/D-VS3a withdrawn)

**Phase 1 — SIL + Vector Lab on the base website** (needs no radio)

- [~] Shared pure-stdlib codec `base_station/image_pipeline/vector_scene/` — `codec.py` landed (#135; mirrored on the tractor as `vs1_codec.py`, parity test); `scene_state.py`, `extract.py`, `selfmask.py`, `self_model_geom.py` not written
- [x] `opencv-python-headless` in `base_station/requirements-dev.txt` (`4.14.0.94`, the CI pin; numpy landed with #130)
- [~] `base_station/image_pipeline/vector_scene_store.py` landed (#135, fixed in #138); `self_model.py` not written
- [~] Snapshot keys `vector_scene`, `self_model`, `safety_detector` landed (#135); `encode_mode` names the codec of every received frame (2026-10-14, desk check C19, `test_web_ui_vector.py`); `vector_scene` gained `frame_age_ms` and `loss` for the banner; `safety_detector` follows the codec, not §7.5's "no pixels younger than 3 s" (spec or code to change)
- [~] `web/img/vector_renderer.js` on its own overlay canvas and badges 7 `VECTOR` / 8 `MODEL` in `badge_renderer.js` landed (#135); the RS-13.2 rehearsal fixes landed 2026-10-14 (banner "· age · loss", chips clear of the console chrome, safety chip, rule 1); rule 5 (old clients, F4) and `self_model_overlay.js` not written
- [ ] Vector Lab: `/vector_lab` page, `/api/vector_lab/*`, `vector_lab` sidecar worker, `tools/feed_canvas.py` on `lab/*` topics, bounded hand-drawn self-mask
- [x] **B2** `EncodeMode.VECTOR = 9` in `lora_proto.py` and **B3** the codec-6 branch in `frame_format` (#135); **B7** `register.py` sign and confidence (#130, merged)
- [ ] Degradation ladder V0–V3 (the encoder has per-level frame/carousel/repeat parameters; only V0 has ever been seen on air, and nothing selects a level yet) (`VECTOR_SCENE.md` §4.5): frame-size / carousel / repeat / detail per level, loss from the VS frame `seq`, SNR margin from `RX_FRAME_URC`, level carried as the band of the `0x63` quality byte (one mapping, §4.5.4), tractor self-select from received-frame SNR and heartbeat silence (`LINK_HB` every 5 s of command silence; no silence-based step without it)
- [~] Tests — landed: `test_vector_codec.py`, `test_frame_format_vector.py`, `test_vector_encoder.py`, `test_register.py`, `test_vector_scene_store.py`, `test_web_ui_vector.py`, `test_vector_interop.py`, `test_vector_sync.py` (#138), `test_vector_fastpaths.py`, `test_vector_dry_run_sil.py`; still to write: `test_vector_codec_fuzz.py` (fuzz cases live in `test_vector_codec.py` for now), `test_vector_policy_sil.py`, `test_vector_degradation_sil.py`, `test_self_model_sil.py`, `test_vector_lab_routes.py`

**Phase 2 — strict-path integration + bench legs**

- [x] `camera_service.py`: mode 9, codec 6, the encoder branch, quality byte → detail level (#135; on air in RS-13.1)
- [x] `image_rx_daemon.py`: `_CODEC_NAMES[6] = "vector"`, mode-aware ack clamp (#135; `rx_codec_name: vector` on air)
- [x] `web_ui.py`: codec-6 frames to the store, `_tile_stale_worker` gated off in VECTOR, `"vector"` choice with its 60–100 detail dial, `settings.html` (#135). The deployed base image predates it (RS-13.2 item above)
- [~] **B1** deploy the daemons in the stock compose/systemd config (RS-4.8): not done, every on-air result is from the bench harness. **B6** numpy/OpenCV declared in `firmware/tractor_x8/requirements.txt`; image `2727dfd36f9f` built with them on the base X8 (cv2 5.0)
- [ ] **B4** D-VS6 encode floor in `AutoRadioPolicy` (lock loss now; loss-driven once the RS-12.20 gap detector lands); D-VS6b tractor self-select; **B5** AE/AWB lock
- [x] Bench legs `bench-evidence/RS_13_vector_scene_2026-09-26/RESULTS.md` (RS-13.1, #139): camera workload, p2 and p1, 1 fps and 2 fps, frames published, fragment loss and the switch against `mono_g4`; no storm signature on FHSS. **Command delivery was not measured** (no base commands on 2a/2b/2c) — it moves to the antenna DTS legs above (2026-10-19; it was the range-edge session's 0 dB step); measured there 2026-10-19 on DTS: VECTOR 433/433 vs `mono_g4` 418/420, Fisher p = 0.242, not worse ([RESULTS](bench-evidence/RS_13_range_edge_2026-10-19/RESULTS.md)); FHSS still to measure
- [-] Range-edge leg with the RF attenuator (3 dB steps): not planned (no attenuation equipment, operator 2026-10-19). It was to give the level reached, VS frames/s and command delivery per step, against `mono_g4`, and the campaign's first field-range data (`VECTOR_SCENE.md` §8.6). Range data now needs a real distance test with natural path loss.

**Phase 3 — self-model**

- [ ] `DESIGN-STRUCTURAL/openscad/export_viz_bodies.scad` + `tools/build_self_model.py` → `web/models/self_model_v25.json` (visualisation only)
- [ ] Camera bracket in CAD; lock the varifocal zoom; `CALIBRATION.md` §6 intrinsics/extrinsics (ChArUco + `solvePnP`, ≤ 2 px); **B9**
- [ ] Arm pivot hall sensor on Opta AI6 (D-VS5), polled at ≥ 20 Hz and forwarded to the X8
- [ ] Structural self-mask anomaly test; arm-only dynamic mask; bucket never masked

**Phase 4 — optimise**

- [ ] Ground-plane homography, EDPF edges, closed-form L4 / Delaunay detail, diffusion-curve rendering, range coding, optional `.glb` + vendored three.js
- [ ] Cross-frame XOR parity for VS frames (§4.5.5), after a bench leg shows it earns its airtime

**Radio — coordinated modem-rung switch (D-VS8; spec in [VECTOR_SCENE.md §4.6](VECTOR_SCENE.md#46-coordinated-modem-rung-change-the-d-vs8-protocol))**

- [ ] **Gate:** RS-7/RS-8 authentication of the `0xFB` command path before `RUNG_REQ`/`RUNG_CONF` are honoured over the air — a rung change moves the receiver, so an unauthenticated one is a link-disruption command (D-VS8 cons); until then this whole checklist is bench-only

- [ ] **L072:** `CFG_KEY_MODEM_RUNG` (SF7/8/9 within the active profile) applied through `sx1276_set_sf_bw_cr_checked()` with the airtime invariant and the legal-dwell accountant; scheduled apply at `{epoch, hop_idx}` (FHSS) or `delay_ms` (DTS); rung as an additive schema-2 hop-header field (not in `profile_id`'s spare bits, which schema-1 parsers would reject); rendezvous beacon (12 B `RUNG_HELLO` on the slowest rung's fixed rendezvous channel every 10 s; a full-hop-set sweep when deaf); rung-aware cold-start scan (park on the rendezvous channel first); `bench/host_proto` vectors for the key, the schema-2 field, the scheduled apply and legal dwell at SF9
- [ ] **Base (`lora_proto.py`, `image_rx_daemon.py`, `web_ui.py`):** opcodes `0x6D RUNG_REQ`, `0x6E RUNG_ACK` (with `status`), `0x6F RUNG_CONF`, `0x70 RUNG_HELLO` (alternating slots), `0x71 LINK_HB`; every base copy 1.0 s apart through the shared command gate; the flow (apply instant carried in `RUNG_CONF`, per-copy DTS delay, lease on the new rung), `T_conf` 10 s / `T_revert` 5 s (600 ms once the drive plane is on air) / `T_lease` 15 s / `T_cool` 60 s / `T_hb` 5 s / `T_deaf` 10 s; parked rendezvous listening when deaf; rung ladder in `AutoRadioPolicy` (down at < 3 dB margin for 2 windows with the vector ladder at V2 and the tractor stopped; up after 6 windows; profile switch resets the rung); "rung" chip beside the profile selector; audit events
- [ ] **Tractor (`image_tx_daemon.py`, `camera_service.py`):** ACK/HELLO handling (own slots, lease), scheduled apply, `tractor/link_budget` republished per rung, retained `tractor/link_rx` status (last command heard, SNR, rung, queue depth) for `camera_service`, the beacon sweep when deaf, `T_deaf` 60 s rendezvous fallback (12 missed heartbeats; bench-only until D-VS9)
- [ ] **SIL:** `test_rung_switch_sil.py` modelled on `test_link_tune_sil.py`: every failure row of §4.6.8 including the lost-reply sequence (converges within `T_revert` + `T_lease`), timers counted from the apply instant and the 1.0 s gate, hysteresis, no request while moving, budget update after a switch, schema-2 header field round trip
- [ ] **Bench legs:** (1) switch leg at each rung pair, scored on proven-switch time and frames lost during the switch; (2) rendezvous leg (park one board mid-session; re-found within `T_deaf` + 10.5 s); (3) ~~the range-edge attenuator walk-down with rung changes allowed~~ not planned (no attenuation equipment, operator 2026-10-19); a distance test with rung changes allowed would replace it

**Control plane (D-VS9):** revive firmware Batch 2 (reserved control slot, mute gate, skip/ditto) sized per rung, and fix the FHSS reverse direction (reserved reverse slot or base clock authority) before the drive plane ships; see `VECTOR_SCENE.md` §7.4.

**Field-use preconditions carried from the design:** **B8** a tractor-side person detector (both NanoDet backends return `[]`); **B11** the hydraulic drive plane (RS-9) with the D-VS4 speed cap; **B10** base → tractor command delivery on FHSS.


## Phase 0 — Hardware procurement & shop setup

### Tractor node hardware

- [ ] Order Arduino Portenta Max Carrier (ABX00043)
- [ ] **Order Arduino Portenta X8 (ABX00049)** — same SKU as base station. Canonical per [MASTER_PLAN.md §8.9](MASTER_PLAN.md); the X8's onboard STM32H747 co-MCU runs the realtime M7+M4 firmware bare-metal, and the i.MX 8M Mini side gives Linux/SSH/MIPI camera.
- [ ] Order LoRa SMA whip antenna (915 MHz, 3 dBi) — ANT-8/9-IPW1-SMA or equivalent
- [ ] Order cellular SMA antenna (700–2700 MHz)
- [ ] Order **SparkFun NEO-M9N Qwiic GPS — SMA variant (GPS-15733, ~$75)** + panel-mount SMA bulkhead (~$5) + a second 50 mm Qwiic cable (~$1). Daisy-chains off the BNO086 on the same MCP2221A bus, so no extra USB port or driver work. Onboard SMA jack means the cab-roof antenna feedline runs straight to the enclosure wall — no U.FL pigtail. See [HARDWARE_BOM.md Tier 1](HARDWARE_BOM.md#tier-1--tractor-node-portenta-max-carrier--portenta-x8--arduino-opta).
- [ ] Order cab-roof antenna mounting bracket + N-bulkhead pass-through
- [ ] Activate Cat-M1 IoT SIM card (Hologram, Soracom, or equivalent)
- [ ] Order industrial microSD 32 GB
- [ ] Order EMI filter / ferrite beads for 12 V input
- [ ] Order master battery cutoff switch (Blue Sea or equivalent)
- [ ] Order ATC blade fuse holder kit + assorted fuses (5/10/20 A)
- [ ] Order 18650 LiPo cell (3500 mAh, protected) + TP4056 charger module
- [ ] **Order Arduino Opta WiFi (AFX00002)** — industrial PLC, runs Modbus slave for valve I/O
- [ ] **Order Opta Ext D1608S** expansion (8× relay outputs + 8× digital inputs)
- [ ] **Order Opta Ext A0602** expansion (6× analog inputs + 2× 0–10 V analog outputs for Burkert 8605)
- [ ] Order DIN rail 35 mm × 300 mm + end stops for in-enclosure mounting
- [ ] Order RS-485 cable + 120 Ω termination resistors (×2) for Max Carrier J6 ↔ Opta link
- [ ] Order **engine-kill automotive relay** (30 A SPDT, e.g. Bosch 0332019150) — wired through an Opta D1608S relay channel
- [ ] Order **Phoenix Contact PSR safety relay** (PSR-MC38 or equivalent dual-channel monitored)
- [ ] Order signal-conditioning components for the analog inputs already covered by Opta A0602 (only needed if external transducers require scaling beyond A0602's 0–10 V / 4–20 mA ranges)
- [ ] Order status LED panel (3× 12 V panel-mount: POWER / LINK / FAULT)
- [ ] Order 12 V piezo buzzer (panel-mount)
- [ ] Order Deutsch DT connector kit + crimp tool (rent or buy)
- [ ] Order IP65 enclosure ~250×200×100 mm + rubber-bobbin vibration mounts
- [ ] Order conformal coating spray (MG Chemicals 419 acrylic or equivalent)
- [ ] Order cable glands (M16/M20 IP68, ×6)

### Tractor-side sensors and cameras

See the sensor/cabling discussion in [HARDWARE_BOM.md § Notes on substitutions](HARDWARE_BOM.md#notes-on-substitutions) and [TRACTOR_NODE.md § Telemetry sources](TRACTOR_NODE.md). USB UVC is the easy path — the Linux mainline `uvcvideo` driver enumerates any UVC webcam as `/dev/video0` with no custom driver work; MIPI CSI is faster/lower-latency but requires Yocto device-tree overlays so it lands in Phase 2 once the USB pipeline is proven.

- [ ] Order **USB UVC webcam** for first-light video — Logitech C920 (onboard H.264 hw-encode, ~$70) or ELP-USBFHD06H (M12, IP67, ~$90 if you need a sealed connector). UVC = no driver install on the X8 Yocto image.
- [ ] Order **panel-mount USB-A bulkhead** + cable gland to bring the webcam cable through the IP65 enclosure wall (consumer USB cables are not field-sealed).
- [ ] Order **Adafruit MCP2221A breakout (4471, ~$8)** — USB ↔ I²C bridge with Stemma QT/Qwiic. Mainline `hid-mcp2221` driver, no install on the X8 Yocto image. Hosts the IMU on the **Linux side**, not the M7.
- [ ] Order **SparkFun Qwiic 9DoF IMU — BNO086 (DEV-22857, ~$30)** with on-chip sensor fusion (quaternion straight out, no Madgwick/Mahony work). Used for tip-over warning, heading hold, vibration logging.
- [ ] Order **Qwiic / Stemma QT 50 mm cable** for MCP2221A → BNO086 link.
- [ ] *(Production-build hardening)* Order **USB galvanic isolator** (ADuM3160-based, ~$25) for inline use between the X8 USB port and the MCP2221A in the noisy tractor enclosure. Optional for bench bring-up.
- [ ] Order **2× hydraulic pressure sensors**, 0–250 bar 4–20 mA output with M12-A 4-pin cordsets (~$40 each). Wires into Opta A0602 analog inputs (`hyd_supply_psi` 0x0103 / `hyd_return_psi` 0x0104 per [TRACTOR_NODE.md Modbus map](TRACTOR_NODE.md#modbus-rtu-register-map-max-carrier--opta)).
- [ ] *(Phase 2, optional)* Order **MIPI CSI camera** — Arducam IMX219/IMX477 with 22-pin FFC ribbon (~$30–60). Requires building a Yocto image with the camera device-tree overlay enabled; track separately in `RESEARCH-CONTROLLER/VIDEO_COMPRESSION/`.
- [ ] *(Phase 2, optional)* Order **PoE IP camera** (Reolink RLC-510A or equivalent) if night vision / IR / single-cable PoE is wanted — pulled by FFmpeg/GStreamer from RTSP on the X8.

### Industrial cabling and connectors

- [ ] Order **Deutsch DT04-5P connector kit** + crimp tool for engine CAN harness (already covered above for the generic DT kit; verify 5-pin J1939 variant is in the kit).
- [ ] Order **M12-A 5-pin cordsets** (TURCK or Phoenix Contact, preassembled, 2 m) for RS-485 master ↔ Opta — preferred over field-terminated cable. Quantity 2.
- [ ] Order **M12-A 4-pin cordsets** for the 2× hydraulic pressure sensors (matching the sensor side).
- [ ] Order **M12 X-coded → RJ45 field plug** + Cat6a cable for IP camera or dev laptop Ethernet drop into the enclosure.
- [ ] Order **Hammond 1554/1555 polycarbonate IP66 enclosure** (or upgrade the existing IP65 spec) sized to fit Max Carrier + Opta + D1608S + A0602 + IMU breakout on a single DIN rail.
- [ ] Order **inline 5 A automotive blade fuse holder + TVS diode** (e.g. SMBJ33A) for the 12/24 V power feed — load-dump protection.

### Base station hardware

- [ ] Order second Arduino Portenta Max Carrier (ABX00043)
- [ ] Order Arduino Portenta X8 (ABX00049)
- [ ] Order 8 dBi 915 MHz omni mast antenna (L-com or equivalent)
- [ ] Order LMR-400 coax cable (3 m, SMA-M to N-M)
- [ ] Order N-female bulkhead lightning arrestor
- [ ] Order ~3 m galvanized mast + ground rod
- [ ] Order second cellular SMA antenna + activate second Cat-M1 SIM
- [ ] Order indoor 12 V / 5 A power supply
- [ ] Order mini UPS (12 V, 30 min runtime)
- [ ] Order indoor ventilated enclosure
- [ ] Order Cat6 Ethernet cable (5 m)
- [ ] **Order [Coral Mini PCIe Accelerator](https://coral.ai/products/pcie-accelerator/) (~$25)** — *strongly recommended optional* per [MASTER_PLAN.md §8.19](MASTER_PLAN.md). Unproven on the Max Carrier — the Phase 1 validation spike below decides whether this stays in the BOM, gets swapped for the Coral USB Accelerator, or is dropped entirely.
- [ ] *(Spike-conditional)* Order [Coral USB Accelerator](https://www.digikey.com/en/products/detail/coral/G950-01456-01/10256669) (~$60) **only if** the Mini PCIe spike fails
- [ ] *(If Coral fitted)* Order ~15×15×8 mm stick-on aluminium heatsink for the Edge TPU package
- [ ] **2-day validation spike (gate before BOM lock):** install Coral Mini PCIe in the Max Carrier; confirm PCIe enumeration in `lspci`, `gasket`/`apex` driver loads against the X8 Yocto kernel, sustained 30-min inference without thermal throttle, slot power budget adequate. Document outcome in [HARDWARE_BOM.md](HARDWARE_BOM.md). On failure, repeat with the USB Accelerator; on second failure, ship CPU-only and degrade the image pipeline per [MASTER_PLAN.md §8.19](MASTER_PLAN.md).

### Handheld hardware

- [ ] Order Arduino MKR WAN 1310 (ABX00029)
- [ ] Order 1/4-wave 915 MHz whip antenna with u.FL or pigtail
- [ ] Order dual-axis analog joysticks (×2)
- [ ] Order 22 mm latching mushroom E-stop
- [ ] Order momentary push buttons (×4, IP67 tactile)
- [ ] Order SSD1306 OLED 128×64 I²C
- [ ] Order 1S 2000 mAh LiPo battery
- [ ] Order USB-C panel-mount breakout
- [ ] Order IP54 handheld enclosure (Hammond/Polycase ~120×80×40)
- [ ] Design custom PCB for joystick interface to MKR (KiCad)
- [ ] Order PCB from OSHPark or JLCPCB (5-pack)

### Development gear

- [ ] Order RTL-SDR USB receiver (NooElec) for LoRa packet sniffing
- [ ] Order Saleae Logic 8 (or clone) for latency measurement
- [ ] Identify spectrum analyzer rental/borrow source for FCC EIRP verification
- [ ] Order bench power supply (0–30 V, 0–5 A) if not already in shop
- [ ] Order 50 Ω SMA dummy loads (×2, 5 W rated)

### Spare parts (highly recommended)

- [ ] Order ×2 of each: Max Carrier, MKR WAN 1310, Portenta X8
- [ ] Order ×2 spare LoRa antennas, cellular antennas, joysticks, OLEDs

---

## Phase 1 — Bench bring-up

**2026-05-04 bench status:** two Portenta X8 + Max Carrier stacks have
been flashed with the `tractor_h7` M7 image at `0x08040000`. Both M7
cores reached `loop()` and advanced SRAM4 liveness with CFSR/HFSR = 0
using the X8 no-USB, bit-banged-SPI, nonce-PRNG bring-up image. This is
partial W4-pre evidence only; USB-CDC, rail, blink/echo, stock M7<->M4
handshake, and W4-00 TX/RX burst evidence are still open. Newer radio
diagnostics enqueue frames but fail before TX start (`stageMode(TX)`
returns `-16`; direct SX127x register snapshots are zero), so the Max
Carrier LoRa interface must be revalidated before W4-00. Details:
[`../AI NOTES/2026-05-04_Portenta_X8_M7_W4_Pre_Bringup_Status.md`](../AI%20NOTES/2026-05-04_Portenta_X8_M7_W4_Pre_Bringup_Status.md).
*Superseded (2026-10-04):*
- The M7 runs stock Arduino x8h7 again. `stm32h7-program.service` reprograms
  it from `/usr/arduino/extra`, and the bridge has worked since 05-13.
- The radio path moved to X8 Linux on `/dev/ttymxc3`, so `tractor_h7` runs
  nowhere.
- The M4 slot (H747 bank 2) may still hold a May bench sketch.

See [BENCH_BOARDS.md](firmware/x8_lora_bootloader_helper/bench_tools/BENCH_BOARDS.md).

- [ ] Set up shared Git repo with subfolders for `firmware/handheld_mkr`, `firmware/tractor_h7` (runs on the X8's onboard STM32H747 co-MCU), `firmware/tractor_opta`, `firmware/tractor_x8` (Linux services), `firmware/common`, `base_station/` (Docker compose root). Per [MASTER_PLAN.md §8.2](MASTER_PLAN.md), there is **no `firmware/base_*/` target**. 2026-05-04 interface update: revalidate the original "Linux drives SX1276 directly over SPI" assumption for the Max Carrier; Arduino's X8 gateway example drives the onboard Murata LPWAN module as an AT modem on `/dev/ttymxc3` with reset on `/dev/gpiochip5` line 3.
- [ ] Set up PlatformIO with Portenta X8 + MKR WAN 1310 + Opta board support
- [ ] Set up Arduino-CLI CI (extend existing [ARDUINO_CI.md](ARDUINO_CI.md) setup)
- [ ] **Tractor:** verify Max Carrier + X8 boots, M7 blink works on the X8's onboard H747 co-MCU, M4 blink works
- [ ] **Tractor:** verify LoRa TX/RX from M7 with RadioLib at 915 MHz, **SF7 / BW 250 kHz / CR 4-5** per [LORA_PROTOCOL.md](LORA_PROTOCOL.md) / [DECISIONS.md](DECISIONS.md) D-A2. 
  **2026-05-04 update:** Definitive confirmation received: The Max Carrier physically does not route the Murata module's SPI pins. It acts purely as a UART AT modem (19200 or 115200 baud). Raw `RadioLib` SPI control is impossible. The tractor M7 firmware must be refactored to use `Serial3` (or the equivalent Linux X8 serial endpoint) and AT commands (e.g. `AT`, `AT+VER?`, `AT+APPEUI`, etc).
  **2026-05-09 update:** This item is superseded by Method G custom firmware on the Murata L072. The qualified path is now X8/H7 → AN3155 UART bootloader → custom [`murata_l072/`](firmware/murata_l072/) firmware at `921600 8N1`, not RadioLib on exposed SPI and not production AT control. Phase 0 is green after a **20/20 PASS** flash stress run. The next hardware gate is Phase 1 Stage 1 bring-up: flash the custom binary, capture `BOOT_URC`, and prove live SX1276 register access using [`firmware/x8_lora_bootloader_helper/method_g_stage1_probe.py`](firmware/x8_lora_bootloader_helper/method_g_stage1_probe.py). X8-side one-shot runner: [`firmware/x8_lora_bootloader_helper/run_method_g_stage1.sh`](firmware/x8_lora_bootloader_helper/run_method_g_stage1.sh). Windows host launcher: [`firmware/x8_lora_bootloader_helper/run_method_g_stage1_end_to_end.ps1`](firmware/x8_lora_bootloader_helper/run_method_g_stage1_end_to_end.ps1). Windows build helper: [`firmware/murata_l072/build.ps1`](firmware/murata_l072/build.ps1). Current launcher also pulls Stage 1 logs into [`bench-evidence/`](bench-evidence/) for the run.
  **2026-05-09 Stage 1 run result:** Custom `murata_l072` firmware now builds on Windows and stages to the X8 automatically. The STM32 ROM bootloader still NACKs both global **Extended Erase** and global **Standard Erase** payloads, but the helper flasher now succeeds by erasing only the required flash pages. The flash/boot path itself is therefore validated: a direct `hello.bin` run through the same helper flow produced the expected hello-world output on `/dev/ttymxc3`. The remaining blocker is the custom firmware boot path, not AN3155 flashing: after a successful flash and user-app boot pulse, the custom image produces no `BOOT_URC`, no `VER_URC`, and no ASCII AT fallback response at `921600 8N1`. Until that silence is explained, the W1-7 gate cannot pass. Evidence captured under [`bench-evidence/`](bench-evidence/).
  **2026-05-09 Stage 1 delta update:** Unified flash-layout remediation has been applied (`memory_map.h`, linker, startup/static asserts), and an additional startup blocker was fixed: STM32L072 HSI16 `RCC_CR` bit definitions were corrected to `HSION=bit0` and `HSIRDY=bit2`. Rebuilt firmware now shows deterministic post-boot serial output at `19200 8N1` during the pre-probe window (instead of full silence), proving execution reaches startup diagnostics. W1-7 remains open because the host binary protocol at `921600 8N1` is still not observed (`BOOT_URC` timeout); current work is focused on startup-to-host-UART handoff timing/framing.
  **2026-05-09 Stage 1 rerun (post-beacon-timing patch):** startup beacon duration was reduced so diagnostics do not hold the line for tens of seconds before protocol bring-up. W1-7 still fails (`BOOT_URC` timeout), and this rerun captured no bytes during the pre-probe `19200 8N1` window. Latest evidence folder: [`bench-evidence/T6_bringup_2026-05-09_131716/`](bench-evidence/T6_bringup_2026-05-09_131716/). Immediate next action is explicit startup-to-`host_uart_init()` transition instrumentation.
  **2026-05-09 Stage 1 rerun (dual-UART host fallback):** `host_uart` now initializes both Murata-side UART candidates (`LPUART1` and `USART1`) concurrently, mirrors outgoing bytes on both, and ingests RX IRQ bytes from both to eliminate PA2/PA3 vs PA9/PA10 routing uncertainty. Bench rerun still fails W1-7 with unchanged probe behavior: no `BOOT_URC`, no `VER_URC`, no ASCII AT fallback bytes, and timeout waiting for response type `0x81` at `921600 8N1` after successful flash + boot pulse. Evidence: [`bench-evidence/T6_bringup_2026-05-09_132507/`](bench-evidence/T6_bringup_2026-05-09_132507/) (manual Stage 1 log and pulled OpenOCD/flash logs).
  **2026-05-09 Stage 1 rerun (ordered breadcrumbs + early split UART capture):** firmware instrumentation was added around `safe_mode_listen`, `platform_clock_init_hsi16`, `host_uart_init`, and `host_cmd_init`, and the X8 harness now captures the UART immediately after reset at both `19200` and `921600`. W1-7 still fails, but the failure signature is sharper: earliest `19200 8N1` capture shows non-text garbage, early `921600 8N1` capture shows a burst of `0x00` bytes only, and by the time the active probe opens there is no valid `BOOT_URC`, no `VER_URC`, and no ASCII fallback response. Evidence: [`bench-evidence/T6_bringup_2026-05-09_133825/`](bench-evidence/T6_bringup_2026-05-09_133825/). Immediate next action is to inspect the first transmit path after `host_uart_init` for a zero-byte flood / TX-low condition rather than continuing to treat the symptom as total silence.
  **2026-05-09 Stage 1 rerun (decoded startup frames, unresolved host->Murata RX):** Harness corrections are now confirmed with decoded wire evidence: early capture contains `FAULT_URC(0xF1)` + `BOOT_URC(0xF0)` + `FAULT_URC(0xF1)`, so startup and `host_cmd_init()` are executing and TX from Murata to X8 is proven. `BOOT_URC` payload indicates `radio_ok=0`, `radio_version=0x00`, protocol/schema version 1, and `clock_source_id=1` (HSI fallback). Remaining blocker is active request path only: `VER_REQ` still times out waiting for `VER_URC`; ASCII fallback also observes no bytes. A targeted firmware change was tested in `firmware/murata_l072/host/host_uart.c` to disable `USART1` RX/IRQ (retain TX mirror, LPUART1 RX only) to eliminate double-ingest possibility; behavior did not change on bench. Current priority is proving whether X8 TX bytes are physically/logically reaching LPUART1 RX after probe open/flush.
  **2026-05-10 Stage 1 (ROOT CAUSE IDENTIFIED & FIXED):** After detailed code audit against STM32L072 RM0367 vector table, identified definitive root cause of RX silence: **interrupt numbers in stm32l072_regs.h and vector table were off by one**. STM32L072 has IRQ19=RESERVED (no peripheral), but firmware defined USART1_IRQn=26U (should be 27U), USART2_IRQn=27U (should be 28U), RNG_LPUART1_IRQn=28U (should be 29U). This caused `platform_irq_enable(USART1_IRQn)` to enable NVIC bit 26 (SPI2) instead of bit 27 (USART1), so UART RX interrupts were masked. Additionally, `startup.c` vector table jumped directly from `TIM7_IRQHandler` to `TIM21_IRQHandler` with no reserved slot, shifting all subsequent handlers left by one position. **Fixes applied (all committed):**
    1. `stm32l072_regs.h` lines 21–22: Fixed RCC bits HSION→(1<<0) and HSIRDY→(1<<2)
    2. `stm32l072_regs.h` lines 232–234: Fixed USART1/2/LPUART1 IRQ numbers (+1 each)
    3. `startup.c` vector table: Added `0,` reserved entry between TIM7 and TIM21
    4. `host_uart.c` RNG_LPUART1_IRQHandler: Moved error check BEFORE RXNE loop (prevents corrupted bytes from reaching COBS decoder)
    5. `host_uart.c` HOST_UART_RX_ECHO_DIAG: Disabled echo to eliminate TX contention
  **Rebuild result:** Firmware 14492 bytes (clean compile, no errors). Flash verified PASS via STM32 AN3155 bootloader (11 s completion). Boot pulse confirmed via OpenOCD (PA11 LOW → NRST pulse → firmware runs).
  **Current status (2026-05-10 post-fix):** Flash + boot PASS; early `19200 8N1` capture confirms startup diagnostics execute (no longer all-zero/garbage); SPI/AT fallback testing confirms X8↔L072 UART path is electrically open and firmware responds to command bytes (ATI echoed, AT+VER? echoed back). **Binary VER_REQ probe still times out on VER_URC.** Investigation revealed root cause: **SX1276 SPI initialization returns 0x00 from version register read**, causing `sx1276_init()` to fail and emit FAULT_URC(0xF1). This is a separate issue from the UART RX interrupt fix. Secondary diagnostics added to track frame flow:
    - `C:SEND_BOOT` / `C:SEND_FAULT` / `C:SEND_READY` / `C:INIT_DONE` in host_cmd_init()
    - `C:DISPATCH` / `C:BAD_VER` / `C:VER_DISP` in host_cmd_dispatch()
    - `H:COBS_ERR` / `H:PARSE_ERR` / `H:VER_REQ_RX` / `H:FRAME_OK` / `H:Q_FULL` in process_encoded_frame()
    - `H:PROC_FRAME` when frame delimiter (0x00) triggers processing
  **Temporary radio init bypass applied:** Firmware modified to continue past radio_ok=false so binary protocol dispatcher can be tested independently. Firmware 14692 bytes with bypass and diagnostics, pushed to X8.
  **Next immediate action:** Determine root cause of SX1276 SPI read returning 0x00: (a) SPI clock not configured correctly for L072, (b) NSS/CS pin not asserted/deasserted properly, (c) SX1276 not powered or in sleep state, (d) GPIO AFI settings wrong for SPI1 PA5/PA6/PA7. Investigation blocked without access to oscilloscope/logic analyzer to probe SPI bus. Alternative: disable radio init fully and test VER_REQ probe to confirm binary protocol path works, then return to radio debugging with full context.
  **2026-05-09 Stage 1 rerun (RX observability instrumentation):** Added additive host stats counters for RX ingress (`HOST_RX_BYTES`, lane split, parse_ok/parse_err, per-UART error counters) and an unsolicited `STATS_URC` snapshot emitted when RX-byte count changes. Rebuilt and reran Stage 1 twice (`bench-evidence/T6_bringup_2026-05-09_144749/`, `bench-evidence/T6_bringup_2026-05-09_144935/`). Outcome is unchanged at probe level (`VER_REQ` timeout; no ASCII fallback bytes), and no unsolicited `STATS_URC` appears in early capture despite startup TX frames. This strongly points to **no host->Murata ingress at UART ISR level** during active probe traffic, rather than parser-only drop. Detailed writeup: [../AI NOTES/2026-05-09_Controller_Stage1_RX_Observability_Copilot_v1_1.md](../AI%20NOTES/2026-05-09_Controller_Stage1_RX_Observability_Copilot_v1_1.md).
  **2026-05-09 Stage 1 rerun (forced heartbeat stats beacon):** Main-loop diagnostics now emit unconditional `STATS_URC` beacons every 250 ms for the first 6 s after `host_cmd_init`, independent of RX-byte deltas. New bench run [`bench-evidence/T6_bringup_2026-05-09_145307/`](bench-evidence/T6_bringup_2026-05-09_145307/) captured `STATS_URC(init): host_rx_bytes=0 host_parse_ok=0 host_parse_err=0`, then the same active-probe failure (`VER_REQ` timeout, no ASCII fallback replies). This confirms the firmware is alive and transmitting diagnostic URCs while ingress counters stay at zero, further narrowing the blocker to **X8 TX path / routing into Murata RX**, not request-dispatch logic. Detailed writeup: [../AI NOTES/2026-05-09_Controller_Stage1_RX_Heartbeat_Classification_Copilot_v1_2.md](../AI%20NOTES/2026-05-09_Controller_Stage1_RX_Heartbeat_Classification_Copilot_v1_2.md).
  **2026-05-09 Stage 1 rerun (lane/error counter confirmation):** Probe output now prints lane-split RX and UART error counters from `STATS_URC(init)`. Latest run [`bench-evidence/T6_bringup_2026-05-09_145434/`](bench-evidence/T6_bringup_2026-05-09_145434/) shows `host_rx_lpuart=0`, `host_rx_usart1=0`, `uart_err_lpuart=0`, `uart_err_usart1=0` together with `host_rx_bytes=0` and unchanged `VER_REQ` timeout. That confirms both candidate ingress lanes remain idle at ISR accounting level during active probe traffic.
  **2026-05-09 Stage 1 rerun (ISR-latched RX-seen marker):** Added an ISR-near lane latch in `firmware/murata_l072/host/host_uart.c` and main-loop one-shot fault emission (`HOST_FAULT_CODE_HOST_RX_SEEN`) so first-byte ingress is signaled even if frame parsing fails. Probe FAULT logging was extended to decode this marker and print lane names. Fresh run [`bench-evidence/T6_bringup_2026-05-09_145716/`](bench-evidence/T6_bringup_2026-05-09_145716/) still reports `STATS_URC(init): host_rx_bytes=0 host_rx_lpuart=0 host_rx_usart1=0 host_parse_ok=0 host_parse_err=0 uart_err_lpuart=0 uart_err_usart1=0` followed by `VER_REQ` timeout; no `HOST_RX_SEEN` FAULT marker appears during the active probe window. This further supports the current blocker classification: no host->Murata ingress reaches UART RX ISR/accounting during active queries.
  **2026-05-09 Stage 1 rerun (strict ROM-vs-user A/B + IRQ echo diagnostic):** A strict A/B sync test with identical line settings (`19200 8E1`, send `0x7F`) now confirms boot-state-dependent path behavior: in ROM state (BOOT0 high) `/dev/ttymxc3` receives `0x79` ACK, while in user-app state (BOOT0 low + NRST) the same probe returns zero bytes. To remove parser ambiguity, a diagnostic build was flashed with IRQ-level raw RX echo enabled in `host_uart.c`; user-mode probe sent pattern `c35aa71e33cc` at `921600 8N1` and received 475 bytes of firmware output but **no echoed pattern** (`pattern_found=False`). This materially strengthens the current blocker classification: host TX bytes are still not reaching active L072 RX in user mode even with RX-echo-at-IRQ instrumentation. Reference notes: [../AI NOTES/2026-05-09_ROM_vs_User_AB_19200_8E1_and_RX_Echo_Diagnostic_Copilot_v1_0.md](../AI%20NOTES/2026-05-09_ROM_vs_User_AB_19200_8E1_and_RX_Echo_Diagnostic_Copilot_v1_0.md), [../AI NOTES/2026-05-09_RX_Echo_Diagnostic_Run_and_Chip_Document_Checklist_Copilot_v1_0.md](../AI%20NOTES/2026-05-09_RX_Echo_Diagnostic_Run_and_Chip_Document_Checklist_Copilot_v1_0.md).
  **2026-05-09 Stage 1 rerun (PA11 post-boot HIGH test):** To test the remaining OE hypothesis, user firmware was booted normally (`08_boot_user_app.cfg`), then `PA_11` was forced HIGH in a second OpenOCD invocation **without resetting L072**. OpenOCD confirmed write success (`PA11 forced HIGH, GPIOA_IDR=0x0000c800`). Re-running the IRQ-echo probe at `921600 8N1` still produced `pattern_found=False` (normal URC traffic present, no echoed injected bytes). Conclusion: `PA_11` alone is not sufficient to restore host->L072 ingress in user mode; the blocker likely involves another control net or board-level routing dependency. Reference note: [../AI NOTES/2026-05-09_PA11_PostBoot_High_Test_Copilot_v1_0.md](../AI%20NOTES/2026-05-09_PA11_PostBoot_High_Test_Copilot_v1_0.md).
  **2026-05-09 documentation organization update:** Per-chip document vault created at [../AI NOTES/CHIP-DOCS/README.md](../AI%20NOTES/CHIP-DOCS/README.md) with folders and templates for `STM32L072`, `STM32H747`, `IMX8MM_UART4`, `SX1276`, and `MURATA_CMWX1ZZABZ_078` to track authoritative datasheets/schematics, confirmed findings, and open hardware-path questions.
  **2026-05-09 documentation source update:** Official Arduino ABX00043 source links were logged in [../AI NOTES/CHIP-DOCS/source_log.md](../AI%20NOTES/CHIP-DOCS/source_log.md), including direct URLs for Max Carrier schematics, datasheet, and full pinout PDFs to support net-level UART route extraction.
  **2026-05-10 Stage 1 rerun (SPI/reset hardening baseline + USART1 ingress fix attempt):** Fresh full run [`bench-evidence/T6_bringup_2026-05-10_155326/`](bench-evidence/T6_bringup_2026-05-10_155326/) on the 14692-byte image (SPI prescaler slowed + reset pulse widened + radio bypass diagnostics) still fails W1-7: early `921600` capture shows `FAULT/BOOT/READY` and `C:SEND_*` traces, but active probe times out on `VER_REQ` with no ASCII fallback replies. A targeted follow-up fix was applied in [`firmware/murata_l072/host/host_uart.c`](firmware/murata_l072/host/host_uart.c): `USART1_IRQHandler` now mirrors `LPUART1` error-first behavior (clear PE/FE/NE/ORE + discard errored byte before decode) to prevent COBS state corruption on the mirrored lane. Post-fix launcher invocations created metadata folders [`bench-evidence/T6_bringup_2026-05-10_155445/`](bench-evidence/T6_bringup_2026-05-10_155445/) and [`bench-evidence/T6_bringup_2026-05-10_155534/`](bench-evidence/T6_bringup_2026-05-10_155534/) but did not pull stage logs (`stage1_stdout.txt` absent), so blocker closure is still pending another full captured run.
  **2026-05-10 Stage 1 rerun (one-shot ingress telemetry classification):** Added bounded one-shot diagnostic emits in [`firmware/murata_l072/main.c`](firmware/murata_l072/main.c) using existing ISR latches/counters: `HOST_RX_SEEN`, `HOST_RX_INACTIVE`, `HOST_PARSE_ERROR`, and `HOST_DIAG_MARK`, each paired with `host_cmd_emit_stats_snapshot()`. Full captured rerun [`bench-evidence/T6_bringup_2026-05-10_160014/`](bench-evidence/T6_bringup_2026-05-10_160014/) still fails W1-7 (`VER_REQ` timeout), but the early `921600` burst now classifies the failure mode explicitly: decoded frames include `FAULT_URC code=0x0A (HOST_RX_INACTIVE)` plus `STATS_URC host_rx_bytes=0 host_parse_err=0 host_errors=0`. No `HOST_RX_SEEN` and no parser/dispatch diag marks were observed in-window. This tightens the blocker to **no host->Murata ingress observed during active probe traffic** (pre-dispatch), not COBS/parser corruption on received frames.
  **2026-05-10 Stage 1 rerun (RX polling fallback in firmware):** `host_uart_poll_dma()` in [`firmware/murata_l072/host/host_uart.c`](firmware/murata_l072/host/host_uart.c) was upgraded from a no-op to an IRQ-masked RXNE/error polling path for both LPUART1 and USART1, reusing the ISR ingest logic as a fallback when IRQ delivery is suspect. Full captured rerun [`bench-evidence/T6_bringup_2026-05-10_160521/`](bench-evidence/T6_bringup_2026-05-10_160521/) still fails W1-7 with unchanged signature (`VER_REQ` timeout, no ASCII fallback replies). Early `921600` diagnostics remain consistent with `HOST_RX_INACTIVE` classification and no host ingress counters increasing.
  **2026-05-10 Stage 1 rerun (X8 probe device sweep):** The X8 helper runner [`firmware/x8_lora_bootloader_helper/run_method_g_stage1.sh`](firmware/x8_lora_bootloader_helper/run_method_g_stage1.sh) now sweeps `/dev/ttymxc3 /dev/ttymxc2 /dev/ttymxc1 /dev/ttymxc0` for active `method_g_stage1_probe.py` queries instead of hard-coding one device. Captured rerun [`bench-evidence/T6_bringup_2026-05-10_160705/`](bench-evidence/T6_bringup_2026-05-10_160705/) shows `/dev/ttymxc3`, `/dev/ttymxc2`, and `/dev/ttymxc1` all timing out on `VER_REQ` (`probe_rc=2`), while `/dev/ttymxc0` fails open/configure (`stty: Inappropriate ioctl for device`). Net: W1-7 remains blocked; no responding binary host endpoint found in this sweep.
  **2026-05-10 Stage 1 rerun (serial-usable filtering + expanded endpoint discovery):** [`firmware/x8_lora_bootloader_helper/run_method_g_stage1.sh`](firmware/x8_lora_bootloader_helper/run_method_g_stage1.sh) now pre-validates probe candidates with `stty -F <dev> 921600 ...` and skips non-serial nodes before launching active queries. Endpoint auto-discovery has been expanded to include live `/dev/ttymxc*`, `/dev/ttyX*`, `/dev/ttyUSB*`, and `/dev/ttyACM*` nodes. Full captured rerun [`bench-evidence/T6_bringup_2026-05-10_161139/`](bench-evidence/T6_bringup_2026-05-10_161139/) confirms: `/dev/ttymxc3`, `/dev/ttymxc2`, `/dev/ttymxc1`, and `/dev/ttyX0` each timeout on `VER_REQ` (`probe_rc=2`), `/dev/ttymxc0` is correctly skipped as `not usable serial tty`, and `probe_selected_dev=none`. Net: filtering + broader endpoint coverage removed false candidates and tested `ttyX0`, but W1-7 remains blocked with no responding binary host endpoint discovered.
  **2026-05-10 Stage 1 rerun (115200 baud discriminator):** A full discriminator run was executed with a temporary 115200 user-mode host baud variant (`HOST_BAUD_DEFAULT=115200`) and matching probe baud updates, then restored to the baseline 921600 configuration after the test. Captured evidence [`bench-evidence/T6_bringup_2026-05-10_171207/`](bench-evidence/T6_bringup_2026-05-10_171207/) shows unchanged failure behavior across `/dev/ttymxc3`, `/dev/ttymxc2`, `/dev/ttymxc1`, and `/dev/ttyX0`: `VER_REQ` timeout, no ASCII fallback bytes (`ATI`/`AT+VER?`), and `probe_selected_dev=none`. The early capture still contains outbound firmware traffic (`FAULT/BOOT/READY`, `C:SEND_*`), but no host ingress indicators. Net: lowering from 921600 to 115200 does **not** restore host->L072 ingress, so a simple high-baud bandwidth limit is unlikely to be the primary blocker.
  **2026-05-10 control-line experiment (RTS/CTS toggle on `/dev/ttymxc3`):** A fresh Stage 1 baseline rerun was captured first in [`bench-evidence/T6_bringup_2026-05-10_183644/`](bench-evidence/T6_bringup_2026-05-10_183644/), then a targeted UART control-line check was run in [`bench-evidence/T6_ctrlline_uart4_2026-05-10_183642/`](bench-evidence/T6_ctrlline_uart4_2026-05-10_183642/). Findings:
    1. `diag_uart_rxtx.py` at `921600` with `--hwflow off` still produced no replies to `ATI`, `VER_REQ`, or `PING_REQ` ([`diag_hwflow_off.txt`](bench-evidence/T6_ctrlline_uart4_2026-05-10_183642/diag_hwflow_off.txt)).
    2. Repeating with `--hwflow on` showed the same no-reply behavior and explicit `stty` warning (`unable to perform all requested operations`) ([`diag_hwflow_on.txt`](bench-evidence/T6_ctrlline_uart4_2026-05-10_183642/diag_hwflow_on.txt)).
    3. Direct `stty` probe confirms Linux cannot enable `crtscts` on `/dev/ttymxc3`; mode remains `-crtscts` before and after attempted toggle ([`stty_crtscts_probe.txt`](bench-evidence/T6_ctrlline_uart4_2026-05-10_183642/stty_crtscts_probe.txt)).
    4. Low-level UART4 register snapshots via `uart4_regs2.py` failed on this image (`OSError: [Errno 14] Bad address`), and `devmem` is unavailable, so hardware register-level CTS/RTS state could not be sampled in this run ([`uart4_regs_before.txt`](bench-evidence/T6_ctrlline_uart4_2026-05-10_183642/uart4_regs_before.txt)).
  **Conclusion:** This run did not show evidence of a host-side termios `crtscts` gating issue; the driver refuses CRTSCTS mode and ingress failure persists identically. Next step is board-level routing/control-net isolation (mux/OE/select path) rather than further termios-only toggles.
  **2026-05-10 board-level lane isolation sweep (H747 forced GPIO clusters):** Executed coherent low/high forcing across three candidate control clusters using OpenOCD lane cfgs (`34..39`) with per-case active probe + UART diagnostics. Evidence: [`bench-evidence/T6_lane_isolation_2026-05-10_184524/`](bench-evidence/T6_lane_isolation_2026-05-10_184524/). Key findings:
    1. OpenOCD IDR readbacks confirm forced states were actually applied electrically in every case (low cfgs read `0`, high cfgs read `1` on targeted pins).
    2. Across all six states, `method_g_stage1_probe.py` still times out on `VER_REQ` (`VER_URC` absent) and `AT+VER?` still shows no response.
    3. Unlike prior pure-silence signatures, `ATI` now returns non-empty zero-heavy payloads in all six forced states (~141-146 bytes), which indicates the route is perturbable by these control clusters but not yet restored to valid command ingress.
  **Conclusion:** The blocker remains pre-dispatch host->L072 ingress in user mode, but this sweep materially narrows the search: board-level control nets are coupled to behavior. Next action is a mixed-state (bit-flip) matrix with reset-order control on the most plausible lane clusters, not only all-high/all-low forcing.
  **2026-05-10 follow-up (lane-B mixed-state + reset-order matrix):** Executed reset-ordered mixed-state cases in [`bench-evidence/T6_laneB_mixed_resetorder_2026-05-10_185139/`](bench-evidence/T6_laneB_mixed_resetorder_2026-05-10_185139/) using new cfgs `40..49` (plus targeted repeats for `43/44`). Lane forcing integrity is confirmed by per-case IDR readbacks matching intended bit patterns. Across all cases, `VER_REQ` still times out (`VER_URC` absent) and `AT+VER?` remains no-response. Most cases continue to show zero-heavy ATI payloads (~141-144 bytes). Two single-high cases (`PB11`-only and `PC9`-only) briefly showed ATI silence in one pass but did **not** reproduce on immediate repeat (`r2` logs restored ATI bytes), so that discriminator is currently non-deterministic.
  **Conclusion:** Mixed-state + reset-order testing strengthens the board-level perturbation classification but does not isolate a deterministic single lane-B gate. Next step is lane-C mixed-state reset-order probing (with selective repeats for divergent signatures) while schematic net extraction continues to replace heuristic lane groups with exact ABX00043 control-net ownership.
  **2026-05-10 follow-up (lane-C mixed-state + reset-order matrix):** Executed one-hot lane-C cases in [`bench-evidence/T6_laneC_mixed_resetorder_2026-05-10_190458/`](bench-evidence/T6_laneC_mixed_resetorder_2026-05-10_190458/) using cfgs `50..55`. OpenOCD IDR readbacks confirm each intended one-hot forced state (`PC10`, `PC11`, `PC12`, `PC9`, `PE11`, `PE12`) was applied before reset release. Across all six cases, `VER_REQ` still times out (`VER_URC` absent) and `AT+VER?` remains no-response.
  **Observed split:** `PC10/PC11/PC12` one-hot cases produce non-empty zero-heavy ATI payloads (~141-143 bytes), while `PC9/PE11/PE12` one-hot cases produce ATI silence (`no bytes observed`).
  **Conclusion:** Lane-C provides a reproducible behavioral partition but still no protocol recovery. This supports a multi-net ingress gate hypothesis (likely cross-lane interaction around `PC9`) rather than a single selector bit. Next step is a reduced cross-lane interaction matrix (lane-B + lane-C pairings) with selective repeats only for divergent signatures.
  **2026-05-10 follow-up (cross-lane B+C interaction matrix + selective repeats):** Executed reduced cross-lane cases in [`bench-evidence/T6_crosslane_BC_2026-05-10_190847/`](bench-evidence/T6_crosslane_BC_2026-05-10_190847/) using cfgs `56..63` (PC10 with `PB11/PC9` pairings, and PE11 with `PA9/PA10` pairings). OpenOCD readbacks confirm intended tuple states in all runs. Across all matrix cases, `VER_REQ` still times out (`VER_URC` absent) and `AT+VER?` remains no-response.
  **Observed behavior:** first pass showed mixed ATI signatures (including ATI silence on some tuples), but selective repeats (`59.r2`, `60.r2`) reverted to ATI-present zero-heavy payloads (~141-144 bytes).
  **Conclusion:** cross-lane tuple effects are perturbative but non-deterministic under current method; no stable ingress-gate tuple was isolated. Next step is timed hold-window sweeps on best-perturbing tuples while schematic owner/net extraction continues.
  **2026-05-10 follow-up (timed hold-window sweep on candidate tuples):** Executed hold-duration matrix in [`bench-evidence/T6_holdwindow_2026-05-10_191631/`](bench-evidence/T6_holdwindow_2026-05-10_191631/) with tuple A (`PC10=1, PB11=1, PC9=1`) and tuple B (`PE11=1, PA9=0, PA10=0`) at `100/500/1500 ms` pre/post-reset holds (cfgs `64..69`). OpenOCD readbacks confirm intended tuple states in all runs. Across all cases, `VER_REQ` still times out (`VER_URC` absent) and `AT+VER?` remains no-response.
  **Observed behavior:** one first-pass outlier (`66`, tuple A long hold) showed ATI silence, but immediate repeat (`66.r2`) reverted to ATI-present zero-heavy bytes, so timing-only discriminator was not reproducible.
  **Conclusion:** hold-window sweep is complete and does not clear the Stage1 ingress gate; timing variation alone is insufficient under current controls. Next step is owner/net-specific control extraction and intervention.
  **2026-05-10 follow-up (Stage1 standard quant 20-cycle stability run):** Executed [`firmware/x8_lora_bootloader_helper/run_stage1_standard_quant_end_to_end.ps1`](firmware/x8_lora_bootloader_helper/run_stage1_standard_quant_end_to_end.ps1) with `-Cycles 20` against serial `2E2C1209DABC240B`; run artifacts are in [`bench-evidence/T6_stage1_standard_quant_2026-05-10_103651_078-25816/`](bench-evidence/T6_stage1_standard_quant_2026-05-10_103651_078-25816/).
  **Results:** `LAUNCHER_FAIL_COUNT=0`, `TIMEOUT_COUNT=0`, `FINAL_RESULT_PASS=20`; all per-cycle subchecks in `results.csv` are `1` (`sync/getid/erase/write/verify/boot`) with stable `88-89 s` cycle times.
  **Conclusion:** this is positive harness/infrastructure stability evidence for the Stage1 standard runner, but it does not replace Method G ingress-go criteria (`VER_REQ` -> `VER_URC`), so the W1-7 protocol blocker remains open.
  **2026-05-10 follow-up (ABX00043 owner-net extraction Stage0):** Added topology-driven extraction note [`../AI NOTES/2026-05-10_ABX00043_UART4_OwnerNet_Extraction_Stage0_Copilot_v1_0.md`](../AI%20NOTES/2026-05-10_ABX00043_UART4_OwnerNet_Extraction_Stage0_Copilot_v1_0.md) and updated CHIP-DOCS findings/questions for [`IMX8MM_UART4`](../AI%20NOTES/CHIP-DOCS/IMX8MM_UART4/findings.md). Using Arduino official user-manual topology evidence, candidate active route-control devices are now explicitly tracked (`U16-U19` muxes `74LVC1G157`, `U8/U20/U21/U22` level shifters `SN74LVC1T45`, `U10` bus buffer `SN74LVC1G125`, `U23` Murata).
  **Interpretation:** component-level evidence reinforces a control-ownership ingress gate hypothesis (OE/SEL/EN/DIR ownership) consistent with one-way user-mode behavior.
  **Next action:** complete direct schematic net-name extraction for those devices, map owner/polarity of each control net, then run a narrowed OpenOCD matrix using only those owner nets (with immediate repeat on every divergent signature).
  **2026-05-10 targeted halted follow-up (PA9=ANALOG + PA11 sweep):** Executed halted cfgs `70a` and `71a` with explicit probe-before-release sequencing and captured evidence in [`bench-evidence/T6_targeted_pa9analog_manual_2026-05-10_205045/`](bench-evidence/T6_targeted_pa9analog_manual_2026-05-10_205045/). OpenOCD readbacks confirm forced states were applied while H7 remained halted (`A9=ANALOG`, `A10=ANALOG`, `B11/C9/C10=HIGH`, PF4 reset released) with `PA11=LOW` in `70a` and `PA11=HIGH` in `71a`. Outcomes: both cases remain `VER_REQ` timeout (no `VER_URC`), no `BOOT_URC`; `70a` shows ATI zero-bytes (`144 x 0x00`), while `71a` shows ATI silence. Net: PA9 bus-contention and PA11-level flip are insufficient as standalone fixes; W1-7 remains blocked and owner-net expansion is required.
  **2026-05-10 targeted owner-net expansion (PA12/PB12 under halted PA9=ANALOG baseline):** Executed halted cfgs `72a` (`PA12=HIGH`) and `73a` (`PB12=HIGH`) with evidence in [`bench-evidence/T6_targeted_ownerexp_pa12_pb12_2026-05-10_210828/`](bench-evidence/T6_targeted_ownerexp_pa12_pb12_2026-05-10_210828/). Readbacks confirmed intended states during probe (`A9/A10=ANALOG`, `A11=LOW`, `B11/C9/C10=HIGH`, plus `A12=HIGH` or `B12=HIGH`, PF4 released). Both cases show identical failure signature: no `BOOT_URC`, ATI returns `143` zero bytes, `AT+VER?` no response, and `VER_REQ` timeout waiting for `VER_URC`. Net: PA12/PB12 one-bit toggles do not clear ingress; continue owner-net search beyond PA11/PA12/PB12.
  **2026-05-10 external similar-project expansion (with examples):** Added cross-project reference note [`../AI NOTES/2026-05-10_Similar_Projects_External_Examples_Copilot_v1_0.md`](../AI%20NOTES/2026-05-10_Similar_Projects_External_Examples_Copilot_v1_0.md), covering official Portenta X8 user-manual and multi-protocol-gateway examples (`/dev/ttymxc3`, `/dev/gpiochip5`), Arduino meta-arduino overlay reset examples (`gpioset gpiochip5 3`), and comparable gateway reset/stack projects. This note is now the external-example source for subsequent owner-net experiments and post-ingress integration planning.
  **2026-05-10 external similar-project expansion v1.1 (more examples):** Added deeper cross-project implementation examples in [`../AI NOTES/2026-05-10_Similar_Projects_External_Examples_Copilot_v1_1.md`](../AI%20NOTES/2026-05-10_Similar_Projects_External_Examples_Copilot_v1_1.md), including Semtech legacy/SX1302 reset-helper choreography (`reset_lgw.sh`), SX1302 HAL startup gating where tools call reset helper before chip access, ChirpStack concentratord pin/device-path override model (`com_dev_path`, `sx1302_reset_chip/pin`, power-en pins), and vendor profile defaults (RAK2287 / Seeed WM1302 with USB-vs-SPI path selection). This expands the evidence-backed template set for owner-net/endpoint separation and profile-style targeted experiments.
  **2026-05-10 owner-net profile framework follow-up (manifest runner + seeded profiles):** Added manifest-driven harness artifacts [`firmware/x8_lora_bootloader_helper/owner_net_profiles.json`](firmware/x8_lora_bootloader_helper/owner_net_profiles.json) and [`firmware/x8_lora_bootloader_helper/run_owner_net_profile.ps1`](firmware/x8_lora_bootloader_helper/run_owner_net_profile.ps1), plus implementation note [`../AI NOTES/2026-05-10_OwnerNet_Profile_Manifest_Runner_Copilot_v1_0.md`](../AI%20NOTES/2026-05-10_OwnerNet_Profile_Manifest_Runner_Copilot_v1_0.md). Seeded profiles currently cover `pa11_discriminator_recheck`, `pa11_inreset_toggle_recheck`, and `ownerexp_onehot_replay`, with explicit probe endpoint fields and ordered cfg case tags. Net: profile-style replay infrastructure is now in place for narrowed owner-net/endpoint branch execution; direct ABX00043 schematic net-name extraction remains pending before first owner-derived profile is added.
  **2026-05-10 owner-net profile framework validation/fix pass (v1.1):** Repaired runner execution blockers in [`firmware/x8_lora_bootloader_helper/run_owner_net_profile.ps1`](firmware/x8_lora_bootloader_helper/run_owner_net_profile.ps1) (repo-root auto-discovery, PowerShell 5.1 parent-walk compatibility, adb exec-out command path, fail-fast pull checks), then executed `pa11_inreset_toggle_recheck` successfully with evidence in [`bench-evidence/T6_profile_pa11_inreset_toggle_2026-05-10_220440/`](bench-evidence/T6_profile_pa11_inreset_toggle_2026-05-10_220440/). Result signatures are reproduced under manifest control: `85a/85a_r2` -> ATI zero-byte class (`143/144` zeros), `85b/85b_r2` -> ATI silence, all still `VER_REQ` timeout/no `VER_URC`. Detailed validation note: [`../AI NOTES/2026-05-10_OwnerNet_Profile_Manifest_Runner_Validation_Copilot_v1_1.md`](../AI%20NOTES/2026-05-10_OwnerNet_Profile_Manifest_Runner_Validation_Copilot_v1_1.md).
  **2026-05-10 seeded profile replay completion (v1.2):** Executed the two remaining seeded profiles using the validated runner: `pa11_discriminator_recheck` and `ownerexp_onehot_replay` with evidence in [`bench-evidence/T6_profile_pa11_discriminator_recheck_2026-05-10_220742/`](bench-evidence/T6_profile_pa11_discriminator_recheck_2026-05-10_220742/) and [`bench-evidence/T6_profile_ownerexp_onehot_2026-05-10_220814/`](bench-evidence/T6_profile_ownerexp_onehot_2026-05-10_220814/). Artifact completeness verified (`12` logs for 4-case profile, `18` logs for 6-case profile). Classification split is deterministic under manifest control: discriminator replay cases (`82a/82b/83a/83b`) stayed ATI-silence, while ownerexp one-hot replay cases (`72a..77a`) stayed ATI zero-byte class (`144/145` bytes). All cases still fail `VER_REQ` -> `VER_URC`, so W1-7 remains blocked. Detailed run note: [`../AI NOTES/2026-05-10_OwnerNet_Profile_Seeded_Replay_Runs_Copilot_v1_2.md`](../AI%20NOTES/2026-05-10_OwnerNet_Profile_Seeded_Replay_Runs_Copilot_v1_2.md).
  **2026-05-10 targeted owner-net expansion (PC11/PC12/PE11/PE12 under halted PA9=ANALOG baseline):** Executed halted cfgs `74a` (`PC11=HIGH`), `75a` (`PC12=HIGH`), `76a` (`PE11=HIGH`), and `77a` (`PE12=HIGH`) with evidence in [`bench-evidence/T6_targeted_ownerexp_pc11_pc12_pe11_pe12_2026-05-10_211610/`](bench-evidence/T6_targeted_ownerexp_pc11_pc12_pe11_pe12_2026-05-10_211610/). OpenOCD readbacks confirmed intended one-hot highs while H7 remained halted (`A9/A10=ANALOG`, `A11=LOW`, `B11/C9/C10=HIGH`, plus each discriminator high). All four probes show the same blocked signature: no `BOOT_URC`, ATI returns zero-only payload (`144/145` bytes), no `AT+VER?` response, and `VER_REQ` timeout waiting for `VER_URC`. Net: one-hot owner-net expansion through `PA11/PA12/PB12/PC11/PC12/PE11/PE12` has not cleared ingress; move to constrained multi-net tuples.
  **2026-05-10 constrained tuple follow-up (PA11-high + owner-net pairs under halted PA9=ANALOG baseline):** Executed tuple cfgs `78a` (`PA11=HIGH + PC11=HIGH`), `79a` (`PA11=HIGH + PC12=HIGH`), `80a` (`PA11=HIGH + PE11=HIGH`), and `81a` (`PA11=HIGH + PE12=HIGH`) with evidence in [`bench-evidence/T6_tuple_pa11high_ownerexp_2026-05-10_2026-05-10_212516/`](bench-evidence/T6_tuple_pa11high_ownerexp_2026-05-10_2026-05-10_212516/). OpenOCD readbacks confirmed each tuple while halted (`A9/A10=ANALOG`, `B11/C9/C10=HIGH`, tuple highs asserted). All four probe logs collapse to the same full-silence signature: no `BOOT_URC`, ATI no bytes, `AT+VER?` no bytes, and `VER_REQ` timeout waiting for `VER_URC`. Net: constrained 2-bit tuples around `PA11=HIGH` did not recover ingress; treat this as a stable hard-disable class and continue with mixed-domain tuple design.
  **2026-05-10 mixed-domain tuple PA11-pair discriminator (halted baseline):** Executed paired tuple families where only `PA11` flips while other tuple bits stay fixed: `82a` (`PA11=LOW, C11=HIGH, E11=HIGH`) vs `82b` (`PA11=HIGH, C11=HIGH, E11=HIGH`), and `83a` (`PA11=LOW, C12=HIGH, E12=HIGH`) vs `83b` (`PA11=HIGH, C12=HIGH, E12=HIGH`). Evidence: [`bench-evidence/T6_mixed_tuple_pa11_pair_2026-05-10_2026-05-10_212843/`](bench-evidence/T6_mixed_tuple_pa11_pair_2026-05-10_2026-05-10_212843/). Readbacks confirm intended tuple states in all cases. Reproducible classifier result: PA11 low cases (`82a`, `83a`) produce ATI zero-byte payloads (`144` zeros), while PA11 high cases (`82b`, `83b`) produce full ATI silence; all four still fail `VER_REQ` -> `VER_URC`. Net: PA11 is a dominant mode selector but not sufficient for ingress recovery.
  **2026-05-10 PA11 reset-edge timing discriminator (halted, repeated):** Executed timing cfgs `84a` (PA11 pre-high -> post-low) and `84b` (PA11 pre-low -> post-high), each with immediate repeat (`84a_r2`, `84b_r2`), under fixed tuple controls (`C11=HIGH`, `E11=HIGH`, baseline `A9/A10=ANALOG`, `B11/C9/C10=HIGH`). Evidence: [`bench-evidence/T6_pa11_timing_edge_2026-05-10_2026-05-10_214142/`](bench-evidence/T6_pa11_timing_edge_2026-05-10_2026-05-10_214142/). OpenOCD confirms intended post states (`A11=0` for 84a, `A11=1` for 84b). Repeated probe signatures are stable: 84a/84a_r2 -> full silence (ATI no bytes), 84b/84b_r2 -> ATI zero-byte class (`143/144` zeros); both still fail `VER_REQ` -> `VER_URC`. Net: PA11 post-reset state remains deterministic classifier; edge sequencing alone did not recover ingress.
  **2026-05-10 PA11 in-reset toggle discriminator (halted, repeated):** Executed cfgs `85a` (toggle PA11 HIGH->LOW while PF4 held LOW, post-low) and `85b` (toggle PA11 LOW->HIGH while PF4 held LOW, post-high), each with immediate repeat (`85a_r2`, `85b_r2`) under fixed tuple controls (`C11=HIGH`, `E11=HIGH`, `A9/A10=ANALOG`, `B11/C9/C10=HIGH`). Evidence: [`bench-evidence/T6_pa11_inreset_toggle_2026-05-10_2026-05-10_214318/`](bench-evidence/T6_pa11_inreset_toggle_2026-05-10_2026-05-10_214318/). OpenOCD confirms intended post states (`A11=0` for 85a, `A11=1` for 85b). Repeated probe signatures stayed deterministic and unchanged from prior PA11 classification: 85a/85a_r2 -> ATI zero-byte class (`143/144` zeros), 85b/85b_r2 -> full silence (ATI no bytes); both still fail `VER_REQ` -> `VER_URC` and show no `BOOT_URC`. Net: toggling PA11 during reset-low does not recover ingress; post-state remains the dominant discriminator.
- [ ] **Tractor:** verify cellular SARA-R412M registers and sends a test MQTT publish
- [ ] **Tractor:** wire D1608S SSR1–SSR4 to four directional valve coils (boom-up, boom-down, bucket-curl, bucket-dump) per [MASTER_PLAN.md §8.18](MASTER_PLAN.md); wire the remaining four directional coils (drive LH/RH fwd/rev) to D1608S SSR5–SSR8. The Opta base's onboard EMRs are reserved for engine-kill / horn / parking-brake / spare. Drive 8 LEDs as coil stand-ins from M4 core.
- [ ] **Base:** verify Max Carrier + X8 boots, get SSH access
- [ ] **Base:** install Docker on X8 Yocto image
- [ ] **Base:** verify Linux can drive the Max Carrier LoRa module from `base_station/lora_bridge.py` (no Arduino firmware on the base H747 per [MASTER_PLAN.md §8.2](MASTER_PLAN.md)). 2026-05-04 update: first prove whether this is `/dev/ttymxc3` AT commands to the Murata `CMWX1ZZABZ-078` module rather than raw SPI to an exposed SX1276.
- [ ] **Base:** verify Gigabit Ethernet works, get DHCP lease on office LAN
- [ ] **Handheld:** flash MKR WAN 1310 with `RadioLib` "hello world" sketch, verify LoRa TX/RX
- [ ] **Handheld:** verify joystick analog reads + button reads on breadboard
- [ ] **Handheld:** verify OLED display works
- [ ] **All three nodes:** verify they can hear each other's LoRa frames at bench distance with the same parameters (SF7, **BW 250 kHz**, CR 4-5, freq 915.0 MHz, sync 0x12) per [LORA_PROTOCOL.md](LORA_PROTOCOL.md) / [DECISIONS.md](DECISIONS.md) D-A2

### Tractor X8 USB peripherals — W2-01 wedge mitigation follow-ups

Implementation done in this round (camera bring-up, root-only USB guard,
unprivileged capture decoupling, orchestrator integration, udev rule + audio
blacklist files) is captured in [`firmware/x8_lora_bootloader_helper/w2_01_camera_usb_guard.sh`](firmware/x8_lora_bootloader_helper/w2_01_camera_usb_guard.sh),
[`firmware/x8_lora_bootloader_helper/w2_01_camera_first_light.sh`](firmware/x8_lora_bootloader_helper/w2_01_camera_first_light.sh),
[`firmware/x8_lora_bootloader_helper/run_w2_01_camera_first_light_end_to_end.ps1`](firmware/x8_lora_bootloader_helper/run_w2_01_camera_first_light_end_to_end.ps1),
[`firmware/x8_lora_bootloader_helper/99-w2-01-c2.rules`](firmware/x8_lora_bootloader_helper/99-w2-01-c2.rules), and
[`firmware/x8_lora_bootloader_helper/lifetrac-no-usb-audio.conf`](firmware/x8_lora_bootloader_helper/lifetrac-no-usb-audio.conf).
Full pros/cons + voltage-drop quantification is in [`../AI NOTES/2026-05-14_USB_Wedge_Software_Mitigations.md`](../AI%20NOTES/2026-05-14_USB_Wedge_Software_Mitigations.md) §7–§8.

The remaining items below are the deferred suggestions from that note's §8.
Each is independently shippable; none block the next bench run.

- [ ] **W2-01.D1 Bench-only `provision_x8.sh` install step** — one-shot
  helper that copies `99-w2-01-c2.rules` to `/etc/udev/rules.d/`, copies
  `lifetrac-no-usb-audio.conf` to `/etc/modprobe.d/`, runs `udevadm control
  --reload && udevadm trigger`, and `rmmod snd_usb_audio` (best-effort).
  Documented reversal: `rm` both files + `udevadm reload` + `modprobe
  snd_usb_audio`. Buys ~10–30 mV avoided VBUS sag at C2 attach plus
  protection against mid-session unplug/replug events the guard misses
  (per §8.3 / §8.4 of the mitigation note).
- [ ] **W2-01.D2 Stopgap systemd oneshot for runtime autosuspend** —
  install a unit that writes `-1` to `/sys/module/usbcore/parameters/autosuspend`
  early in boot, before USB hot-plug. Local-only; no Foundries change.
  Useful when the operator forgets to run the guard, or when the C2 is
  plugged at boot. Race-prone (may lose to fast camera enumeration);
  ship only if §8.1 is more than a sprint away. See §8.2 of the
  mitigation note.
- [ ] **W2-01.D3 Production `OSTREE_KERNEL_ARGS=usbcore.autosuspend=-1`** —
  bake the autosuspend disable into the next LmP factory image so it is
  active before any USB device enumerates. Bundle with the next planned
  image cycle, not a one-off rebuild. Closes the cold-plug-at-boot hole
  the runtime guard cannot. Coordinate with Foundries pipeline owner.
  See §8.1 of the mitigation note.
- [ ] **W2-01.D4 Bench measurement of voltage-drop estimates** — the
  ~110–310 mV software-only headroom number in §8.4 is order-of-magnitude
  only (assumes ~150–300 mΩ rail+trace+cable). Capture a USB VBUS scope
  trace at the C2 input during attach with and without the guard, and
  with and without a powered hub, to tighten the numbers. Adds bench
  evidence to [`../AI NOTES/2026-05-14_USB_Wedge_Software_Mitigations.md`](../AI%20NOTES/2026-05-14_USB_Wedge_Software_Mitigations.md) §8.4.
- [ ] **W2-01.D5 Powered USB hub on bench** — still the largest single
  voltage-drop fix (~300–800 mV vs ~110–310 mV from the entire software
  stack combined). Source one before W2-01 declares "wedge-free" status.
  Existing TODO on this is implicit; this entry makes it explicit.

### Tractor X8 USB peripherals — W2-02/W2-03 GPS + IMU coverage

Per [`../AI NOTES/2026-05-14_USB_Wedge_Software_Mitigations.md`](../AI%20NOTES/2026-05-14_USB_Wedge_Software_Mitigations.md) §7,
the MCP2221A bridge plus its Qwiic-attached NEO-M9N GPS and BNO086 IMU
appear to the X8 as **one HID device drawing ~50–80 mA total** — no
isochronous bandwidth, no audio interface, no UVC quirks. They do **not**
need the W2-01 camera guard.

- [ ] **W2-02/W2-03.U1 Inherit autosuspend disable for free** — once
  W2-01.D3 (production kernel arg) ships, the MCP2221A automatically
  benefits at no extra config cost. No per-device work required.
- [ ] **W2-02/W2-03.U2 Optional belt-and-braces udev rule** — drop a
  one-liner keyed on `04d8:00dd` that sets `power/control=on` and
  `power/autosuspend_delay_ms=-1` for the MCP2221A specifically. Cost
  is essentially zero; protects against the HID re-bind path that opens
  the device on demand from `gps_service.py` / `imu_service.py`. See
  the suggested rule body in §7 of the mitigation note.
- [ ] **W2-02/W2-03.U3 Confirm `hid-mcp2221` is mainline in the X8 LmP
  kernel** — driver has been in mainline since Linux 5.10, so this
  should be a no-op on the current image, but verify before W2-02
  bring-up so we do not chase a missing-module symptom on bench.
- [ ] **W2-02/W2-03.U4 ADuM3160 USB galvanic isolator integration** —
  already tracked under [Phase 0 → Tractor-side sensors](#tractor-side-sensors-and-cameras)
  ("USB galvanic isolator (ADuM3160-based, ~$25)"). When inserted
  inline between the X8 and the MCP2221A, the isolator presents as its
  own USB hub node in `lsusb -t` and the bus addresses for the C2 and
  MCP2221A will shift — re-verify the W2-01 udev VID:PID rule matches
  unchanged (it should; rules key on VID:PID, not bus path).

### Tractor X8 USB peripherals — Coral USB Accelerator (base-station only)

Per [`../AI NOTES/2026-05-14_USB_Wedge_Software_Mitigations.md`](../AI%20NOTES/2026-05-14_USB_Wedge_Software_Mitigations.md) §7,
the Coral USB Accelerator is the **only other peripheral in the BOM**
that shares the C2's wedge risk profile (multi-amp inrush at first
inference, isochronous-like bursty load). It currently lives only on the
base-station X8.

- [ ] **W?-Coral.U1 If Coral is co-located with the C2 on a single X8**
  (currently not planned, but possible if the Phase 1 Mini-PCIe spike
  fails and the USB variant is adopted), apply the W2-01 guard pattern
  to it as well: add `1a6e:089a` (unbound dev board) and `18d1:9302`
  (post-firmware) to the udev rule, and to the guard's authorization-gate
  list. No new script; reuse `w2_01_camera_usb_guard.sh` with an extra
  VID:PID.

### X8 Linux OS image — improvements (X8OS)

From the 2026-10-13 analysis of a custom Gentoo build for the X8: **stay on
LmP; Gentoo is not worth it** (no measurable speedup, since the hot code runs
in Debian containers, and no effect on the H747). Rationale, current state and
"done when" criteria for each item: [X8_OS_IMPROVEMENTS.md](X8_OS_IMPROVEMENTS.md).

- [ ] **X8OS-1 Put the tractor on LmP 934** — it is the only board still on
  674 / kernel 5.10 ([BENCH_SETUP.md §3](firmware/x8_lora_bootloader_helper/bench_tools/BENCH_SETUP.md)
  already recommends 934 on both). Capture board state first, reflash per
  [T3a](X8_HEALTH_AND_RECOVERY/recovery/T3a_sdp_uuu_reflash.md), and log the
  first tractor-on-934 legs as a new configuration.
- [ ] **X8OS-2 Baseline CPU, boot time and RAM on the tractor** — run
  `tools_offline/encoder_perf` with the live pipeline up, time power-on to
  services-ready and to first LoRa frame (`systemd-analyze blame`), record
  per-container RSS. Then A/B a container with NumPy/OpenCV/libwebp built for
  `-mcpu=cortex-a53`; adopt only if it moves a number that matters, and pin
  it by build recipe, wheel sha256 and image digest (`requirements.lock.txt`
  holds only versions). Evidence goes in a dated `bench-evidence/` folder.
- [ ] **X8OS-3 Settle H747 flash ownership** — Linux reflashes stock x8h7
  into bank 1 at every tractor boot, which would overwrite any LifeTrac M7
  image. Decide x8h7 vs `tractor_h7` for the M7; if `tractor_h7`, fix its
  linker overlap (starts at `0x08040000`, inside x8h7), choose the
  Linux↔H747 link that replaces the bridge, and override
  `stm32h7-program.service` in `/etc` with a drop-in that still exits 0
  (never mask it: `m4-proxy` and ModemManager `Requires=` it on 934). Accept
  only with the unit `active`, `systemctl --failed` empty, and each dependent
  running or deliberately disabled. Identify or blank the unknown M4 sketch
  in bank 2. Record the pick in [DECISIONS.md](DECISIONS.md).
- [ ] **X8OS-4 One custom LmP image when an item forces it** — build from
  Arduino's LmP manifest, pinned and sha256-recorded like 934. Carry
  `usbcore.autosuspend=-1` (W2-01.D3), the MIPI CSI overlay, the Coral
  `gasket`/`apex` driver (base), a full host Python (`termios`), and drop
  unused services (aktualizr-lite, compose-apps units) measured against
  X8OS-2. Keeps OSTree rollback and the uuu recovery path.

### Reboot and power cycle (PWR)

From the 2026-10-17 research and its adversarial review: the X8 already has
a 60 s hardware watchdog that power-cycles the module through the PMIC, and a
plain reboot probably does too, but nothing in userspace owns the watchdog
and no part of the system can cut the carrier's power without a person.
Design, hardware facts and the five-layer plan:
[X8_HEALTH_AND_RECOVERY/REBOOT_AND_POWER_CYCLE.md](X8_HEALTH_AND_RECOVERY/REBOOT_AND_POWER_CYCLE.md).
The built pieces live in [firmware/x8_recovery/](firmware/x8_recovery/README.md),
installed nowhere and disarmed. Valve safety stays with the M4/Opta 200 ms
watchdogs; none of this may gate it. **On the tractor every module reset is
an engine stop**, so tractor arming waits on PWR-8, PWR-9 and PWR-11, and
the tractor reboots itself only when idle (Dorkmo, 2026-10-18,
[DECISIONS.md D-PWR1](DECISIONS.md#d-pwr1--tractor-automatic-reboots-idle-only)),
which also needs PWR-12 and PWR-13.

- [ ] **PWR-1 Bench reset-reach checks** — the plan's §6 list, each with
  Dorkmo's OK and the bench power-up procedure (`power_up_guard.sh`): does
  `systemctl reboot` go through `WDOG_B` (`wdog_regs.py`, both boards); does a
  reboot or WDOG1 bite reset the L072 (`RFCO_SUMMARY` uptime); L2 installed
  on one board with the bench opt-in; with it installed, time a normal
  `systemctl reboot` on each board against `reboot.target`'s 3 min bound and
  do one reboot with a staged OTA deployment (gates production arming of L2
  on the base, PWR-2); PB1/PB2/J1-73 from the DT first; 18650 behaviour
  (BQ24195 REG01 first); `poweroff`/`halt` vs the 128 s re-arm; whether a
  module-only reset clears the camera USB wedge; that LmP's `dd` takes
  `iflag=nofollow,nonblock status=none` (the supervisor's idle-file read
  fails closed without it). No RF transmit.
  Start with the new read-only `capture_board_state.sh` captures.
- [ ] **PWR-2 systemd owns the hardware watchdog (L2)** — built:
  `x8_recovery/systemd/` drop-ins (`RuntimeWatchdogSec=30s`,
  `RebootWatchdogSec=2min`, `reboot.target` `JobTimeoutSec=3min`),
  `install_watchdog.sh`, and `wdt_pet.sh` now relies on systemd instead of
  reporting a false start failure. Remaining: install on the base under the
  bench opt-in and verify per PWR-1; production arming of the base only after
  PWR-1's shutdown-timing and staged-OTA reboot checks; then
  `watchdog.open_timeout=` (X8OS-4) and a `HandlePowerKey` decision. Not on
  the tractor (D-PWR1: a watchdog reset cannot wait for idle).
- [ ] **PWR-3 Container health status (L1)** — built: compose healthchecks on
  mosquitto (base, tractor) and web_ui (base), and a tractor
  `mosquitto.conf` with a non-loopback listener. Remaining: radio daemons
  after RS-1.2 gives them a worker-loop heartbeat; a deploy path (RS-5.11,
  tractor compose install); `lora_bridge`, `audit_tail` and `camera_service`
  resubscribe in `on_connect` (or are retired) before either broker goes on
  the supervisor's allowlist: today a broker restart leaves them connected
  with no subscriptions (base E-stop forwarding and audit trail stop).
- [ ] **PWR-4 `lifetrac-supervisor` (L3)** — built and disarmed: allowlisted
  container restart → `systemctl reboot` → sysrq `s`,`u`,`b`; uptime-based
  boot-loop cap with HELD state, OTA probation, reset-reason record, tractor
  reboots off. Remaining: install path in provisioning, merge with
  OTA_STRATEGY's `lifetrac-health`, publish the reset reason, and PWR-7
  before arming any production node (arming arms the forced-reboot rung,
  which has no switch of its own). Tractor reboot decision made (D-PWR1):
  the supervisor's idle gate and H747 motion-hold handshake are built and
  SIL-tested; they block every tractor reboot until PWR-13 exists.
- [ ] **PWR-5 Independent hard power cycle (L4)** — decide where it lives
  (recommended: standalone node-watchdog board; alternative: Opta R4 or
  D1608S channel 7) against the plan's seven requirements: trigger from a
  Linux-originated heartbeat plus a boot-complete timeout, hardware-bounded
  off pulse, NC low-level-rated contact, 18650 handling, ignition and
  maintenance inhibits, give-up state machine, key-off hold.
- [ ] **PWR-6 Remote restart and base/bench power control (L5)** — tractor
  restart inside the GCM envelope, bound to a per-boot challenge, rate limit
  shared with L3, H747 checks at execution (after RS-8; add to
  CYBERSECURITY_CASE.md §4.4). Base and bench: NC DC relay between the UPS
  or bench supply and the carrier jack, inline USB VBUS switch on a direct
  Toughbook port, `boot_id` check in leg launchers.
- [ ] **PWR-7 Crash-only storage** — every rung that can land mid-write (WDOG
  bite, forced reboot, L4 cut): survey writers on `/var`, the container
  volumes and `/mnt/boot` (FAT, single u-boot env copy, already "not properly
  unmounted" on the tractor). Gates production arming of the forced-reboot
  rung and of L4.
- [ ] **PWR-8 No H747 erase on every tractor boot** — `stm32h7-program`
  erases and reprograms bank 1 at each boot (~13 s); program only on
  mismatch, or settle it under X8OS-3. Gates any automatic tractor reboot.
- [ ] **PWR-9 H747 nonce RNG** — seed the GCM nonce's random bytes from the
  STM32H7 hardware RNG instead of a once-seeded xorshift; more reboots raise
  the (key, nonce) collision odds. Gates tractor arming.
- [ ] **PWR-10 L072 TX hold-off after reset** — a reset wipes the RAM-only
  FCC dwell accountant; hold TX for one dwell window after any reset
  (including the planned IWDG, RS-4.10). L072 firmware, SIL only.
- [ ] **PWR-11 Opta latch semantics** — the draft Opta latches
  `WATCHDOG_TRIPPED` until it is power-cycled, which contradicts
  TRACTOR_NODE.md ("re-enables after ≥10 advances", around line 184); pick
  one and fix the doc. TRACTOR_NODE.md and HARDWARE_BOM.md also say "4 spare"
  D1608S SSRs; only channel 7 is free. The M7 must read the Opta
  `safety_state` at boot and stay latched unless it is `NORMAL` (its own
  E-stop latch is in RAM).
- [ ] **PWR-12 POWER_MANAGEMENT corrections** — neither `halt` nor
  `poweroff` is a final state (the base came back ~4.5 min after `poweroff`;
  `imx2_wdt` re-arms to 128 s), so POWER_MANAGEMENT's release timing must
  assume the node comes back; the self-holding relay drops whenever the H747
  resets and must survive it; the 18650 reaches +5V only in BQ24195 boost
  mode.
- [ ] **PWR-13 Tractor idle signal and motion hold (D-PWR1)** — the other end
  of the supervisor's idle gate (contract in the header of
  `firmware/x8_recovery/lifetrac-supervisor.sh` and the plan's L3 guards):
  a link service on the tractor X8, part of the Linux↔H747 link X8OS-3
  picks, writes `/run/lifetrac/tractor_idle` (`busy|idle <seq>`, or
  `locked <seq> <id>`, all from one H747 frame) at least once a second
  from the H747's own status frames, and mirrors
  `/run/lifetrac-supervisor/tractor_reboot_request` to the H747. The link is
  a host systemd unit with no dependency on `docker.service`; its directory
  comes from a tmpfiles.d entry it owns; it only reads the request and
  never creates, deletes or owns the request's directory (no
  `RuntimeDirectory=` there); on stop it leaves its last line in place.
  M7 firmware: "engine stopped" needs an engine-running signal (RPM, oil
  pressure or alternator), not the Opta's ignition sense I1 alone, and
  until PWR-12 makes the key-off hold survive an H747 reset the H747
  reports busy while I1 is low or a `SHUTDOWN_REQ` is in progress; report
  idle only with every valve output off for a settling time; on a request
  while idle, latch a motion hold that refuses every motion command, keep
  it while busy, re-latch it for a new request id, and release it only
  when the H747 resets or the link reports no request (no timeout: a
  stopped tractor that waits for a person is the safe side); show the
  operator that the X8 is rebooting. Also turn off LmP's `docker.service`
  `FailureAction=reboot` on the tractor (drop-in, after checking the unit on
  the bench), since it reboots without waiting for idle; the supervisor
  covers that fault with an idle-gated reboot (`CHECK_DOCKER=1`), and LmP
  ties it to OTA rollback, so a Docker-breaking update then rolls back only
  through the armed supervisor. Gates tractor arming.
- [ ] **PWR-14 Finish a forced reset cut off after sysrq `u`** — a
  supervisor killed outright (SIGKILL, the unit watchdog) in the seconds
  between the forced path's `u` and `b` leaves the disks read-only with no
  reset queued. The restarted supervisor keeps the motion hold (the reset
  record is on tmpfs) but cannot write its state and runs disarmed, so the
  X8 waits, motion held, for a person to cycle power. Record the `u` phase
  on tmpfs and finish the reset at startup after one more look at the hold
  (Copilot review on #156). The same record can close a narrower gap: each
  path writes its reset record right before its last look (so a withdraw
  by a restart or a second instance cannot fall between the look and the
  reset), and a supervisor killed outright during that look (one read, at
  most 2 s) leaves a record with nothing sent, so the restart keeps the
  hold even on a healthy node, until a person removes the request or the
  next fault's reboot. Record the phase (checking, sent, `u` written) and
  the writer's PID, and at startup withdraw a record still checking whose
  writer is gone (Copilot review on #156, 2026-10-22). Bench check with
  PWR-1.

---

## Phase 2 — Common firmware (shared by all three nodes)

Implement [`firmware/common/`](firmware/common/) — the shared protocol layer.

- [ ] Implement KISS framer (FEND/FESC byte stuffing) — ~100 lines
- [ ] Implement CRC-16/CCITT
- [ ] Implement frame structs (`ControlFrame`, `TelemetryFrame`, `HeartbeatFrame`) per [LORA_PROTOCOL.md § Frame format](LORA_PROTOCOL.md#frame-format)
- [ ] Implement `lora_proto_encode()` / `lora_proto_decode()`
- [ ] Implement AES-128-GCM wrapper using MbedTLS (built into Arduino core for both SAMD21 and STM32H7)
- [ ] Implement nonce generator (source_id + sequence + timestamp + random)
- [ ] Unit tests for framer (FEND-in-payload, max-length frame, zero-length frame)
- [ ] Unit tests for crypto (round-trip encrypt/decrypt, replay rejection, tamper rejection)
- [ ] Implement key provisioning utility `provision.py` (writes pre-shared key to flash via USB-CDC)
- [ ] Document key rotation procedure

### Phase 2.LoRa — LoRa-stack tasks consolidated from [LORA_IMPLEMENTATION.md](LORA_IMPLEMENTATION.md)

Major implementation-plan-level tasks not already enumerated in Phases 2–5 above. Cross-link each to the LORA_IMPLEMENTATION.md § that owns the spec.

**Phase 2.LoRa.0 — Week-1 bench measurements (block Phase 1–5 work that depends on the numbers):**

- [ ] **R-7 retune-cost bench** (per [LORA_IMPLEMENTATION.md §8 week 1](LORA_IMPLEMENTATION.md)): measure `setFrequency` + `setSpreadingFactor` + `setBandwidth` + `setCodingRate` cost on SX1276 via RadioLib. Record baseline. **If > 5 ms,** burst-batching code path becomes mandatory in `lora_proto.cpp`. *Sketch in place at [`firmware/bench/lora_retune_bench/`](firmware/bench/lora_retune_bench/); needs an actual run.*
- [ ] **TX→RX turnaround + CSMA backoff bench** (per [LORA_IMPLEMENTATION.md L8](LORA_IMPLEMENTATION.md)): record so the airtime ledger is accurate, not assumed.
- [ ] **Control cadence / PHY blocker** — resolve the 2026-04-27 airtime mismatch before field motion: encrypted `ControlFrame` is ~92 ms at SF7/BW125 while the current control cadence is 20 Hz (50 ms). Decide between BW250/BW500, lower cadence, reduced overhead, or a dedicated control radio/channel; bench-verify before hydraulic testing.
- [ ] **Image fragment cap blocker** — resolve the 2026-04-27 airtime mismatch before image-pipeline bring-up: 32 B at SF7/BW250 estimates at ~36 ms, so the 25 ms cap currently allows only ~15 B cleartext fragments unless PHY/cap changes.
- [x] ~~**Cross-doc cascade pass** — land the IMAGE_PIPELINE.md §3.2 reservations (`0x28`/`0x29`/`0x2A`/`0x63`/badge enum) into [LORA_PROTOCOL.md](LORA_PROTOCOL.md) proper.~~ **✅ Done** — see [LORA_PROTOCOL.md topic table](LORA_PROTOCOL.md#telemetryframe-variable-9128-bytes) (`0x28`/`0x29`/`0x2A`), [opcode table](LORA_PROTOCOL.md#command-frame-opcodes) (`0x63`), and the badge enum table at line 270.

**Phase 2.LoRa.1 — PHY policy implementation (per [LORA_IMPLEMENTATION.md §3](LORA_IMPLEMENTATION.md)):**

- [x] ~~**Three-profile PHY in `lora_proto.cpp`**~~ **✅ Done** — `LP_PHY_CONTROL_SF7/SF8/SF9`, `LP_PHY_TELEMETRY`, `LP_PHY_IMAGE` defined in [`firmware/common/lora_proto/lora_proto.c`](firmware/common/lora_proto/lora_proto.c) and mirrored in [`base_station/lora_proto.py`](base_station/lora_proto.py). Per-frame retune via `CMD_LINK_TUNE` mechanism still needs runtime wiring on the M7.
- [x] **Adaptive control-link SF ladder** with R-8 hysteresis (N=3 consecutive bad 5 s windows for any transition; 30 s clean for SF↑→SF↓). `CMD_LINK_TUNE` sent twice back-to-back at old-then-new SF; revert + fail-counter increment if no Heartbeat at new SF within 500 ms. *Implemented in [`firmware/tractor_h7/tractor_m7.ino`](firmware/tractor_h7/tractor_m7.ino) `poll_link_ladder()` + `try_step_ladder()` + `send_link_tune()`. Reciprocal handheld/base receiver still needs the matching retune handler (handheld.ino + lora_bridge.py both currently no-op on inbound `CMD_LINK_TUNE`).*
- [x] **Image-link auto-fallback ladder** wiring (per [IMAGE_PIPELINE.md §3.4](IMAGE_PIPELINE.md)): `RollingAirtimeLedger` + `EncodeModeController` from [`base_station/link_monitor.py`](base_station/link_monitor.py) are now wired into [`lora_bridge.py`](base_station/lora_bridge.py) — every TX and RX records airtime via `attribute_phy()`, a 1 Hz worker emits `CMD_ENCODE_MODE` on rung change, and the `(U_image, U_telemetry, U_total)` triple is published as retained JSON on `lifetrac/v25/control/source_active`. Alarms fire on `U_telemetry > 30 %` and `U_total > 60 %`.

**Phase 2.LoRa.2 — MAC: FHSS + CSMA (per [LORA_IMPLEMENTATION.md §3.2](LORA_IMPLEMENTATION.md), [MASTER_PLAN.md §8.17 FHSS bullet](MASTER_PLAN.md)):**

- [x] ~~**8-channel hop sequence** in `lora_proto.cpp`~~ **✅ Done** — `lp_fhss_channel_index` / `lp_fhss_channel_hz` in [`firmware/common/lora_proto/lora_proto.c`](firmware/common/lora_proto/lora_proto.c); Python mirror `fhss_channel_index` / `fhss_channel_hz` in [`base_station/lora_proto.py`](base_station/lora_proto.py). Deterministic Fisher-Yates seeded by `key_id`, 8 channels @ 3.25 MHz starting 902 MHz.
- [x] **CSMA skip-busy** — helper landed: `lp_csma_pick_hop()` in [`firmware/common/lora_proto/lora_proto.c`](firmware/common/lora_proto/lora_proto.c) and `pick_csma_hop()` in [`base_station/lora_proto.py`](base_station/lora_proto.py); default threshold –90 dBm, max 4 skips, falls through to last candidate so a control frame still goes out. Unit tests cover clean-channel, single-skip, all-busy, and threshold-boundary cases. *Caller wiring (RadioLib `scanChannel` on tractor/handheld TX path, base-SPI driver on bridge) and the audit-log skip-event hook still open.*
- [ ] **Spectrum-analyser FHSS verification** (week 6, per [LORA_IMPLEMENTATION.md §8](LORA_IMPLEMENTATION.md)) — confirm 8 channels active, ≤ 12.5 % per-channel dwell over 60 s, no out-of-band emissions, EIRP ≤ +36 dBm. Pre-Phase-9 FCC verification.

**Phase 2.LoRa.3 — Priority queue + airtime cap (per [LORA_IMPLEMENTATION.md §4](LORA_IMPLEMENTATION.md)):**

- [x] **P0/P1/P2/P3 priority queue** in the base-station bridge — [`base_station/lora_bridge.py`](base_station/lora_bridge.py) routes every TX through `_tx_queue` (heap by priority + FIFO tiebreaker) drained by a single `_tx_worker` thread; classification via `classify_priority()` in [`base_station/lora_proto.py`](base_station/lora_proto.py) covered by `test_classify_priority_buckets`. P0 = ControlFrame/Heartbeat/CMD_ESTOP/CMD_LINK_TUNE/CMD_PERSON_APPEARED; P1 = CMD_CLEAR_ESTOP/CMD_ROI_HINT/CMD_REQ_KEYFRAME/CMD_CAMERA_SELECT/CMD_ENCODE_MODE; P2 = telemetry; P3 = image fragments. *Firmware-side queue (handheld + tractor in `lora_proto.c`) still open — those nodes only TX a handful of frame types so an explicit queue is lower-priority there.*
- [ ] **L1/R-6 25 ms-per-fragment airtime cap** — enforced uniformly on P2 telemetry and P3 image fragments. No P2/P3 frame can begin TX if remaining airtime in current opportunity > 25 ms.
- [ ] **R-6 telemetry fragmentation** — oversized `TelemetryFrame` payloads fragment using the `TileDeltaFrame` scheme; base-station bridge reassembles before MQTT publish.
- [ ] **Burst-batching code path** (gated by R-7 measurement) — if retune > 5 ms, batch image fragments so radio retunes at most twice per refresh window (once into image PHY, once back).

**Phase 2.LoRa.4 — Security (per [LORA_IMPLEMENTATION.md §6](LORA_IMPLEMENTATION.md)):**

- [x] **Replay-defence sliding window** — 64-frame per-source `LpReplayWindow` lives in [`firmware/common/lora_proto/lora_proto.c`](firmware/common/lora_proto/lora_proto.c) (`lp_replay_init` / `lp_replay_check_and_update`); used per source in [`firmware/tractor_h7/tractor_m7.ino`](firmware/tractor_h7/tractor_m7.ino) `process_air_frame`. Bit-compatible Python mirror `ReplayWindow` in [`base_station/lora_proto.py`](base_station/lora_proto.py) covered by 5 unit tests in [`base_station/tests/test_lora_proto.py`](base_station/tests/test_lora_proto.py) (duplicate, in-order advance, out-of-order, too-old, 16-bit wrap).
- [x] ~~**Nonce generator**~~ **✅ Done** — `build_nonce` in [`base_station/lora_proto.py`](base_station/lora_proto.py); 12 B = `source_id (1) ‖ seq (2) ‖ epoch_s (4) ‖ random (5)`. C-side mirror now landed as `lp_build_nonce(...)` in [`firmware/common/lora_proto/lora_proto.c`](firmware/common/lora_proto/lora_proto.c) + declaration in [`firmware/common/lora_proto/lora_proto.h`](firmware/common/lora_proto/lora_proto.h).
- [x] ~~**`tools/provision.py`**~~ **✅ Done** — [`tools/provision.py`](tools/provision.py) writes pre-shared 16 B key + 4 B key ID via USB-CDC.
- [ ] **`KEY_ROTATION.md`** (NEW, week 2 per [LORA_IMPLEMENTATION.md §11](LORA_IMPLEMENTATION.md)) — operator-facing key rotation procedure. Companion to `provision.py`. **Decision L-O2 (rotation cadence) deadline: before week 2.**

**Phase 2.LoRa.5 — Multi-source arbitration (per [LORA_IMPLEMENTATION.md §5](LORA_IMPLEMENTATION.md)):**

- [x] ~~**`pick_active_source()`** runs every M7 loop iteration~~ **✅ Done** — [`firmware/tractor_h7/tractor_m7.ino`](firmware/tractor_h7/tractor_m7.ino) line 130, `HEARTBEAT_TIMEOUT_MS = 500` enforced. Failsafe to neutral on `SOURCE_NONE`.
- [ ] **TAKE CONTROL latch** — 30 s P0 priority after button release; persists across heartbeat misses but not across `SOURCE_NONE`.
- [ ] **Source-active publisher** — topic `0x10` carries `active_source` + per-source RSSI/SNR + current SF rung + airtime-% triple `(U_image, U_telemetry, U_total)` at 1 Hz + on every change. *Wire in [`base_station/lora_bridge.py`](base_station/lora_bridge.py) once airtime ledger is integrated.*
- [ ] **Audit log** — every source transition, SF transition, encode-mode transition, FHSS skip event, replay rejection, GCM-tag rejection, CSMA backoff event appended to the [§8.10 black-box logger](MASTER_PLAN.md).

**Phase 2.LoRa.6 — Observability (per [LORA_IMPLEMENTATION.md §7](LORA_IMPLEMENTATION.md)):**

- [x] **`link_monitor.py`** — rolling 10 s airtime ledger per profile; computes `U_image`, `U_telemetry`, `U_total`; alarms if `U_telemetry > 30 %` or `U_total > 60 %`; emits `CMD_ENCODE_MODE` per the image auto-fallback ladder. *Module at [`base_station/link_monitor.py`](base_station/link_monitor.py) is now wired into [`lora_bridge.py`](base_station/lora_bridge.py); alarm thresholds live as `U_TELEMETRY_ALARM` / `U_TOTAL_ALARM` in the bridge worker.*
- [ ] **`tools/lora_rtt.py`** — handheld→tractor→base RTT measurement harness via timestamp echo. Run nightly during build weeks 1–10; audit-log diff per night; flag regressions.
- [ ] **Operator UI surface** — airtime-% bar (green < 40 %, yellow 40–60 %, red > 60 %); current SF rung pill; FHSS hop indicator (channel 1–8); two-source-active banner if both handheld and base are within heartbeat timeout.

**Phase 2.LoRa.7 — Validation gates (per [LORA_IMPLEMENTATION.md §9](LORA_IMPLEMENTATION.md), all must pass before field test):**

- [ ] **L-V1.** L1 P0 starvation — 30-min mixed-mode stress, zero P0 TX-start delays > 25 ms (joint pass with image V1).
- [ ] **L-V2.** L3 failsafe — power-off active source, valve neutral within 500 ms p99 (repeat for HANDHELD, BASE, AUTONOMY).
- [ ] **L-V3.** Three-source arbitration — 30 s latch + 500 ms timeout handover.
- [ ] **L-V4.** TAKE CONTROL preemption — within next M7 tick (≤ 20 ms).
- [ ] **L-V5.** Replay rejection — captured-frame retransmit rejected + logged.
- [ ] **L-V6.** Tamper rejection — bit-flipped frame rejected via GCM tag + logged.
- [ ] **L-V7.** Adaptive SF ladder — step-attenuator sweep, no hunting, 30 s clean before step-up. (2026-10-19: no attenuation equipment, operator; the sweep is not planned. A range walk with natural path loss is the alternative.)
- [ ] **L-V8.** R-6 telemetry fragmentation round-trip — 120 B payload survives bit-identical via fragment+reassemble.
- [ ] **L-V9.** R-7 retune cost recorded; burst-batching code path validated under image load if > 5 ms.
- [ ] **L-V10.** L5 FHSS spectrum-analyser compliance — 8 channels, ≤ 12.5 % dwell, no OOB, EIRP ≤ +36 dBm.
- [ ] **L-V11.** Latency — handheld→valve ≤ 150 ms p99; base→valve ≤ 250 ms p99.
- [ ] **L-V12.** Field range — base mast→tractor ≥ 1 km LoS minimum; handheld→tractor ≥ 500 m minimum.

**Phase 2.LoRa.8 — Open scope decisions (need a human stakeholder):**

- [ ] **L-O1 — Region.** US 915 MHz only for v25, or also EU 868 MHz? Affects FHSS channel plan + per-region key-ID prefix. **Deadline: before week 1 (Phase 0 procurement).** Default if undecided: US 915 MHz only.
- [ ] **L-O2 — Key rotation cadence.** Annual / on-incident-only / never. Affects whether `provision.py` ships with operator-runnable docs or stays a workshop tool. **Deadline: before week 2.** Default if undecided: on-incident-only.
- [ ] **L-O3 — Two-radio split (Revisit-4) field-test escape hatch.** Adopt in v25 if L-V1 / image-V1 joint gate fails in field test, or hold the line and downshift the encoder more aggressively? **Deadline: only on documented gate failure.** Default if undecided: hold the line; revisit only on field failure.

---

## Phase 3 — Handheld firmware

- [ ] Implement `firmware/handheld_mkr/handheld.ino` skeleton with main loop at 50 Hz
- [ ] Wire joystick reads with deadband and calibration
- [ ] Wire button reads with debounce
- [ ] Implement TAKE CONTROL latch logic (30 s after button release)
- [ ] Implement E-STOP detection and signaling
- [ ] Implement OLED status screen (source state, RSSI, battery, take-control countdown)
- [ ] Build ControlFrame from inputs and TX at 50 Hz
- [ ] RX bench-test: send hand-crafted ControlFrame from PC SDR transmitter or another MKR, verify decode + display update
- [ ] LiPo battery + charging verification
- [ ] Move from breadboard to perfboard or custom PCB
- [ ] Enclosure assembly with cable strain relief

---

## Phase 4 — Tractor firmware

### M7 core (`firmware/tractor_h7/tractor.ino`)

- [ ] LoRa modem driver setup
- [ ] Cellular SARA-R412M setup with MKRNB library
- [ ] Implement `pick_active_source()` arbitration (per [LORA_PROTOCOL.md § Multi-source arbitration](LORA_PROTOCOL.md#multi-source-arbitration))
- [ ] Implement source-state tracking (last heartbeat, sequence #, RSSI)
- [ ] Implement IPC to M4 (push active ControlFrame every 50 ms)
- [ ] Implement **Modbus RTU master** to Opta valve controller per [TRACTOR_NODE.md § Modbus RTU register map](TRACTOR_NODE.md#modbus-rtu-register-map-max-carrier--opta)
  - [ ] 50 Hz writes of `valve_coils` + flow setpoints + watchdog_counter
  - [ ] 10 Hz reads of telemetry + safety_state
  - [ ] Detect Opta `WATCHDOG_TRIPPED` or `ESTOP_LATCHED` and propagate up to operator UI
- [ ] Implement telemetry publishers for each topic
- [ ] Implement MQTT-SN packet builder
- [ ] Implement microSD logging (rotated daily)
- [ ] Implement watchdog (M7 watchdog hits → reset; also stops Modbus master → Opta safe-mode within 200 ms)

### M4 core (`firmware/tractor_h7/tractor_m4.cpp`)

- [ ] 100 Hz deterministic loop
- [ ] Read ControlFrame from IPC shared memory
- [ ] Translate axes → valve-coil bitfield + flow setpoint values for Modbus
- [ ] Watchdog: ControlFrame age > 200 ms → zero coils + flow setpoint (Opta will independently catch this too via Modbus watchdog)
- [ ] Bench test: cycle valves with bench Opta + LED stand-ins at 100 Hz

### Hardware E-stop chain

- [ ] Wire latching safety relay (Phoenix Contact PSR series)
- [ ] Wire engine-kill solenoid path
- [ ] Wire 24 V valve coil rail through NC contact
- [ ] Test: M7 watchdog timeout drops valve power within 200 ms
- [ ] Test: handheld E-stop signal triggers safety relay within 200 ms

### Tractor-side telemetry sources

- [ ] Wire **NEO-M9N GPS via Qwiic** (chains off BNO086 on the MCP2221A bus); mount the SMA active patch antenna on cab roof with U.FL→SMA bulkhead pigtail; verify `i2cdetect` sees both 0x42 (GPS) and 0x4A/0x4B (IMU); add a second X8-side service that publishes NMEA at 1 Hz on `lifetrac/v25/telemetry/gps` (`topic_id=0x01`, already in `lora_bridge.py` `TOPIC_BY_ID`)
- [ ] Wire CAN-FD to engine ECU (if engine ECU available) — Deutsch DT04-5P J1939 harness
- [ ] Wire hydraulic pressure sensors (4–20 mA → Opta A0602 inputs, M12-A cordsets); confirm `hyd_supply_psi`/`hyd_return_psi` register values track a calibrated reference gauge
- [ ] Wire **BNO086 IMU via MCP2221A USB→Qwiic adapter** to an X8 USB host port; verify Yocto enumerates `/dev/i2c-N` (`i2cdetect -y N` shows BNO086 at 0x4A or 0x4B). Run a Python service on the X8 that reads the IMU at 50 Hz and publishes `lifetrac/v25/telemetry/imu` MQTT (roll/pitch/yaw + accel) at 5 Hz. The bridge ships it as `topic_id=0x07` over LoRa. (Switch to native I²C wired to the Max Carrier breakout only if a future use case needs sub-millisecond determinism.)
- [ ] Mount **USB UVC webcam** (Logitech C920 or ELP IP67) — route cable through panel-mount USB bulkhead with gland; verify Yocto enumerates as `/dev/video0` (`v4l2-ctl --list-devices`)
- [ ] Bring up GStreamer pipeline on X8: `v4l2src device=/dev/video0 ! image/jpeg ! jpegdec ! v4l2h264enc ! rtph264pay ! udpsink` for first-light WebRTC test
- [ ] Verify each source publishes to correct MQTT topic (per [LORA_PROTOCOL.md topic table](LORA_PROTOCOL.md#telemetryframe-variable-9128-bytes))

---

## Phase 4.5 — Opta valve-controller firmware (Modbus slave)

This is the *industrial I/O layer* that the Max Carrier H7 talks to over RS-485. Most logic ports from [RESEARCH-CONTROLLER/arduino_opta_controller/](RESEARCH-CONTROLLER/arduino_opta_controller/) — strip the MQTT/BLE control surfaces, replace with Modbus slave.

### Setup

- [ ] Install Arduino IDE + Opta board package (`Arduino Mbed OS Opta Boards`)
- [ ] Install `ArduinoRS485` and `ArduinoModbus` libraries
- [ ] Verify Opta WiFi boots, USB-C serial monitor works
- [ ] Verify Opta Ext D1608S enumerates over the expansion bus (`OptaController` API)
- [ ] Verify Opta Ext A0602 enumerates and 0–10 V output reaches full scale on a multimeter

### Modbus slave implementation (`firmware/tractor_opta/opta_valves.ino`)

- [ ] Initialize RS-485 at 115200 8N1 with `ArduinoRS485`
- [ ] Initialize `ArduinoModbus` as **slave at address 0x01**
- [ ] Allocate holding-register block 0x0000–0x0006 (7 registers) per [TRACTOR_NODE.md § Modbus RTU register map](TRACTOR_NODE.md#modbus-rtu-register-map-max-carrier--opta)
- [ ] Allocate input-register block 0x0100–0x010B (12 registers)
- [ ] On each `poll()`:
  - [ ] If `watchdog_counter` (0x0004) hasn't changed in 200 ms → set `safety_state = WATCHDOG_TRIPPED`, force all coils off, force flow setpoints to 0
  - [ ] Otherwise, copy `valve_coils` bitfield (0x0000) to onboard relays + D1608S relays
  - [ ] Copy `flow_setpoint_1/2` (0x0001/0x0002) to A0602 analog outputs (scale 0..10000 → 0..10 V)
  - [ ] If `arm_engine_kill` (0x0006) non-zero, energize engine-kill relay through PSR safety chain
  - [ ] Read all D1608S digital inputs into `digital_inputs` (0x0101)
  - [ ] Read all A0602 analog inputs, scale, write to 0x0102–0x0107
  - [ ] Update `safety_state` based on ignition-sense input + external E-stop loop monitor
- [ ] Implement onboard hardware watchdog (`IWatchdog`) at 500 ms; reset on every successful Modbus loop iteration
- [ ] Drive a GPIO output "Opta-alive" signal that feeds the PSR safety relay's monitored channel; goes low on `WATCHDOG_TRIPPED`
- [ ] Implement boot self-test: cycle each relay briefly, verify A0602 outputs hit 5 V midpoint, log to USB serial

### Carry-over from RESEARCH-CONTROLLER/arduino_opta_controller

- [ ] Port valve sequencing + deadband logic
- [ ] Port [`MICROTRAC_V17.10_OPTIMIZATION.md`](RESEARCH-CONTROLLER/MICROTRAC_V17.10_OPTIMIZATION.md) flow-valve scaling tables
- [ ] Port the four [code-review safety fixes from 2026-04-25](../AI%20NOTES/CODE%20REVIEWS/) (NaN clamp, non-blocking reconnect equivalent, stale-input zeroing, mode-switch polling) into the new Opta firmware from the start — they are already validated bugs

### Bench tests

- [ ] Master simulator (Python `pymodbus` on PC) writes valve_coils with random patterns at 50 Hz; verify Opta tracks within 50 ms
- [ ] Master simulator stops writing watchdog_counter; verify all coils drop within 200 ms
- [ ] Master simulator writes flow_setpoint = 5000; verify A0602 outputs 5.00 ± 0.05 V
- [ ] Pull RS-485 cable mid-operation; verify Opta drops to safe state, recovers cleanly when reconnected
- [ ] Power-cycle Opta while master is writing; verify coils stay off until Opta has completed boot self-test
- [ ] Run for 24 h with master simulator; verify zero missed cycles, zero false watchdog trips

---

## Phase 5 — Base station firmware (Linux side, runs in Docker on X8)

### Containers

- [ ] Write `docker-compose.yml` with services: nginx, web_ui, mosquitto, lora_bridge, timeseries
- [ ] **Mosquitto:** carry over [RESEARCH-CONTROLLER/config/mosquitto.conf](RESEARCH-CONTROLLER/config/mosquitto.conf), bind to LAN-only interface
- [ ] **lora_bridge** (Python):
  - [ ] Read serial from M7 over UART
  - [ ] Decode frames using shared protocol (port `lora_proto.cpp` to `lora_proto.py`)
  - [ ] Decrypt using shared AES-GCM (port `crypto.cpp` to `crypto.py`)
  - [ ] Publish telemetry to MQTT
  - [ ] Subscribe to control topics from web_ui, encrypt + frame, send over UART
  - [ ] Publish link-health topics (RSSI, SNR, loss)
- [ ] **web_ui** (FastAPI + Jinja2 + WebSockets):
  - [ ] HTTP routes: `/`, `/map`, `/telemetry`, `/log`, `/settings`, `/diagnostics`
  - [ ] WebSocket endpoint `/ws` for control + telemetry stream
  - [ ] Static assets: HTML, CSS, JS joystick widget
  - [ ] Authentication: **single shared PIN** (4–6 digits) configured at first boot, per [MASTER_PLAN.md §8.5](MASTER_PLAN.md)
- [ ] **nginx:** reverse proxy to web_ui + static asset caching. **Plain HTTP on port 80, LAN-only** per [MASTER_PLAN.md §8.5](MASTER_PLAN.md) (no TLS for v25; threat model is "physical LAN access = trusted operator").
- [ ] **timeseries:** InfluxDB or SQLite storing all `lifetrac/v25/telemetry/*` topics

### Web UI front-end (browser-side JavaScript)

- [ ] Touch-friendly virtual joystick widget (canvas-based; check `nipplejs` library)
- [ ] WebSocket client with auto-reconnect
- [ ] Live telemetry sidebar (RPM, oil T, battery, RSSI, source)
- [ ] E-STOP button (always-active; sends over both LoRa via lora_bridge AND cellular MQTT)
- [ ] Source-active banner ("HANDHELD HAS CONTROL", "BASE HAS CONTROL", etc.)
- [ ] REQUEST CONTROL button (visible when not active source)
- [ ] Map page with Leaflet + cached OpenStreetMap tiles + live GPS marker
- [ ] Telemetry graph page with Plotly or Chart.js
- [ ] Diagnostics page with link-health graphs

### Base station services (Linux only)

Per [MASTER_PLAN.md §8.2](MASTER_PLAN.md), the base station runs **no Arduino firmware**. There is no `firmware/base_h7/` target to build, flash, or CI. 2026-05-04 interface update: revalidate the original raw-SPI assumption for `base_station/lora_bridge.py`; Arduino's X8 Max Carrier example drives the onboard Murata LPWAN module through `/dev/ttymxc3` AT commands, not a `/dev/spidev*` SX1276 node.

### Image pipeline (per [IMAGE_PIPELINE.md](IMAGE_PIPELINE.md), [MASTER_PLAN.md §8.19](MASTER_PLAN.md), [BASE_STATION.md § Image pipeline](BASE_STATION.md#image-pipeline-portenta-x8-linux-side), [LORA_PROTOCOL.md § TileDeltaFrame](LORA_PROTOCOL.md#tiledeltaframe-image-pipeline-i--p-frames))

**Phase 5.0 — Protocol-level reservations (do FIRST, before any image-pipeline code lands):**

- [x] **Reserve topic ID `0x28`** `video/motion_vectors` in [LORA_PROTOCOL.md](LORA_PROTOCOL.md) (optical-flow microframes, degraded mode Q)
- [x] **Reserve topic ID `0x29`** `video/wireframe` in [LORA_PROTOCOL.md](LORA_PROTOCOL.md) (PiDiNet edges, extreme degraded mode P)
- [x] **Reserve topic ID `0x2A`** `video/semantic_map` as **v26-only** placeholder in [LORA_PROTOCOL.md](LORA_PROTOCOL.md) (do NOT implement in v25)
- [x] **Reserve opcode `0x63`** `CMD_ENCODE_MODE` (base → tractor, P2): `{full | y_only | motion_only | wireframe}` for the §3.4 auto-fallback ladder
- [x] **Add Badge enum table** to [LORA_PROTOCOL.md](LORA_PROTOCOL.md) per [IMAGE_PIPELINE.md §3.3](IMAGE_PIPELINE.md): `Raw`, `Cached`, `Enhanced`, `Recolourised`, `Predicted`, `Synthetic`, `Wireframe` — base attaches, browser must fail-closed if missing/malformed
- [ ] **LoRa PHY revisit — Revisit-3** (per [IMAGE_PIPELINE.md §13.1](IMAGE_PIPELINE.md)): **✅ Spec shipped** in [IMAGE_PIPELINE.md §3.4](IMAGE_PIPELINE.md). `link_monitor.py` implementation (week 5): use `RadioLib::getTimeOnAir`, apply 3-window hysteresis, surface `U` + ladder rung on telemetry topic `0x10`
- [ ] **LoRa PHY revisit — Revisit-4** (per [IMAGE_PIPELINE.md §13.2](IMAGE_PIPELINE.md)): **✅ Documented** in [MASTER_PLAN.md §8.17.1](MASTER_PLAN.md) as the v26 escape hatch. **Not adopted for v25.** No build action; revisit only if the C1 gate fails in field testing.
- [ ] **LoRa PHY revisit — Revisit-5** (per [IMAGE_PIPELINE.md §13.1](IMAGE_PIPELINE.md)): **✅ Policy shipped** in [MASTER_PLAN.md §8.17](MASTER_PLAN.md) — 8-channel FHSS across 902–928 MHz, 3.25 MHz spacing, ~12.5 % per-channel dwell. Implementation: deterministic hop sequence in `lora_proto.cpp` seeded by AES key ID; CSMA skip-busy-channel rule. Bench-verify duty calc with spectrum analyser before [Phase 9 FCC verification](#phase-9--documentation-regulatory-release).
- [ ] **LoRa PHY revisit — R-6** (per [IMAGE_PIPELINE.md §13.1](IMAGE_PIPELINE.md)): **✅ Policy shipped** in [MASTER_PLAN.md §8.17](MASTER_PLAN.md) — P2 telemetry frames inherit the 25 ms airtime cap; oversized topic payloads fragment using the `TileDeltaFrame` scheme. Implementation: extend the fragment scheme to `TelemetryFrame` in `lora_proto.cpp`; base-station bridge reassembles before MQTT publish.
- [ ] **LoRa PHY revisit — R-7** (per [IMAGE_PIPELINE.md §13.3](IMAGE_PIPELINE.md)): **Week 1 bench task** — measure actual `CMD_LINK_TUNE` retune cost (`setFrequency` + `setSpreadingFactor` + `setBandwidth` + `setCodingRate`) on the SX1276 via RadioLib. **If > 5 ms,** implement burst-batching of image fragments so the radio retunes at most twice per refresh window. Until measured, plan the burst-batching code path conservatively.
- [ ] **LoRa PHY revisit — R-8** (per [IMAGE_PIPELINE.md §13.1](IMAGE_PIPELINE.md)): **✅ Policy shipped** in [MASTER_PLAN.md §8.17](MASTER_PLAN.md) and [IMAGE_PIPELINE.md §3.4](IMAGE_PIPELINE.md) — require N=3 consecutive bad 5 s windows for any SF or `CMD_ENCODE_MODE` ladder transition. Implementation: hysteresis state machine in the SF-ladder logic in `lora_proto.cpp` and in `link_monitor.py`.

**Phase 5A — Foundation (CPU-only, no AI accelerator required, ships value alone):**

- [ ] `image_pipeline/reassemble.py` — collect `TileDeltaFrame` (topic `0x25`) fragments, time out missing fragments, mark stale tiles
- [ ] `image_pipeline/canvas.py` — persistent tile canvas; replace changed tiles in place; on `base_seq` mismatch send `CMD_REQ_KEYFRAME` (opcode `0x62`); **attaches the badge enum to every published tile**
- [ ] `image_pipeline/accel_select.py` — auto-detect Coral at startup; export `HAS_CORAL` for downstream stages; expose status to the UI
- [ ] **`firmware/tractor_x8/image_pipeline/register.py`** — phase-correlation pre-diff image registration (NEON-accelerated, ~5 % CPU). **Non-negotiable** per [IMAGE_PIPELINE.md week 2](IMAGE_PIPELINE.md): without this, byte-savings collapse the moment the tractor moves
- [ ] **`encode_tile_delta.py --y-only` + base-side `image_pipeline/recolourise.py`** — scheme Z (Y-only luma + 30 s colour reference + base recolouriser, `Recolourised` badge). Inserted at week 2.5 per [IMAGE_PIPELINE.md §8](IMAGE_PIPELINE.md)
- [ ] **`image_pipeline/link_monitor.py`** — rolling 10 s `bytes/refresh`; emits `CMD_ENCODE_MODE` per the auto-fallback ladder (`full ≥400 B`, `y_only 150–400 B`, `motion_only 50–150 B`, `wireframe <50 B`)
- [ ] **`image_pipeline/bg_cache.py`** — rolling per-tile median keyed on segmenter class output; fills missed tiles with `Cached` badge + age (the only hole-filler available without an AI inpainter)
- [ ] **`image_pipeline/state_publisher.py`** — WebSocket publisher: canvas tiles + per-tile age + per-tile badge enum + detection vectors + safety verdicts + accelerator status. **All authoritative state lives here, not in the browser**
- [ ] **`image_pipeline/fallback_render.py`** — server-side 1 fps render of the canvas, for HDMI console + headless QA (kept alive even when browser is the primary surface)

**Phase 5A.B — Browser-tier offload (mandatory in Phase 1, not deferred — per [IMAGE_PIPELINE.md §6](IMAGE_PIPELINE.md)):**

Lives in `base_station/web_ui/static/img/`. Capability floor = WebGL 2 + Canvas 2D; opportunistic WebGPU with WebGL fallback; defer WebNN to v26.

- [ ] `canvas_renderer.js` — WebSocket subscriber; per-tile blits to Canvas 2D in an OffscreenCanvas Worker
- [ ] `fade_shader.js` — WebGL 2 fragment shader for per-tile cross-fade (~3 display frames, target 60 fps local)
- [ ] `staleness_overlay.js` — yellow tint + age-in-seconds rendering (consumes `age_ms` from base, never computes locally)
- [ ] `badge_renderer.js` — reads badge enum per tile; **fail-closed if missing/malformed** (refusal-to-display logged to base health endpoint)
- [ ] `detection_overlay.js` — bounding-box rendering from `state_publisher` detection vectors
- [ ] `accel_status.js` — "AI accelerator: online / offline / degraded" pill, always visible
- [ ] `raw_mode_toggle.js` — one-click toggle to most-recent-bytes-only view; choice logged to base audit endpoint
- [ ] **Trust-boundary documentation in [BASE_STATION.md](BASE_STATION.md)** per [IMAGE_PIPELINE.md §6.1](IMAGE_PIPELINE.md): table of what stays browser-only (display polish) vs what never goes to the browser (safety detector, ROI generation, badge decisions, anything autopilot might consume)
- [ ] **Browser test matrix gate** (Phase-1 completion gate): Latest Chrome on a $200 Android tablet, latest Safari on a 2020 iPhone SE, latest Firefox on a Linux laptop, latest Chrome on a Windows laptop — all four must render canvas + per-tile fade + staleness + badges + raw-mode toggle correctly

**Phase 5B — Base-side AI (CPU first, Coral if available):**

- [ ] `image_pipeline/superres_cpu.py` — Real-ESRGAN-General-x4v3 via [ncnn](https://github.com/Tencent/ncnn) on the A53 cores at **0.5–1 fps** (not 30 fps); benchmark gate ≤300 ms/frame; sets `Enhanced` badge
- [ ] `image_pipeline/superres_coral.py` — Edge-TPU port of Real-ESRGAN; only used iff `HAS_CORAL` and the spike (Phase 0) passed; benchmark gate ≤30 ms/frame
- [ ] `image_pipeline/detect_yolo.py` — **independent base-side safety detector (R6, two-detector pattern)**; CPU path = YOLOv8-nano OR NanoDet-Plus per AGPL decision, Coral path = YOLOv8-medium. **Two-detector disagreement banner in UI** when tractor `0x26` and base detectors disagree on a high-confidence object; log to §8.10 logger for v26 retraining
  - [ ] **OPEN SCOPE DECISION O1 — AGPL stance** on Ultralytics YOLOv8 (AGPL-3.0) vs. NanoDet-Plus (Apache-2.0). **Deadline: before week 6.** Default if undecided: NanoDet-Plus, accept ~5 % accuracy reduction. See [IMAGE_PIPELINE.md §10](IMAGE_PIPELINE.md)
- [ ] **`image_pipeline/motion_replay.py`** — apply `0x28` motion vectors to existing canvas; sets `Predicted` badge (Q degraded mode)
- [ ] **`image_pipeline/wireframe_render.py`** — render `0x29` wireframe over canvas; sets `Wireframe` overlay (P extreme degraded mode). *Dead code on the strict path; the proposed replacement is the vector scene mode, RS-13.*
- [ ] **Tractor-side `encode_motion.py`** — optical-flow microframe encoder for topic `0x28`
- [ ] **Tractor-side `encode_wireframe.py`** — PiDiNet edge encoder for topic `0x29`. *Dead code; see RS-13.*
- [ ] **OPEN SCOPE DECISION O2 — Coral on the v25 BOM** — order it for the spike, or skip entirely? **Deadline: before week 5** (Phase-0 spike must complete by then). Default if undecided: ship CPU-only Stack-NoCoral as primary; Coral added in v25.5 if a later spike succeeds. See [IMAGE_PIPELINE.md §10](IMAGE_PIPELINE.md)
- [ ] `image_pipeline/interp_rife.py` *(optional, Coral-only)* — RIFE frame interpolation between thumbnail arrivals; under `Enhanced` badge
- [ ] `image_pipeline/inpaint_lama.py` *(optional, Coral-only)* — LaMa-Fourier fill of stale tiles; under `Synthetic` badge; opt-in only

**Phase 5C — Operator UX safety rules (mandatory before live hydraulic test):**

- [ ] Staleness clock visible on every displayed canvas, always
- [ ] "Enhanced" / "Synthetic" badge on any non-1:1 pixel (super-resolved, RIFE-interpolated, LaMa-inpainted, AI-colorized)
- [ ] Never hide loss — partial / corrupt canvas shown with gaps visible, never extrapolated and hidden
- [ ] One-click "raw mode" toggle — most-recent received bytes only, no enhancement
- [ ] Audit log: which view-mode (raw / enhanced) the operator was using when each command was issued; persisted to the §8.10 black-box logger
- [ ] **"AI accelerator: online / offline / degraded"** indicator visible on the operator console at all times

### Tractor image pipeline (per [TRACTOR_NODE.md § Image pipeline](TRACTOR_NODE.md#image-pipeline-portenta-x8-linux-side)) — *no Coral on tractor*

- [ ] `firmware/tractor_x8/image_pipeline/capture.py` — V4L2 → 384×256 YCbCr buffer per camera
- [ ] `tile_diff.py` — pHash-based 32×32 tile-change detector, NEON-accelerated, ≤30 ms for 96 tiles
- [ ] `roi.py` — read valve activity from H747 over IPC, classify mode (loading / driving / idle), produce ROI mask; honour `CMD_ROI_HINT` (opcode `0x61`)
- [ ] `detect_nanodet.py` — [NanoDet-Plus](https://github.com/RangiLyu/nanodet) (Apache-2.0) at 320×320 INT8, six classes; benchmark gate ≤50 ms p99 on the X8 A53s
- [ ] `encode_tile_delta.py` — per-tile WebP at q15/q40/q60 by ROI/detection; assemble `TileDeltaFrame` body
- [ ] `fragment.py` — split into ≤25 ms airtime fragments
- [ ] `ipc_to_h747.py` — hand fragments to the M7 firmware ring buffer at P3
- [ ] **`CMD_PERSON_APPEARED` (opcode `0x60`)** — on first new high-confidence person/animal/vehicle in frame, emit P0 alert with normalised bbox centroid; promote next image transmission to P1 for one frame
- [ ] **Multi-camera attention multiplexing** — front=70 / bucket=25 / rear=5 default; reverse-stick-driven flip; person-detection-driven 90 % promotion
- [ ] **Logger requirement** — every captured canvas + detection set + operator command + active-view-mode appended to the §8.10 black-box logger (builds the v26 fine-tuning dataset)

**Phase 5D — Validation gates (must all pass before field test, per [IMAGE_PIPELINE.md §9](IMAGE_PIPELINE.md)):**

- [ ] **V1.** Image-pipeline P0 starvation gate: 30-min mixed-mode stress run, **zero P0 ControlFrame TX-start delays >25 ms attributable to image fragments**
- [ ] **V2.** End-to-end image latency: capture → base UI repaint, ≤500 ms p99 CPU-only, ≤300 ms p99 with Coral
- [ ] **V3.** `CMD_PERSON_APPEARED` end-to-end: walk a person across the FOV, alert reaches base UI in ≤250 ms p99
- [ ] **V4.** `CMD_REQ_KEYFRAME` recovery: induce I-frame loss, confirm base detects mismatch and tractor returns a fresh I within 1 refresh
- [ ] **V5.** Coral fallback: yank Coral mid-operation, confirm UI flips to "AI accelerator: offline" within 10 s and pipeline continues degraded
- [ ] **V6.** **Auto-fallback ladder validation** — attenuate the LoRa link in 50 B/s steps; verify the encoder downshifts cleanly through `full → y_only → motion_only → wireframe` without operator intervention and without losing the canvas
- [ ] **V7.** **Browser test matrix** — all four target browsers (Chrome/Android, Safari/iOS, Firefox/Linux, Chrome/Windows) render canvas + fade + badges + raw-mode toggle correctly
- [ ] **V8.** **Two-detector cross-check** — tractor `0x26` vs. base `detect_yolo.py` disagreements surface in UI within one refresh; logged to §8.10 black-box logger
- [ ] **V9.** Operator-UX safety rules (Phase 5C) all visible and functional — pre-condition for any live hydraulic test
- [ ] **V10.** **Trust-boundary fail-closed** — patch a tile in transit to remove its badge enum; browser **must refuse to display** the tile and log the refusal to the base health endpoint

---

## Phase 6 — Mast antenna installation (base station)

- [ ] Site survey: choose mast location (clear LoS to typical work area, away from buildings)
- [ ] Install ground rod, ≥2.5 m driven
- [ ] Erect mast (concrete base or guyed)
- [ ] Mount 8 dBi omni at top
- [ ] Run LMR-400 coax inside conduit
- [ ] Install lightning arrestor at mast base, ground to dedicated rod
- [ ] Verify SWR < 2:1 with VNA (or NanoVNA)
- [ ] Range-test by driving handheld+vehicle away from base, log RSSI vs distance

---

## Phase 7 — Integration & end-to-end testing

- [ ] All three nodes powered, in same room, exchange frames at 1 m bench distance
- [ ] Single-source test: only handheld active → tractor follows handheld
- [ ] Single-source test: only base UI active → tractor follows base
- [ ] Two-source test: both handheld and base active → tractor follows handheld (priority)
- [ ] Handover test: handheld releases control → tractor switches to base after 30 s latch + 500 ms timeout
- [ ] TAKE CONTROL test: base controlling → handheld grabs control with button → tractor switches immediately
- [ ] Failsafe test: power-off handheld while it's active source → tractor goes to neutral within 500 ms
- [ ] Failsafe test: power-off base while it's active source → tractor goes to neutral within 500 ms
- [ ] Replay attack test: capture a frame, retransmit later → tractor rejects
- [ ] Tamper test: flip a bit in a captured frame, retransmit → tractor rejects
- [ ] Latency measurement: handheld joystick → tractor valve, target ≤ 150 ms median
- [ ] Latency measurement: base UI joystick → tractor valve, target ≤ 250 ms median

---

## Phase 8 — Field testing

- [ ] Range test: base mast → tractor at 1 km, 5 km, 10 km, 15 km LoS
- [ ] Range test: base mast → tractor through light foliage at 1 km, 3 km
- [ ] Range test: handheld → tractor at 100 m, 500 m, 1 km, 2 km
- [ ] Vibration test: drive tractor over rough ground, verify no enclosure issues, no spurious failsafes
- [ ] Cellular fallback test: physically unplug LoRa antenna at tractor → verify cellular telemetry continues
- [ ] Engine-crank brown-out test: cold-start engine while tractor MCU is running → verify LiPo backup carries through
- [ ] Rain/IP rating test: spray-test enclosures with garden hose
- [ ] 24-hour soak test in shop: simulate normal operation pattern, log all events
- [ ] 7-day deployment test on real work site, log everything, fix any issues
- [ ] Document field-test results, update [HARDWARE_BOM.md](HARDWARE_BOM.md) with any part substitutions

---

## Phase 9 — Documentation, regulatory, release

- [ ] Write hookup guide (consolidated from [TRACTOR_NODE.md](TRACTOR_NODE.md), [BASE_STATION.md](BASE_STATION.md), [HANDHELD_REMOTE.md](HANDHELD_REMOTE.md))
- [ ] Write operator manual (how to use the handheld + web UI)
- [ ] Verify FCC §15.247 compliance with spectrum analyzer (handheld at +14 dBm, tractor at +20 dBm, base at +20 dBm + 8 dBi antenna = +26.3 dBm EIRP, all under +36 dBm limit)
- [ ] Open-source the firmware under GPLv3 (matching Meshtastic / RadioLib community norms)
- [ ] Open-source the web UI under AGPLv3 (so improvements stay open)
- [ ] Update top-level [LifeTrac-v25/README.md](../README.md) to reference this controller design
- [ ] Update [LifeTrac-v25/TODO.md](../TODO.md): mark "wireless control" item as in-progress, link here
- [ ] Tag a `controller-v1.0.0` release on GitHub
- [ ] Add controller hardware to the v25 main BOM

---

## Portenta H7-only platform profile (H7)

From the 2026-10-13 analysis for [issue #141](https://github.com/OpenSourceEcology/LifeTrac/issues/141)
(the X8 may be export-restricted): an H7-only build is practical. The base
becomes an H7 USB radio gateway plus a PC, the tractor H7 owns the radio
directly, and video comes from a second H7 with a camera. Options, wiring
facts and the scheduling design: [PLATFORM_H7.md](PLATFORM_H7.md). Items
marked *(both)* also improve the X8's onboard H747.

**Order of work** (agreed 2026-10-22). The X8 stays the main path and the H7
profile stays an option, so work runs in three stages:

1. *Software only, useful to both profiles; no hardware needed.* H7-4 (done),
   then H7-4c (handheld framing vs the L072; needs a design call), H7-4a,
   the H7-7 SIL model (four classes plus a model of the L072
   FIFO ring) before its C, H7-13, H7-16 and H7-10. Each lands with a host
   test, like `tractor_h7/bench/methodg_sil/`.
2. *Bench checks; no RF transmit and no board flashing without Dorkmo's OK.*
   H7-1 (is `Serial3` the Murata UART, and fix BRINGUP_MAX_CARRIER.md §1.1,
   which calls it the modem) and H7-4b (RS-485 and X8-link pins on the Max
   Carrier). H7-5 is the first on-air step and waits for an explicit GO.
3. *No full H7-only migration until stages 1 and 2 land.* That covers moving
   folders (H7-17), new device sketches (H7-2, H7-6, H7-9), the base stack on
   a PC (H7-3) and the MASTER_PLAN/BOM changes (H7-18). H7-19 (export
   classification) runs in parallel and must finish before buying H7 parts.

**Platform bring-up**

- [ ] **H7-1 Confirm the Murata UART on Max Carrier + H7** — the ABX00043
  pinout puts the L072 on HD SERIAL3 (J2-25/27) and the cell modem on HD
  SERIAL1, so `Serial3` should be the radio. Verify the mbed
  `PORTENTA_H7_M7` variant maps `Serial3` to those pins, ping the L072 with
  `portenta_m7_l072_passthrough_ping`, then correct the "Serial3 is the
  modem" exclusion in [BRINGUP_MAX_CARRIER.md §1.1](firmware/murata_l072/BRINGUP_MAX_CARRIER.md).
- [ ] **H7-2 `firmware/base_h7_gateway/`** — USB-CDC ↔ L072 HostLink
  passthrough plus L072 RESET/BOOT0 control, built from the
  `LIFETRAC_MH_SOFT_BRIDGE` mode. Add an L072 flash path through the gateway
  to `bench_tools/flash_l072.sh`.
- [ ] **H7-3 Base stack on a PC** — run `base_station/` against the gateway
  on `/dev/ttyACM0`; add a PC compose file and native-run notes (Docker
  Desktop on Windows cannot pass a USB serial port through).
- [x] **H7-4 Join the control application to Method G** *(both)* — done
  2026-10-22 in software. `tractor_h7.ino` now runs arbitration, the Modbus
  master, AES-GCM and the IP-107 queue in the Method G build too; only a
  small "radio transport" section differs from RadioLib, which stays a bench
  option. `RX_FRAME_URC` packets feed the KISS decoder (same application
  payload as RadioLib; the on-air packet differs, see H7-4c). TX sends one `TX_FRAME_REQ` at
  a time (K = 1), released by `TX_DONE_URC`, a matching `ERR_PROTO_URC`,
  `BOOT_URC` or a timeout, never by `FAULT_URC` (`murata_host/mh_link.c`).
  Host tests: `bench/h7_host_proto/mh_link_vectors.c` and
  `bench/methodg_sil/run.sh` (the real sketch against a fake L072 and Opta),
  both in CI. `LIFETRAC_MH_PROBE_ONLY=1` keeps the old link-probe build.
  Not yet run on hardware (H7-5).
- [ ] **H7-4a SF ladder over Method G** *(both)* — the ladder is idle in the
  Method G build because the L072 owns SF/BW and has no per-SF CFG key (only
  `REG_PROFILE`). Decide whether the H7 drives profile changes (CFG_SET with
  the CMD_LINK_TUNE handshake) or the ladder moves into the L072, then
  re-enable it with a SIL test. Also decide whether the H7 should CFG_SET TX
  power and the regional profile at boot instead of trusting L072 defaults.
- [ ] **H7-4c Handheld link-layer compatibility with the L072** *(both)* —
  the stock L072 build (`LIFETRAC_FHSS_TX_ROUTED` in `murata_l072/Makefile`)
  prefixes every TX packet with the 8-byte hop header (`lora_pkt_hdr`) and
  `sx1276_rx.c` drops any RX packet without one, while `handheld_mkr.ino`
  sends bare KISS packets on a fixed channel. So the MKR handheld cannot
  reach a Method G tractor (X8 or H7) today; the base path through another
  L072 is unaffected. Decide between teaching the handheld the hop header
  and hop schedule, or an explicit L072 compatibility mode (unrouted RX on a
  fixed channel), then add a test that runs handheld packets through the
  L072 receive parser. Must land before H7-5 uses the handheld. Found by
  Copilot on PR #162.
- [ ] **H7-4b Max Carrier pin map for the control app** — `setup()` still
  uses the legacy `RS485.setPins(PA_9, PA_10, PB_3)`; PA_9 is USART1 TX
  (`Serial1`), and the Max Carrier pinout puts RS-485 on SERIAL0. Confirm
  the RS-485 and X8-link UARTs alongside H7-1 and move them behind build
  config. Bench check only, no RF transmit.
- [ ] **H7-5 Standalone tractor H7 milestone** — control and telemetry only
  (no video): Method G link to the base gateway, Modbus to the bench Opta,
  M4 100 Hz loop, failsafe timings re-measured on the H7.

**Camera H7 and scheduling**

- [ ] **H7-6 Camera link driver** — tractor H7 as SPI controller on J5 SPI1
  with a data-ready line (in-enclosure camera), or UDP over Ethernet J17
  (remote camera housing). Framing from `ipc_to_h747.py` with CRC-16/32 in
  place of CRC-8, bounded reads per loop, stale flag in telemetry.
- [ ] **H7-7 P0–P3 TX scheduler on the M7** *(both)* — extend the two-class
  IP-107 queue to the four classes of
  [LORA_PROTOCOL.md](LORA_PROTOCOL.md#priority-class-policy-canonical), add the
  refresh-cancelable P3 mailbox and an airtime ledger. The L072 ring is pure
  FIFO with no P0 lane, so until RS-10.12 lands this is a **bounded,
  non-strict** policy ([PLATFORM_H7.md §6](PLATFORM_H7.md#6-scheduling-messages-between-the-two-h7s)
  rule 2): at most `K` non-P0 frames in flight at the L072, at most one P0
  in flight there (parked or on air), and no new non-P0 submits while a P0
  waits. The gate and the `K` count are released by any terminal event:
  `TX_DONE_URC`, an `ERR_PROTO_URC` with the frame's seq (including the
  drain-time `FORBIDDEN` from `host_cmd_service_tx_mailbox()`), `BOOT_URC`
  (clears everything), or a timeout from submit that allows one ToA ceiling
  plus one slot for each frame ahead and for itself (lost URCs). A
  `FAULT_URC` is not terminal: `main.c` emits diagnostic faults with the TX
  ring intact, so it releases nothing. Waiting P0s keep LORA_PROTOCOL's
  depth-1 latest-wins slot per source and kind, and `CMD_ESTOP` has its own
  never-replaced slot that goes first. Defaults hold the §8.15 E-stop gate
  (<500 ms p99): `K = 1` at FHSS (~400 ms worst case) and `K = 3` at DTS
  (~390 ms). `K = 2` at FHSS (~560 ms) needs §8.15 formally revised first
  (the open tension in RS-9.7). Strict P0 priority depends on RS-10.12. Port
  `pack_telemetry_fragments` to C. Extend `test_m7_tx_queue_sil.py` to four
  classes with a model of the FIFO ring before writing the C. Assert the
  worst-case first-ESTOP wait for an ESTOP arriving behind an already-parked
  P0, that every terminal event (including a drain-time error, a reset and a
  lost URC) reopens the gate, that a `FAULT_URC` alone releases nothing, and
  that no P0 of one source or kind ever replaces another's.
- [ ] **H7-8 Pull-model camera protocol** — `REQ_FRAME(budget, now_ms)` from
  the tractor, one frame or "none" back, `capture_ms` on the tractor clock,
  mapped from the camera's own capture tick through an offset learned from
  each request (never the request time itself), downlink
  `CMD_CAMERA_SELECT` / `CMD_REQ_KEYFRAME` / `CMD_ENCODE_MODE` /
  `CMD_ROI_HINT`, and rate-limited `CMD_PERSON_APPEARED` raised only by the
  tractor M7.
- [ ] **H7-9 `firmware/camera_h7/`** — Portenta H7 + Vision Shield (mono)
  first; Nicla Vision as the colour option. Port the VS1 encoder (OpenMV
  MicroPython + `ulab` first, C where profiling says so). Build a harness that
  runs the golden vectors from `base_station/tests/test_vector_codec.py`
  against the ported codec (`test_vs1_codec_parity_sil.py` only checks that
  the two Python codec copies are identical, so it cannot cover a port), and
  measure fps against the A53 estimate in VECTOR_SCENE.md §2. Add a small
  on-device person detector; the safety case must not depend on it.
- [ ] **H7-10 Mono VS1 behaviour** — define how VS1 behaves without colour
  (grey fills, no L2 plants layer) and surface it in the UI badge.

**Making better use of the H747** *(both)*

- [ ] **H7-11 Sensors on the H7** — GPS and IMU on J5 I²C with timeouts and
  bus recovery on the M7 (never the M4), PPS on a GPIO, logging to SDRAM ring
  plus microSD, params in KVStore. Record the §8.10 rule change in
  [DECISIONS.md](DECISIONS.md).
- [ ] **H7-12 Hardware watchdog and fault capture** — independent watchdog
  on each core, a reset-cause and HardFault record kept across reset in
  backup SRAM, reported in the next telemetry frame.
- [x] **H7-13 Use the hardware RNG** for nonce seeds and key generation —
  nonces done 2026-10-23. The 5-byte AES-GCM nonce tail in `tractor_h7.ino`
  now comes from the H747 RNG (mbed `trng_api`, `DEVICE_TRNG`) through
  `lt_entropy.c`, which latches on a repeated 32-bit word (stuck RNG); with
  no entropy the frame is dropped, never sent. This fixed a real bug: the old
  tail was a xorshift seeded from the UID and boot-time clock (X8) or
  unseeded `random()` (H7), so after every reset the tractor reused the same
  nonces under the same key (seq and seconds restart at boot too). Host
  tests: `bench/h7_host_proto/lt_entropy_vectors.c` and the stuck-RNG and
  fresh-tail checks in `bench/methodg_sil/`. Key generation still happens on
  the PC (`tools/provision.py`); the on-tractor pairing bootstrap
  (cross-cutting "Device pairing") should draw from `lt_entropy` when it is
  written.
- [ ] **H7-14 Dual-bank A/B firmware images** — use the H747's two flash
  banks for a verified update with rollback (USB-only per MASTER_PLAN §8.16).
- [ ] **H7-15 M7/M4 isolation** — MPU regions so the M7 cannot write the M4's
  control state except through the shared-memory mailbox, with hardware
  semaphores on that mailbox.
- [ ] **H7-16 Loop-timing telemetry** — M4 loop jitter, M7 loop period and
  queue depths in the health counters, so H7-5 and later changes are
  measured, not assumed.

**Docs, CI and procurement**

- [ ] **H7-17 Platform profile switch** — `LIFETRAC_PLATFORM_X8` /
  `LIFETRAC_PLATFORM_H7` in `lifetrac_build_config.h`; move the X8-only
  units into `tractor_h7/platform_x8/`; CI jobs for the H7 profile with
  `LIFETRAC_MH_SERIAL=Serial3`, `base_h7_gateway` and `camera_h7`.
- [ ] **H7-18 Docs** — MASTER_PLAN §8.9 amendment listing both profiles, a
  profile column in HARDWARE_BOM, and H7 variants of TRACTOR_NODE,
  BASE_STATION, POWER_MANAGEMENT, FIRMWARE_UPDATES and the bench quickstart.
- [ ] **H7-19 Export classification** — confirm the ECCN of the exact H7 SKU
  and of the camera board (Vision Shield or Nicla Vision) with Arduino before
  buying, and record it in the BOM.

---

## Cross-cutting concerns (must address before Phase 7 integration)

These items cut across all three nodes and don't fit neatly into a single phase. Address each before end-to-end integration testing.

### Device pairing & key provisioning

- [ ] Define pairing bootstrap: tractor X8 generates AES-128 key + node ID on first boot, displays as **QR code** on its status OLED (or web UI for headless tractors)
- [ ] Handheld pairing flow: phone app or laptop scans tractor QR → writes key + node ID to MKR WAN 1310 over USB-C serial (one-time setup tool in `tools/pair_handheld.py`)
- [ ] Base station pairing: scan same QR from base X8 web UI `/settings/pair` page → key stored in encrypted config file
- [ ] Re-pair / key-rotation procedure documented in `OPERATIONS_MANUAL.md`
- [ ] Persistent AES-GCM nonce counter in tractor flash (survives reboot) to prevent replay-attack window after power cycle
- [ ] **Handheld nonce entropy** — `handheld_mkr.ino` builds its 5-byte nonce
  tail from `random()` with no `randomSeed()`, and seq and seconds restart at
  boot, so the handheld repeats nonces under the fleet key after every power
  cycle (the tractor side was fixed by H7-13). The SAMD21 has no RNG: use a
  persistent boot counter in flash in the nonce, or a hardware entropy source
  on the board if one is fitted, and add a test.

### Firmware update strategy

- [ ] Document update path per node in `FIRMWARE_UPDATES.md`:
  - Tractor X8 / base X8: OTA over cellular (X8 pulls signed image, A/B partition rollback)
  - Tractor / base H7 co-MCU: flashed from X8 over internal SPI/UART
  - Opta: flashed from tractor X8 over RS-485 (Modbus file-transfer extension) OR USB in shop
  - Handheld MKR: USB-C only (too small a RAM for OTA over LoRa)
- [ ] Code-sign all binaries (Ed25519); X8 verifies before flashing co-MCUs

### Time synchronization

- [ ] Base X8 syncs to NTP over cellular, exposes time as LoRa beacon (1 Hz on a reserved frame type)
- [ ] Tractor X8 disciplines its RTC from base beacon when available, falls back to GPS PPS, falls back to free-running RTC
- [ ] All telemetry timestamps in UTC microseconds; document in `LORA_PROTOCOL.md`

### Safety case & cybersecurity

- [ ] Write `SAFETY_CASE.md`: hazard analysis (HAZOP-lite), claim ISO 13849 PL=c on the E-stop chain, document Phoenix PSR wiring as the safety function
- [ ] Document Modbus RS-485 link as a trust boundary (sealed enclosure, no external access)
- [ ] Base-station web UI: require WireGuard / Tailscale tunnel for any non-LAN access (no public HTTP exposure); document in `BASE_STATION.md`
- [ ] HTTPS + basic auth on LAN-only web UI as defence-in-depth

### Missing documentation

- [ ] Write `NON_ARDUINO_BOM.md` — consolidated DigiKey / Mouser / L-com / Phoenix Contact / Burkert / McMaster order list (counterpart to the Arduino-store list)
- [ ] Write `CALIBRATION.md` — joystick deadband, flow-valve 0–10 V → GPM curve, pressure-sensor zero, GPS antenna offset
- [ ] Write `FIELD_SERVICE.md` — diagnostic flowcharts, fuse map, common failure modes, spare-parts kit contents
- [ ] Write `OPERATIONS_MANUAL.md` — operator-facing (not engineer-facing): power-on, pairing, take-control, E-stop, charging the handheld

### Hardware-in-the-loop bench

- [ ] Add HIL bench rig to `HARDWARE_BOM.md` Dev Gear: 8× 12 V LEDs in place of valve coils, 8× 1 kΩ trimpots in place of pressure transducers, 2× DMM on the 0–10 V Burkert outputs, 12 V bench supply with current meter
- [ ] Document HIL bring-up procedure as part of Phase 1

### Radio vendor lock-in mitigation

- [ ] Abstract the radio HAL in `firmware/common/radio.h` so SX1276 (Murata SiP) and SX1262 (RFM modules) can be swapped firmware-only
- [ ] Keep an RFM95W + bare STM32 reference design sketch in `RESEARCH-CONTROLLER/` as Murata-EOL insurance

---

## Stretch goals (Phase 10+)

- [ ] Add MIPI camera on tractor (Portenta X8 only; needs to swap H7 for X8 on tractor side)
- [ ] WiFi video streaming when tractor + base are within WiFi range (see [VIDEO_OPTIONS.md](VIDEO_OPTIONS.md))
- [ ] LoRa thumbnail JPEGs (~5 KB every 2 seconds) when WiFi out of range
- [ ] **Image processing & transmission for the LoRa fallback link** — see [RESEARCH-CONTROLLER/VIDEO_COMPRESSION/README.md](RESEARCH-CONTROLLER/VIDEO_COMPRESSION/README.md) for full analysis. Build in this order:
  - [ ] **Phase A — SSDV slideshow (fallback floor):** ffmpeg/libjpeg on tractor X8 → 160×120 JPEG every 5–10 s, SSDV-chunked with FEC into ~250 B LoRa packets, reassembler + thumbnail tile in base-station web UI. Target: 2–5 kbps, 5–30 s latency. Days of work; ship first.
  - [ ] **Phase B — Situational overlay (don't compress video, compress the situation):** YOLO-nano + lane/edge + bucket-pose detection on tractor X8 (i.MX 8M Mini, NEON only — no NPU), send bounding boxes + classes + free-space mask + bucket angle (~50–500 B/frame at 5 fps = 2–20 kbps), base-station X8 renders synthetic top-down/first-person view from the structured data + tractor CAD. Annotate UI as "synthesized".
  - [ ] **Phase C — SVT-AV1 + ROI baseline:** 256×192 / 5 fps, GOP 150, CRF ~50, ROI map weighting lower-center (bucket) + top-center (horizon), film-grain table, dav1d on base. Reuse comma.ai grid-search CSV for tuning. Target: 8–15 kbps. Comparison baseline for Phase D.
  - [ ] **Phase D — Keyframe + neural temporal inflate:** real keyframe (256×192 JPEG/AVIF, ~3–5 kB) every 5–10 s + tiny encoder net producing ~64–128 B latent per frame at 5 fps, base-station decoder warps keyframe using latent + CAN ego-motion (already on LoRa control channel — free side signal). Adapt comma.ai `neural_inflate` (PR #49) or `mask2mask` (PR #53). Distill to ≤50 MFLOPs/frame to fit i.MX 8M Mini NEON budget. Target: 6–10 kbps, 200–600 ms latency.
  - [ ] **Dataset capture:** record ≥10 h of tractor footage at 256×192 / 5 fps with synchronized CAN ego-motion (yard, field, bucket loading, mud, dust, dawn/dusk, rain) for Phase D fine-tuning. Use the MIPI camera bullet above.
  - [ ] **Safety annotations:** any phase that synthesizes/hallucinates pixels (B, D, future mask2mask) must overlay a "SYNTHESIZED" badge in the base-station UI; tractor X8 keeps full local recording for incident review independent of what crosses LoRa.
  - [ ] **Bandwidth arbitration:** image stream MUST yield to control + telemetry packets — codec drops to next-lower phase (D → C → A) when LoRa link budget tightens; never starves control loop.
  - [ ] **Phase E — Multi-camera arbitration on the tractor X8:** support front + rear + implement cameras simultaneously (single USB root hub); only the *selected* camera produces LoRa thumbnails. Implement `CMD_CAMERA_SELECT` (opcode 0x03 in [LORA_PROTOCOL.md](LORA_PROTOCOL.md#command-frame-opcodes)); auto-flip to rear camera when reverse stick is held >50% for >1 s (decision made on tractor X8, not base, to avoid round-trip latency); echo active camera back on telemetry topic 0x22. Add the second camera (Kurokesu C2 or C1 PRO board + 3.6 mm M12) on the rear ROPS. Mount cabin cam in the cab through windshield, or add Wiegmann WA-series NEMA 4X enclosure for external mounts (see HARDWARE_BOM.md camera-path notes).
  - [ ] **Phase F — Crop-health onboard analysis (the killer feature):** RGB-only ExG / canopy-cover proxy on the *existing* front camera (zero hardware adder, ships with v25 first light); 30 B/min summary on topic 0x24. Phase F.1: add MAPIR Survey3W NDVI/OCN or dual NoIR for true NDVI; X8 NEON computes per-row NDVI + percent-canopy-cover, geotagged from `topic 0x01` GPS + IMU heading; raw frames cached to microSD for WiFi-when-parked retrieval. Base-station `/map` view overlays heatmap. See [VIDEO_OPTIONS.md § Crop-health analysis](VIDEO_OPTIONS.md#crop-health-analysis).
- [ ] Autonomy: GPS waypoint following on the M7 core
- [ ] ROS 2 bridge (port from [RESEARCH-CONTROLLER/ros2_bridge/](RESEARCH-CONTROLLER/ros2_bridge/))
- [ ] DroidPad mobile-app integration as fourth control source (port from [RESEARCH-CONTROLLER/DROIDPAD_INTEGRATION.md](RESEARCH-CONTROLLER/DROIDPAD_INTEGRATION.md))
- [ ] Multi-tractor base station: single base controls a fleet, each tractor has unique source ID

---

## Risk register

| Risk | Likelihood | Impact | Mitigation |
|---|---|---|---|
| Custom firmware control-path bug causes runaway implement | Medium | **Critical** | Hardware E-stop independent of MCU; 200 ms M4 watchdog; bench test before every field session |
| FCC EIRP exceeded with high-gain mast antenna | Low | High (regulatory) | Software EIRP cap; spectrum analyzer verification before deployment |
| LoRa SiP firmware bug in Murata module | Low | Medium | Murata SiP is mature (in production since 2017); fall back to dedicated SX1276 module if discovered |
| Portenta product line discontinuation | Low | High | Use [RESEARCH-CONTROLLER/](RESEARCH-CONTROLLER/) SparkFun stack as alternative path |
| Cellular Cat-M1 not available at tractor work site | Medium | Low | Cellular is backup-only; LoRa is primary; degraded mode is well-tested |
| Mast lightning strike | Low | High | Lightning arrestor + dedicated ground rod; insurance |
| Operator confusion over source priority | High | Medium | Clear UI banner; physical TAKE CONTROL button is unambiguous; operator training |
| Murata CMWX1ZZABZ EOL / single-source | Low | High | Abstract radio HAL; keep RFM95W reference design in RESEARCH-CONTROLLER/ |
| Replay attack after tractor power cycle | Low | High | Persistent AES-GCM nonce counter in flash; session re-key on pairing |

---

## See also

- [ARCHITECTURE.md](ARCHITECTURE.md) — system design
- [HARDWARE_BOM.md](HARDWARE_BOM.md) — what to buy
- [LORA_PROTOCOL.md](LORA_PROTOCOL.md) — air-interface spec
- [TRACTOR_NODE.md](TRACTOR_NODE.md) · [BASE_STATION.md](BASE_STATION.md) · [HANDHELD_REMOTE.md](HANDHELD_REMOTE.md) — per-tier build guides
- [RESEARCH-CONTROLLER/WIRELESS_OPTIONS.md](RESEARCH-CONTROLLER/WIRELESS_OPTIONS.md) *(archived)* — historical comparison of wireless technologies considered before LoRa was selected
- [VIDEO_OPTIONS.md](VIDEO_OPTIONS.md) — video streaming options
- [RESEARCH-CONTROLLER/](RESEARCH-CONTROLLER/) — earlier prototypes and research docs
- [LifeTrac-v25/TODO.md](../TODO.md) — top-level v25 TODO list

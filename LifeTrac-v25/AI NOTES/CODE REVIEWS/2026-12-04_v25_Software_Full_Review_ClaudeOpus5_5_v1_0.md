# LifeTrac v25 Software: Full Code Review

**Reviewer:** Claude Opus 5.5 (Claude Code)
**Date:** 2026-12-04
**Commit reviewed:** `c5ffad4` (main after PR #170)
**Scope:** the v25 control software under [DESIGN-CONTROLLER/](../../DESIGN-CONTROLLER/):

- the tractor firmware: Portenta H747 M7 and M4, and the Opta Modbus slave
- the MKR handheld
- the shared `lora_proto` library
- the Murata L072 radio firmware
- the base station: `lora_bridge`, `web_ui` and the image pipeline
- the X8 services and the tools
- the CI that builds and tests them

That is 646 source files and about 160,000 lines: 91,500 Python, 41,800 C/C++/Arduino, 24,300 shell and PowerShell, and 2,800 JavaScript. It doesn't count `RESEARCH-CONTROLLER/`, `bench-evidence/` or build output.

**Previous software reviews:** [2026-04-26 pipeline review](2026-04-26_v25_controller_pipeline_example_code_review.md) (Copilot), re-checked in section 2. The 2026-07-23 LoRa optimisation reviews covered the image pipeline and are not re-checked here.

### Status

The pull request that adds this document changes no code, so every finding below is open. Each finding has a suggested fix. Findings marked **bench check** depend on hardware behaviour that the code alone can't settle. None of those checks needs a radio transmission, as long as the M7 runs a build that can't transmit (Appendix D).

---

## 0. How this review was done

- **Read the safety and radio path line by line:**
  - `tractor_h7.ino`, `tractor_h7_m4.ino`, `tractor_opta.ino` and `handheld_mkr.ino`
  - `lora_proto`, in C and in Python
  - `lora_bridge.py` and `nonce_store.py`
  - the control parts of `web_ui.py` and `app.js`

  The image pipeline, the X8 services, the L072 firmware and the tools were read for structure, interfaces and hot paths, with deeper reads where something looked wrong. The bench and probe scripts were sampled, not read in full.
- **Ran everything that runs off-target:**
  - the Python test suite
  - the H7-4 host SIL of `tractor_h7.ino`, rebuilt with AddressSanitizer and UndefinedBehaviorSanitizer
  - a cross-syntax check of the L072 firmware with clang and extra warnings
  - `ruff`, pyflakes rules only
- **Proved the headline bugs instead of inferring them:**
  - B1: reproduced under ASan
  - B8: probed `NonceStore` directly
  - B10: computed airtime with the Semtech formula
  - the Python speed-ups: timed with `timeit`
- **Checked library behaviour at the source instead of assuming it** (Appendix C):
  - paho-mqtt 2.1.0: callback exceptions
  - ArduinoModbus: the default timeout
  - Arduino_Opta_Blueprint: units and channel set-up
- **Re-checked all 13 findings of the April review** against the current code (section 2).
- **Did no RF transmission and no on-air testing.**

### 0.1 Results

| Check | Result |
|---|---|
| Python tests (`base_station/tests`, 125 files) | 2,112 passed, 4 skipped |
| H7-4 SIL ([`methodg_sil/run.sh`](../../DESIGN-CONTROLLER/firmware/tractor_h7/bench/methodg_sil/run.sh)) built with `-fsanitize=address,undefined` | All scenarios pass with no sanitizer report. The build gives two warnings that matter: `LIFETRAC_M4_WATCHDOG_MS redefined` (C2), and `comparison is always false` in `apply_stick_curve` (C7) |
| The same SIL, plus one 250-byte radio packet | **`stack-buffer-overflow`, WRITE of size 222** into `pt[160]` in `process_air_frame` (B1, Appendix B) |
| L072 firmware, clang `-Wall -Wextra` cross-check | Clean. COBS decoding is bounds-checked and the host frame queue is IRQ-safe |
| `ruff check --select F` over `base_station/`, `firmware/tractor_x8/` and `tools/` | 109 findings, and no Python lint runs in CI (C6): <ul><li>73 unused imports</li><li>23 unused variables</li><li>11 f-strings without placeholders</li><li>1 redefinition in a test</li><li>1 undefined name inside a string annotation (harmless)</li></ul> |

---

## 1. Executive summary

The control software is much stronger than at the April review. Every Critical and High finding from April is fixed or mostly fixed (section 2). The safety design is careful:

- three independent watchdogs (M4, Opta, and the M7's Modbus strike count)
- a seqlock on the M7-to-M4 shared memory
- a magic-constant E-stop flag that RAM noise can't fake
- change-detected Modbus side effects on the Opta
- a CRC check before every frame is used
- fail-closed key checks on every node
- `HttpOnly` + `SameSite=Strict` web sessions with login lockout

The L072 firmware is clean. The SIL and the 2,112 Python tests are a real asset.

But the review found two Critical bugs, and the High ones cluster on the safety and control path:

1. **Anyone in radio range can corrupt the tractor's stack without the key (B1).** A decoded packet longer than 188 bytes overflows a 160-byte buffer before the AES-GCM tag is checked, and the handheld has the same bug. The fix is a one-line length check.
2. **The handheld E-stop is a single unacknowledged packet (B2).** If it's lost, the tractor keeps obeying the handheld's sticks. The handheld also sets an "E-stop armed" flag in every frame while the button is down, but the tractor never reads it.
3. **The base station can never drive the tractor (B3).** The tractor only accepts a source that sends heartbeats, and the base never sends one. No test covers base-to-tractor control.
4. **The Opta's flow outputs and analog inputs don't work as written (B4).** The library takes volts, not millivolts, and the channels are never configured. Configuring the channels without also fixing the units would make every non-zero flow command full flow.
5. **One slow Modbus reply can stop the tractor until the Opta is power-cycled (B5).** The Modbus client waits up to 1 s for a reply, but the Opta and M4 watchdogs trip at 200 ms, and the Opta's trip can't be cleared.
6. **The M4 safety watchdog is probably never started (B6, bench check).** No code boots the M4 core.
7. **The crypto layer has gaps that the docs say are closed (B7, B8).**
   - Nonces repeat after every reboot.
   - Replay protection fails for base frames after about 25 s.
   - A handheld restart can lock the handheld out for up to about 24 minutes.
8. **One exception kills the bridge's command thread (B9).** After that, web E-stops silently go nowhere, and a startup race makes this likely.
9. **The handheld needs 87 ms of airtime per 50 ms tick (B10).** It runs at about 11.5 Hz and has almost no time to listen.

Most of these are small code changes. Section 6 orders them, and its step 0 lists the five that should land before any powered hydraulic test.

On clean-up and speed:

- **70 of the 75 settings in the generated build config are never read by any firmware (C2).** SETTINGS_REFERENCE.md still marks several of them "live", including the M4 watchdog time and the ramp times.
- **Production daemons import bench probe scripts (C3).**
- **Logs and object files are committed (C5).**
- **The Python hot paths have easy drop-in wins (P1-P3).** CRC is 228× faster, KISS decoding 35× and AES-GCM set-up 4-5×.
- **The biggest speed win is on the air.** Dropping the separate per-tick heartbeat halves the handheld's airtime (P5).

---

## 2. Status of the 2026-04-26 findings

| # | April finding | Status | Evidence (current code) |
|---|---|---|---|
| 1 | ControlFrame documented as 16 B but packed as 15 B | **Fixed.** A `reserved` byte makes it 16 B in C and Python. One stale airtime row remains (C4) | [lora_proto.h:128-138](../../DESIGN-CONTROLLER/firmware/common/lora_proto/lora_proto.h#L128-L138) |
| 2 | Handheld nonce sequence one ahead of the header | **Fixed.** Each frame reserves its sequence number once and passes it to `send_frame()` | [handheld_mkr.ino:327](../../DESIGN-CONTROLLER/firmware/handheld_mkr/handheld_mkr.ino#L327), [:504-510](../../DESIGN-CONTROLLER/firmware/handheld_mkr/handheld_mkr.ino#L504-L510) |
| 3 | M7 never writes the M4's alive tick | **Fixed on the M7 side.** `loop()` stamps the seqlock every pass. But nothing starts the M4 (B6) | [tractor_h7.ino:2084-2087](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L2084-L2087) |
| 4 | Opta watchdog refreshed by the error-clear scan | **Fixed.** Side effects now run only when a register value changes. The watchdog has new problems (B5) | [tractor_opta.ino:315-339](../../DESIGN-CONTROLLER/firmware/tractor_opta/tractor_opta.ino#L315-L339) |
| 5 | Modbus register map out of sync | **Fixed.** The M7 and the Opta share one map: slave `0x01`, holding `0x0000-0x0006` with the watchdog at `0x0004`, input registers from `0x0100` | [tractor_opta.ino:37-50](../../DESIGN-CONTROLLER/firmware/tractor_opta/tractor_opta.ino#L37-L50) |
| 6 | Stale control frames applied | **Fixed.** A source must have both a fresh heartbeat and a fresh control frame, and the CRC is checked before the frame is stored | [tractor_h7.ino:614-630](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L614-L630), [:1166-1180](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L1166-L1180) |
| 7 | E-stop not wired through the tractor | **Fixed for latching:** `CMD_ESTOP` latches the M7 and sets `REG_ARM_ESTOP` on the Opta. Delivery is single-shot (B2), and clearing isn't implemented (B11) | [tractor_h7.ino:1206-1214](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L1206-L1214) |
| 8 | Safety-off doesn't zero all outputs | **Fixed in code.** `all_coils_off()` covers the 8 valve coils, the 3 aux relays and both flow outputs. But the flow-output writes don't work (B4) | [tractor_opta.ino:154-169](../../DESIGN-CONTROLLER/firmware/tractor_opta/tractor_opta.ino#L154-L169) |
| 9 | Telemetry nonce deterministic | **Partly fixed.** Time and 5 "random" bytes were added, but the random source repeats after every boot (B7). TODO H7-13 is open | [tractor_h7.ino:1318-1358](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L1318-L1358) |
| 10 | Base and bridge don't validate input | **Fixed.** pydantic bounds on every axis, and the bridge checks length and CRC | [web_ui.py:62-65](../../DESIGN-CONTROLLER/base_station/web_ui.py#L62-L65), [lora_bridge.py:467-477](../../DESIGN-CONTROLLER/base_station/lora_bridge.py#L467-L477) |
| 11 | Gamepad START spams E-stop | **Fixed** (edge-detected) | [app.js:844](../../DESIGN-CONTROLLER/base_station/web/app.js#L844) |
| 12 | All-zero keys and stub crypto near hardware | **Fixed.** `crypto_stub.c` is an `#error` unless explicitly allowed, and every node refuses an all-zero key. One display bug remains (B18) | [crypto_stub.c:28-34](../../DESIGN-CONTROLLER/firmware/common/lora_proto/crypto_stub.c#L28-L34), [handheld_mkr.ino:414-430](../../DESIGN-CONTROLLER/firmware/handheld_mkr/handheld_mkr.ino#L414-L430) |
| 13 | No debounce or deadband on the handheld | **Fixed:** a 16-count deadband with range stretch, and a 15 ms debounce | [handheld_mkr.ino:111-128](../../DESIGN-CONTROLLER/firmware/handheld_mkr/handheld_mkr.ino#L111-L128) |

---

## 3. Correctness bugs (new in this review)

Severity key:

- **Critical:** the machine can keep moving when it should stop, or someone without the key can corrupt the controller.
- **High:** a safety, security or core control function fails under realistic conditions, or works differently from what the docs promise.
- **Medium:** wrong but contained, needs an unusual trigger, or fails safe.
- **Low:** minor.

### B1. A radio packet longer than 188 bytes overflows the stack before authentication — **Critical**

```cpp
// tractor_h7.ino:1134-1139
static void process_air_frame(uint8_t* onair, size_t len, int16_t rssi_dbm, int16_t snr_db_x10) {
    if (len < 12 + 16) return;             // nonce + tag minimum
    uint8_t nonce[12];
    memcpy(nonce, onair, 12);
    uint8_t pt[160];
    if (!lp_decrypt(kFleetKey, nonce, onair + 12, len - 12, pt)) return;
```

There is a minimum-length check but no maximum:

- The KISS decoder that feeds this function holds up to 256 bytes ([lora_proto.h:211](../../DESIGN-CONTROLLER/firmware/common/lora_proto/lora_proto.h#L211)), and a LoRa packet can be 255 bytes. So the plaintext length, `len - 12 - 16`, can reach about 227 bytes.
- All three crypto back ends write the plaintext before they check the tag:
  - mbedtls `mbedtls_gcm_auth_decrypt()` decrypts, then compares the tag, then zeroes the output ([lp_crypto_real.cpp:41](../../DESIGN-CONTROLLER/firmware/common/lora_proto/lp_crypto_real.cpp#L41)).
  - rweather calls `gcm.decrypt()` and then `checkTag()` ([lp_crypto_real.cpp:91-92](../../DESIGN-CONTROLLER/firmware/common/lora_proto/lp_crypto_real.cpp#L91-L92)).
  - The stub copies the bytes.
- So anyone on the channel, without the key, can write up to 67 bytes past `pt` on the M7's stack. At the least that crashes the M7, which then trips the Opta watchdog (B5). At worst it overwrites the return address.

Reproduced with the repo's own SIL harness under ASan: one 250-byte packet gives `stack-buffer-overflow … WRITE of size 222` (Appendix B). [handheld_mkr.ino:252-257](../../DESIGN-CONTROLLER/firmware/handheld_mkr/handheld_mkr.ino#L252-L257) has identical code.

This applies on both transports. On a Method G tractor, the stock L072 drops packets that lack its 8-byte hop header ([sx1276_rx.c:215-235](../../DESIGN-CONTROLLER/firmware/murata_l072/radio/sx1276_rx.c#L215-L235)). But that header is only parsed (a schema byte and a length), not authenticated ([lora_pkt_hdr.c:20-40](../../DESIGN-CONTROLLER/firmware/murata_l072/radio/lora_pkt_hdr.c#L20-L40)), so a crafted packet still delivers up to 247 bytes.

**Fix:**
1. Add the check in both sketches:
   ```cpp
   if (len < 12 + 16 || len - 12 - 16 > sizeof(pt)) return;
   ```
2. Better, give `lp_decrypt()` an output-capacity argument, so the check can't be left out again.
3. Add the 250-byte packet to the SIL as a regression test, and build the SIL with sanitizers in CI (C8).

### B2. The handheld's E-stop is one unacknowledged packet, and nothing backs it up — **Critical**

- **One packet, no retry.** `send_estop()` runs once, on the button's falling edge ([handheld_mkr.ino:480-483](../../DESIGN-CONTROLLER/firmware/handheld_mkr/handheld_mkr.ino#L480-L483), [:325-330](../../DESIGN-CONTROLLER/firmware/handheld_mkr/handheld_mkr.ino#L325-L330)). LoRa gives no delivery guarantee, and there is no retry and no acknowledgement.
- **The backup flag is ignored.** While the button is held, every control and heartbeat frame carries `FLAG_ESTOP_ARMED` ([handheld_mkr.ino:500](../../DESIGN-CONTROLLER/firmware/handheld_mkr/handheld_mkr.ino#L500)). That would make a good redundant channel, but `tractor_h7.ino` never reads it; the flag is only defined, in [lora_proto.h:107](../../DESIGN-CONTROLLER/firmware/common/lora_proto/lora_proto.h#L107).
- **The sticks stay live.** The handheld keeps sending live stick values with the E-stop pressed ([handheld_mkr.ino:502-506](../../DESIGN-CONTROLLER/firmware/handheld_mkr/handheld_mkr.ino#L502-L506)).

So if the one `CMD_ESTOP` packet is lost to a collision or a fade, the tractor keeps obeying the sticks of an operator who has hit the E-stop. B10 makes collisions more likely, because the handheld fills the channel.

Which builds this affects: everything above applies to a tractor running the RadioLib (SPI) radio path. A Method G tractor can't hear the handheld at all today, because the stock L072 drops the handheld's packets, which lack the 8-byte hop header (TODO H7-4c, [TODO.md](../../DESIGN-CONTROLLER/TODO.md) lines 4637-4646). So these fixes are needed as well as H7-4c, not instead of it, and they don't by themselves make the handheld work with a Method G tractor.

The base E-stop has the same single-shot shape: one HTTP call, one MQTT message, one radio frame ([lora_bridge.py:487-493](../../DESIGN-CONTROLLER/base_station/lora_bridge.py#L487-L493)). It also depends on B9.

**Fix (three small changes):**
1. **Tractor:** treat `FLAG_ESTOP_ARMED` in any authenticated control or heartbeat frame exactly like `CMD_ESTOP`.
2. **Handheld:** send neutral sticks while the E-stop is down. Repeat `CMD_ESTOP`, for example 5 times 100 ms apart, then once a second while the button is held.
3. **Bridge and UI:** repeat a base E-stop a few times. Report the tractor's latched state in telemetry, so the UI can show the E-stop arrived. A comment in [app.js:488](../../DESIGN-CONTROLLER/base_station/web/app.js#L488) already notes that the button can't confirm delivery.

### B3. The base station can never take control, because it sends no heartbeats — **High**

- **The tractor needs a heartbeat.** `pick_active_source()` only accepts a source whose heartbeat and control frame are both fresh ([tractor_h7.ino:614-630](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L614-L630)), and the heartbeat must be under 500 ms old ([:541](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L541)).
- **Only heartbeat frames count.** `last_heartbeat_ms` is updated only by `FT_HEARTBEAT` frames ([:1181-1198](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L1181-L1198)), not by control frames ([:1166-1180](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L1166-L1180)).
- **The base never sends one.** `pack_heartbeat()` exists in [lora_proto.py:274](../../DESIGN-CONTROLLER/base_station/lora_proto.py#L274), but nothing outside the tests calls it. `lora_bridge.py` only receives heartbeats ([:347](../../DESIGN-CONTROLLER/base_station/lora_bridge.py#L347)).

So the tractor decrypts and stores base control frames but never applies them: the web UI can't drive. The SIL only drives the handheld path ([tractor_methodg_sil.cpp:164-165](../../DESIGN-CONTROLLER/firmware/tractor_h7/bench/methodg_sil/tractor_methodg_sil.cpp#L164-L165)), so no test notices.

**Fix:**
1. Do one of these:
   - have the bridge send a base heartbeat at the rate the tractor expects, or
   - let a valid control frame count as a heartbeat on the tractor (this also helps B10).
2. Add a base-to-tractor scenario to the SIL.

### B4. The Opta's analog I/O uses the wrong units and unconfigured channels — **High**

```cpp
// tractor_opta.ino:138-152
ae.pinVoltage(ch, value_0_10000, true /* update now */);   // comment: "Library takes mV directly."
...
return (uint16_t)ae.pinCurrent(ch);                          // comment: "Return raw 16-bit ADC code"
```

The Arduino_Opta_Blueprint library ([`AnalogExpansion.h`](https://github.com/arduino-libraries/Arduino_Opta_Blueprint/blob/main/src/AnalogExpansion.h)) defines these calls differently:

- `void pinVoltage(uint8_t ch, float voltage, bool update)` sets the output in **volts (0-11 V)**, and only "if ch is configured as voltage DAC".
- `float pinCurrent(uint8_t ch, bool update)` returns **milliamps**, or `0.0` when the channel isn't configured for it.

`tractor_opta.ino` never calls any `beginChannelAs…()` function. So as written:

- **The flow outputs probably stay at 0 V.** There is no hydraulic flow.
- **All six analog telemetry registers read 0.**
- **The obvious fix is a trap.** Configuring the channels without fixing the units would turn every non-zero flow command into full flow: for example, 5,000 ("half") becomes a request for 5,000 V, which clamps to the maximum.
- **The channels clash.** The A0602 has eight programmable channels. The code drives flow on channels 0 and 1 ([tractor_opta.ino:167-168](../../DESIGN-CONTROLLER/firmware/tractor_opta/tractor_opta.ino#L167-L168), [:224-228](../../DESIGN-CONTROLLER/firmware/tractor_opta/tractor_opta.ino#L224-L228)), but it also reads channels 0-5 as inputs ([:349-351](../../DESIGN-CONTROLLER/firmware/tractor_opta/tractor_opta.ino#L349-L351)). So channels 0 and 1 are used both ways.

**Fix:**
1. **Configure the channels in `setup()`, on channels that don't overlap.** Set the two outputs up with `beginChannelAsVoltageDac()`, and the inputs with `beginChannelAsVoltageAdc()` (or the current variants).
2. **Write volts:** `pinVoltage(ch, mv / 1000.0f)`.
3. **Read volts:** `pinVoltage(ch) * 1000`, or `pinCurrent()` for 4-20 mA sensors.
4. **Add an independent fall-back.** Call `setTimeoutForDefaultValues()` and `setDefaultPinVoltage(ch, 0.0f)`, so the expansion drops the flow outputs to 0 V by itself if the Opta stops talking to it. Without these, the outputs hold their last value (B14).
5. **Bench check:** confirm the channel-to-terminal mapping and the 0-10 V scaling with a meter. No hydraulics are needed.

### B5. One slow Modbus reply can stop the tractor until the Opta is power-cycled — **High**

`ModbusRTUClient.begin(115200)` ([tractor_h7.ino:2033](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L2033)) is never followed by `setTimeout()`; nothing in `firmware/` calls it. ArduinoModbus therefore waits up to its default 1,000 ms for each reply. A single corrupted or missed frame on the RS-485 bus stalls `loop()` for up to a second, and during that time:

- **The Opta trips and stays tripped.** It sees no watchdog change for more than 200 ms ([tractor_opta.ino:195-200](../../DESIGN-CONTROLLER/firmware/tractor_opta/tractor_opta.ino#L195-L200)) and enters `SAFETY_WATCHDOG_TRIPPED`. Its write handler then ignores every register except the watchdog counter, and nothing clears that state ([:210-218](../../DESIGN-CONTROLLER/firmware/tractor_opta/tractor_opta.ino#L210-L218)). It needs a power cycle.
- **The M4 latches too, if it's running (B6).** It sees `loop_counter` stop for more than 200 ms and latches until reset.
- **The radio and the X8 link aren't serviced.**
- **The M7's own protection is far slower.** It latches after 10 consecutive failures ([tractor_h7.ino:1120](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L1120)), which at 1 s each takes more than 10 s.

The 1 Hz telemetry read (`requestFrom()`, [:1634](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L1634)) has the same exposure. So one bit error near the engine or the valve coils becomes a full latch-out that needs both boards power-cycled.

**Fix:**
1. **Set a timeout just above the measured round trip.** A 7-register write is 23 bytes out and 8 back: about 2.7 ms on the wire at 115200 baud, plus the Opta's loop time. So 30-50 ms is a reasonable start: call `ModbusRTUClient.setTimeout(…)`.
2. **Decide whether a single Opta watchdog trip should be recoverable** (B11).
3. **Bench check:** measure the round trip on the bench bus, with an M7 build that can't transmit (Appendix D).

### B6. The M4 safety watchdog is never started — **High**, bench check

On the Portenta H7 the M4 core stays off until the M7 calls `bootM4()`, usually through `RPC.begin()`. Nothing in `firmware/` calls either. The only RPC reference is `SerialRPC`, used for debug output on X8 builds ([tractor_h7.ino:91-93](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L91-L93)).

So on an H7 build, `tractor_h7_m4.ino` never runs and nothing drives PG_3 (`PIN_SAFETY_ALIVE`). Depending on the PSR wiring, one of two things follows:

- the PSR never energises, so nothing moves, or
- the second watchdog that [SAFETY_CASE.md](../../DESIGN-CONTROLLER/SAFETY_CASE.md) (item 2) relies on silently isn't there.

**Bench check (no RF):** don't use the production M7 sketch for this: it queues telemetry and source-active frames for the radio every second. Flash the M4 sketch with an M7 bench build that can't transmit but still stamps the shared watchdog fields and calls `bootM4()`. Then watch the M4's heartbeat LED (`LEDB` blinks at 5 Hz when the M4 runs) and measure PG_3 with a meter.

**Fix:**
1. Call `bootM4()` early in the M7's `setup()`.
2. Have the M7 refuse to arm motion until the M4 publishes a heartbeat back, using a new field in `SharedM7M4`.

The M4's first check also compares two different clocks:

```cpp
// tractor_h7_m4.ino:123
if (now >= snap_alive && (now - snap_alive) > LIFETRAC_M4_WATCHDOG_MS) {
```

`now` is the M4's `millis()` and `snap_alive` is the M7's. Each core's counter starts at its own boot, and the M4 boots after the M7. So `now >= snap_alive` is normally false, and this check never fires.

The loop-counter check that follows it ([:127-134](../../DESIGN-CONTROLLER/firmware/tractor_h7_m4/tractor_h7_m4.ino#L127-L134)) is the real liveness test. Delete check 1, or base it on a hardware timer both cores read.

### B7. AES-GCM nonces repeat after every reboot — **High**

The nonce is `source | seq | seconds since boot | 5 random bytes` ([tractor_h7.ino:1350-1358](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L1350-L1358), [handheld_mkr.ino:150-158](../../DESIGN-CONTROLLER/firmware/handheld_mkr/handheld_mkr.ino#L150-L158)). After a reboot, the sequence and the seconds both restart at 0. Only the random bytes keep nonces unique, and they aren't random:

- **Handheld and non-X8 tractor builds:** the bytes come from Arduino `random()`. Nothing calls `randomSeed()`, so the sequence is the same after every boot.
- **X8 builds:** the bytes come from an xorshift PRNG. It is seeded once, from the chip UID XORed with `millis()` and `micros()` at first use ([tractor_h7.ino:1318-1334](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L1318-L1334)). The UID never changes and boot timing barely does.

So the first frames after every power cycle reuse the same key-and-nonce pairs as the boot before. With GCM, that leaks the XOR of the two plaintexts and lets an attacker recover the authentication key and forge frames.

The base station is fine: it uses `os.urandom()` ([lora_proto.py:295-302](../../DESIGN-CONTROLLER/base_station/lora_proto.py#L295-L302)). TODO H7-13 ("use the hardware RNG") covers the tractor but not the handheld.

`nonce_store.py`'s docstring says "the mirrored M7 firmware keeps an equivalent counter in flash" ([nonce_store.py:17-18](../../DESIGN-CONTROLLER/base_station/nonce_store.py#L17-L18)). No such counter exists.

**Fix:**
1. **Build the nonce from counters that never repeat under one key.** A boot counter alone isn't enough: the header's sequence number is only 16 bits and wraps within one boot. If the boot counter replaced the seconds field, a weak random tail could then repeat the whole nonce. Use instead:
   - an epoch: a boot counter, kept in flash or EEPROM on each node and incremented once per boot
   - a packet counter that doesn't wrap within the epoch, for example 32 bits, with the header's 16-bit sequence number as its low half
   - a new epoch, persisted, before the packet counter would roll over.

   Uniqueness then no longer depends on the random bytes at all. `lora_proto.py` already has a nonce layout of this kind, with a boot counter and a 32-bit sequence (`encrypt_frame_gcm64_implicit`, [:367](../../DESIGN-CONTROLLER/base_station/lora_proto.py#L367), DECISIONS.md D13), which could be the model.
2. **Do H7-13** for the tractor's random bytes, as defence in depth.
3. **On the handheld,** take the random bytes from the SX1276 (RadioLib's `randomByte()` samples wideband RSSI).

### B8. Replay protection fails in two different ways — **High**

Each receiver keeps a 64-frame window per source, keyed on the 16-bit sequence number, with signed 16-bit wrap ([lora_proto.c:272-306](../../DESIGN-CONTROLLER/firmware/common/lora_proto/lora_proto.c#L272-L306)). Two things defeat it.

**(a) The base advances its sequence number by 64 per frame.**

- `NonceStore.reserve()` returns `entry.seq + gap` on every call ([nonce_store.py:60-81](../../DESIGN-CONTROLLER/base_station/nonce_store.py#L60-L81)). Its docstring says the gap is meant to be added once, on restart ([:10-12](../../DESIGN-CONTROLLER/base_station/nonce_store.py#L10-L12)).
- A direct probe returns 0, 64, 128, 192 and so on, so the base uses only 1,024 sequence numbers before they repeat.
- With signed 16-bit wrap, a frame counts as "newer" whenever it is less than half a cycle ahead. So any captured base frame is accepted again once more than 512 newer base frames have been sent: about 26 s at 20 Hz. That includes control frames and commands.
- Each base frame is also exactly 64 ahead of the last, so it resets the receiver's bitmap every time.
- The stride only makes this 64 times sooner. Even with a stride of 1, the signed 16-bit comparison accepts a captured frame again once the sender is 32,769 frames further on: about 27 minutes at 20 Hz.

**(b) A handheld that restarts is locked out.**

- The handheld's sequence number restarts at 0 ([handheld_mkr.ino:58](../../DESIGN-CONTROLLER/firmware/handheld_mkr/handheld_mkr.ino#L58)).
- The tractor's window keeps the old high-water mark and never resets ([tractor_h7.ino:1159](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L1159)).
- So every new frame is "too old" until the new count passes the old one. That takes as long as the handheld had been on, counted modulo 65,536 frames: up to about 14 minutes at the nominal 40 frames/s, or 24 minutes at the real rate of about 23 frames/s (B10).
- If the old count was in the upper half of the range, the new frames count as newer at once, so there is no lockout.

So whether the handheld works after a power cycle depends on how long it had been on. Like B2, this concerns the RadioLib tractor build today, and Method G once H7-4c is fixed.

**Fix:**
1. **Now, for (a):** make `NonceStore.reserve()` return `entry.seq + 1`, and add the gap once, when the store loads. The gap must be larger than the number of frames sent in one flush interval (1 s): 64 covers 20-40 Hz, and 256 adds margin. This restores the window's full 16-bit range, but doesn't close the hole.
2. **With B7's nonce change, for both:** compare absolute counters inside an authenticated epoch, instead of the signed 16-bit difference.
   - Read the epoch and the 32-bit packet counter from the nonce, which GCM authenticates.
   - Accept a higher epoch as a fresh window, and reject a lower one.
   - Within an epoch, check the counter against an absolute high-water mark with the existing 64-frame bitmap.
   - Have senders start a new epoch before the counter would roll over.
   - Persist the last epoch seen from each source, so an old epoch can't be replayed right after the receiver reboots.

### B9. One exception in the bridge's MQTT handler silently stops every web command, including E-stop — **High**

`lora_bridge.py` starts the MQTT network thread (`loop_start()`, [lora_bridge.py:205](../../DESIGN-CONTROLLER/base_station/lora_bridge.py#L205)) partway through `__init__`. At that point several attributes don't exist yet:

- `self.tx_seq` (line 223)
- `self.lock` (224)
- `self._replay` (227)
- `self.encode_ctrl` (234)

The comment at [:188](../../DESIGN-CONTROLLER/base_station/lora_bridge.py#L188) says these "must exist before mqtt.loop_start()", but only `nonce_store` is set beforehand. Two things follow:

- **The startup seed always fails.** The call at [:211](../../DESIGN-CONTROLLER/base_station/lora_bridge.py#L211) reads `self.encode_ctrl` before it exists and raises `AttributeError`. Every start logs "safe_mode: initial publish failed", so the retained safe-mode topic is never seeded, despite the comment.
- **A startup race kills the network thread.** The bridge subscribes to `lifetrac/v25/control/encode_mode_override`, a retained topic, before `loop_start()`. If a retained value exists, the broker delivers it at once, and the handler touches `self.encode_ctrl`, or `self.lock` through `_reserve_tx_seq()`, before `__init__` has created them.

`_on_mqtt_message()` ([:467](../../DESIGN-CONTROLLER/base_station/lora_bridge.py#L467)) has no `try/except`. In paho-mqtt, an exception raised in `on_message` is re-raised out of the network loop unless `suppress_exceptions` is set. That holds in both the 1.6.1 copy the bench harness pushes to the boards and the 2.x that `requirements.txt` asks for (Appendix C). That ends the `loop_start()` thread while the bridge's radio loop carries on.

From then on, nothing from the web UI reaches the radio: no control frames, no camera commands and **no E-stop**. Apart from that one traceback, nothing is logged. (A serial write error is different: `_tx()` only queues the frame, and the TX worker catches write errors, logs them and drops that frame ([lora_bridge.py:649-667](../../DESIGN-CONTROLLER/base_station/lora_bridge.py#L649-L667)).) `web_ui.py` already guards its own handler ([web_ui.py:1197-1198](../../DESIGN-CONTROLLER/base_station/web_ui.py#L1197-L1198)).

**Fix:**
1. Move `connect()`, `subscribe()` and `loop_start()` to the end of `__init__`, or into `run()`.
2. Wrap the body of `_on_mqtt_message()` in `try/except Exception: logging.exception(...)`.
3. Seed the safe-mode topic once `encode_ctrl` exists.
4. Consider a liveness check on the MQTT thread that exits the process, so systemd restarts it.

### B10. The handheld needs 87 ms of airtime per 50 ms tick — **High**

Each 20 Hz tick sends two frames, each with a blocking `radio.transmit()` ([handheld_mkr.ino:211](../../DESIGN-CONTROLLER/firmware/handheld_mkr/handheld_mkr.ino#L211), [:502-512](../../DESIGN-CONTROLLER/firmware/handheld_mkr/handheld_mkr.ino#L502-L512)). This is the handheld's own behaviour, whichever tractor build it talks to. If H7-4c (B2) is solved by teaching the handheld the L072's hop header, each packet grows by 8 bytes, and the budget gets tighter still.

| Frame | Plaintext | On air (nonce + tag + KISS) | Airtime at SF7, BW 250 kHz, CR 4/5 |
|---|---|---|---|
| ControlFrame | 16 B | 46 B | 46.2 ms |
| HeartbeatFrame | 10 B | 40 B | 41.1 ms |
| **Per tick** | | | **87.3 ms** (the budget is 50 ms) |

These use the Semtech formula with an explicit header, CRC on and an 8-symbol preamble (Appendix A). The consequences:

- **The loop runs at about 11.5 Hz, not 20 Hz.** Each tick starts as soon as the last one ends.
- **The handheld almost never listens.** It re-arms RX after each transmit, but the next transmit starts almost at once. So `CMD_LINK_TUNE`, the base's E-stop and clear commands, and tractor telemetry have almost no window in which to arrive.
- **The SF ladder can't work with the handheld.** If the tractor changes rung and the handheld misses the tune, the tractor reverts after 500 ms, by design.
- **The handheld occupies the channel close to 100% of the time.**
- **Three heartbeat rates disagree.** The tractor's ladder thresholds assume the handheld sends heartbeats at 10 Hz, 50 per 5 s window ([tractor_h7.ino:559-560](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L559-L560)). The handheld's comment says 20 Hz. The real rate is about 11.5 Hz.

**Fix:**
1. **Send heartbeats only when no control frame goes out.** The heartbeat repeats information the control frame already carries (the flags and the heartbeat counter). Let a valid control frame refresh `last_heartbeat_ms` on the tractor, and send a separate heartbeat only when idle, at 2-5 Hz. That brings the handheld to 46 ms per tick.
2. **Consider 10 Hz control frames.** 46 ms per 50 ms tick still leaves only a thin receive window, and the 500 ms timeouts tolerate 10 Hz easily.
3. **Set the ladder thresholds to the real rate.**

### B11. Clearing an E-stop isn't implemented end to end — **Medium**

The E-stop latches in four places:

- **The M7** latches on `CMD_ESTOP` and forwards `REG_ARM_ESTOP = 1` to the Opta ([tractor_h7.ino:947-950](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L947-L950)).
- **The Opta** latches, energises the engine kill, and from then on refuses every write except the watchdog counter. It has no clear path ([tractor_opta.ino:210-218](../../DESIGN-CONTROLLER/firmware/tractor_opta/tractor_opta.ino#L210-L218), [:250-258](../../DESIGN-CONTROLLER/firmware/tractor_opta/tractor_opta.ino#L250-L258)).
- **The M4** latches until reset, by design.
- **The handheld** latches only an E-stop it *receives*. Its own button lights the E-stop LED only while pressed ([handheld_mkr.ino:480-489](../../DESIGN-CONTROLLER/firmware/handheld_mkr/handheld_mkr.ino#L480-L489)). But a `CMD_ESTOP` received over the air, for example from the base, sets `g_estop_remote_latched`, and the LED then stays on until `CMD_CLEAR_ESTOP` arrives from the base ([:286-296](../../DESIGN-CONTROLLER/firmware/handheld_mkr/handheld_mkr.ino#L286-L296)).

**Nothing sends `CMD_CLEAR_ESTOP`.** The base station has the opcode constant, but no API, MQTT topic or UI control that sends it. So after any E-stop:

- the M7 stays latched until it reboots
- the Opta stays latched until it's powered off
- after an E-stop the handheld received over the air, its LED stays on until the handheld reboots. A press of its own button needs no reboot.

**The clear handler is also weaker than the spec.** It doesn't implement the `confirmation_token` that [LORA_PROTOCOL.md](../../DESIGN-CONTROLLER/LORA_PROTOCOL.md) (line 237) specifies; it trusts `source_id == SRC_BASE`. But `source_id` isn't a separate credential: the handheld holds the same fleet key and could send "base" frames.

This fails safe, which is why it's Medium, but the recovery procedure is undefined.

**Fix:** decide whether recovery is "power-cycle the tractor" or a real clear.

- **If recovery is a power cycle:**
  - remove the clear handlers
  - say so in OPERATIONS_MANUAL.md and in the UI.
- **If it's a real clear:**
  - implement the token
  - add an Opta "clear request" register, honoured only when the E-stop loop is closed and every motion register is zero
  - give the M4 a re-arm handshake
  - keep clearing base-only by giving the base its own key or a signature.

### B12. Web control pacing wastes frames and airtime — **Medium**

- **Normal jitter halves the control rate.**
  - The browser sends a frame every 50 ms ([app.js:216-220](../../DESIGN-CONTROLLER/base_station/web/app.js#L216-L220)), and the server drops any frame that arrives less than 50 ms after the last one it accepted ([web_ui.py:1857-1858](../../DESIGN-CONTROLLER/base_station/web_ui.py#L1857-L1858)).
  - Timer and network jitter make roughly half the arrivals early, so the effective rate wanders between 10 and 20 Hz.
  - **Fix:** accept frames that are 40 ms or more apart. Better, keep the latest stick state on the server and send it on the server's own steady 20 Hz tick.
- **An idle tab keeps sending neutral frames.**
  - When the operator's controls are locked, the browser sends nothing ([app.js:218](../../DESIGN-CONTROLLER/base_station/web/app.js#L218)).
  - Every 150 ms, the server's dead-man timeout then publishes a neutral control frame and logs a WARNING ([web_ui.py:1832-1852](../../DESIGN-CONTROLLER/base_station/web_ui.py#L1832-L1852)). This goes on for as long as the tab is open and the handheld isn't the active source.
  - That's 6.7 frames a second, about 31% of the channel at SF7/BW250 with nobody driving, plus 6.7 warning lines a second.
  - **Fix:** send the neutral frame once, or a few times, when control stops, then go quiet, and log once per stop.

### B13. An open control socket outlives logout and PIN changes — **Medium**

`ws_control` checks the session cookie only once, when the socket opens ([web_ui.py:1818-1821](../../DESIGN-CONTROLLER/base_station/web_ui.py#L1818-L1821)). Logout ([:2444-2451](../../DESIGN-CONTROLLER/base_station/web_ui.py#L2444-L2451)) and a PIN change ("All other sessions are invalidated", [:2460](../../DESIGN-CONTROLLER/base_station/web_ui.py#L2460)) remove the session. But they don't close sockets already open on it, so an open control tab can keep driving.

Cross-site socket hijacking is already blocked by the `SameSite=Strict` cookie.

**Fix:** re-check `_session_valid(token)` in the receive loop, for example once a second. Close the socket with code 4401 once the session is gone.

### B14. Nothing restarts a hung H747, and the expansions hold their outputs — **Medium**

Neither the tractor's M7 nor the Opta enables the STM32H747's independent watchdog (IWDG, or `mbed::Watchdog`); only the L072 uses one. As a result:

- **A hung Opta keeps the PSR energised.** Its PSR "alive" output is a static HIGH, set at boot with the comment "assume healthy" ([tractor_opta.ino:281](../../DESIGN-CONTROLLER/firmware/tractor_opta/tractor_opta.ino#L281)).
- **The expansions hold their last outputs.** The D1608S relays and the A0602 outputs keep their state because the expansions' fall-back on timeout is off by default (`default_timeouts = 0xFFFF` in the library).
- **A hung Opta is caught only indirectly:** first the M7's Modbus strike count (B5), then the M4 (B6).
- **Relay faults are never reported.** `g_relay_fault_flags` is published as a register but never set ([:123](../../DESIGN-CONTROLLER/firmware/tractor_opta/tractor_opta.ino#L123), [:352](../../DESIGN-CONTROLLER/firmware/tractor_opta/tractor_opta.ino#L352)). `d1608s_set()` and `a0602_write_mv()` silently ignore a missing expansion.

**Fix:**
1. **Enable the IWDG on both H747s** with a timeout of about 100-250 ms, kicked from `loop()`.
2. **Set the expansions' timeout defaults to all-off** (B4).
3. **Consider a toggling "alive" signal**, with a PSR input that needs pulses, so a frozen CPU drops it.
4. **Report and refuse when an expansion is missing:** set a relay-fault bit and refuse motion.

### B15. The base's key loader corrupts about 1 in 22 binary keys — **Medium**

`_load_fleet_key()` reads the key file with `fp.read().strip()` ([lora_bridge.py:109](../../DESIGN-CONTROLLER/base_station/lora_bridge.py#L109)). For a raw 16-byte key, `strip()` removes any leading or trailing byte that is a space or one of `\t \n \v \f \r`. That happens for 4.6% of random keys (1 − (250/256)²). The shortened key is then rejected as the wrong length, and the bridge refuses to start.

**Fix:** strip only in the hex branch, where the file holds 32 hex characters. Use the bytes as they are when the file is exactly 16 bytes long.

### B16. `pair_handheld.py` makes 256-bit keys for an AES-128 link — **Medium**

The pairing tool generates and requires a 32-byte key ([pair_handheld.py:82-83](../../DESIGN-CONTROLLER/tools/pair_handheld.py#L82-L83), [:132](../../DESIGN-CONTROLLER/tools/pair_handheld.py#L132)). It also describes burning the key into a "secure element" ([:13-16](../../DESIGN-CONTROLLER/tools/pair_handheld.py#L13-L16)). The rest of the system uses a 16-byte AES-128 key:

- the firmware
- the bridge
- `tools/provision.py`
- TODO.md (line 4748), which says the pairing flow writes an AES-128 key

A key paired with this tool can't work anywhere else.

**Fix:** make the tool produce 16-byte keys through the same code as `provision.py`. Or retire it in favour of `provision.py` until the pairing flow in TODO.md is built.

### B17. The X8 services disagree on which UART is the H747 link — **Medium**, bench check

Two different devices are used for the same link:

- **`/dev/ttymxc0`:** the default in `gps_service.py` ([:243](../../DESIGN-CONTROLLER/firmware/tractor_x8/gps_service.py#L243)), `imu_service.py` ([:222](../../DESIGN-CONTROLLER/firmware/tractor_x8/imu_service.py#L222)) and `time_service.py` ([:47](../../DESIGN-CONTROLLER/firmware/tractor_x8/time_service.py#L47)). TODO.md (line 86) calls this the X8's console UART, which echoes its own writes.
- **`/dev/ttymxc1`:** used by `camera_service.py` ([:134](../../DESIGN-CONTROLLER/firmware/tractor_x8/camera_service.py#L134)).

At most one of them is right.

The camera service's back-channel reader has two more problems:

- **It never configures the tty.** It opens it with plain `open()` ([camera_service.py:1724](../../DESIGN-CONTROLLER/firmware/tractor_x8/camera_service.py#L1724)), so neither the baud rate nor raw mode is set and the line discipline's defaults apply. Those are canonical mode, echo, and CR/LF translation. Echo would send every received byte straight back to the H747.
- **It can spin at 100% CPU.** After an empty read the loop continues at once ([:1738](../../DESIGN-CONTROLLER/firmware/tractor_x8/camera_service.py#L1738)). After a hang-up, every read is empty.

**Fix:**
1. **Bench check:** identify the H747 link with `stty -F` and a loopback test. No RF is needed.
2. Make one shared environment variable the default for all four services.
3. Open the back-channel with pyserial at 921600 baud in raw mode, as the other services do.
4. Sleep, or reopen the port, after an empty read.

### B18. Smaller issues — **Low**

- **Two time comparisons fail when `millis()` wraps**, after 49.7 days of uptime:
  - `g_src[i].takectl_until_ms > now` ([tractor_h7.ino:623](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L623))
  - `now < g_takectl_release_ms` ([handheld_mkr.ino:497](../../DESIGN-CONTROLLER/firmware/handheld_mkr/handheld_mkr.ino#L497))

  Use `(int32_t)(deadline - now) > 0`, as the handheld already does for its tick ([handheld_mkr.ino:466](../../DESIGN-CONTROLLER/firmware/handheld_mkr/handheld_mkr.ino#L466)).
- **The "fleet key not provisioned" message can never appear.** The check ([handheld_mkr.ino:414-430](../../DESIGN-CONTROLLER/firmware/handheld_mkr/handheld_mkr.ino#L414-L430)) runs before the OLED is set up ([:437](../../DESIGN-CONTROLLER/firmware/handheld_mkr/handheld_mkr.ino#L437)). `g_oled_ok` is still false at that point, so the operator sees a blank screen. Set up the OLED first.

---

## 4. Clean-up and maintainability

### C1. Delete the stale M4 copy

`firmware/tractor_h7/tractor_m4.cpp` is the copy of the M4 code from before Round 17. It compiles to nothing (`#if defined(CORE_CM4) && !defined(ARDUINO_PORTENTA_X8)`), but the docs still point to it:

- SETTINGS_REFERENCE.md, line 896
- LORA_PROTOCOL.md, line 549
- TRACTOR_NODE.md, line 239
- TODO.md, line 4314

Delete it, and point those references at `firmware/tractor_h7_m4/tractor_h7_m4.ino`.

### C2. Most generated build-config settings are never read

[lifetrac_build_config.h](../../DESIGN-CONTROLLER/firmware/common/lifetrac_build_config.h) defines 75 `LIFETRAC_*` macros, and firmware code references only 5 of them. SETTINGS_REFERENCE.md (lines 896-901) still marks several of the unused ones as "live":

| Setting | SETTINGS_REFERENCE.md says | What the code does |
|---|---|---|
| `safety.m4_watchdog_ms` | "consumed at `tractor_m4.cpp:121`" | The M4 sketch includes only `shared_mem.h`, so its literal `200u` applies ([shared_mem.h:75](../../DESIGN-CONTROLLER/firmware/common/shared_mem.h#L75)). On the M7, `shared_mem.h` redefines the macro after the build config, so the literal wins there too, with a compiler warning |
| `safety.modbus_fail_latch_count` | live | Uses a literal `10` ([tractor_h7.ino:1120](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L1120)) |
| `hydraulic.track_ramp_seconds`, `arm_ramp_seconds` | live, codegen'd | The ramp ladders are hard-coded in `apply_control()` |
| `hydraulic.valve_settling_ms` | live | Not referenced |

**Fix:**
1. Wire each setting into the code, or mark it "not used yet" in SETTINGS_REFERENCE.md.
2. Add a CI check that every setting marked live is referenced in code.
3. Remove the `#define LIFETRAC_M4_WATCHDOG_MS` from `shared_mem.h`, so the generated value is the only one, and include the build config in the M4 sketch.

### C3. Production daemons import bench probe scripts

- `image_rx_daemon.py` imports `HostLink` and the host-protocol constants from `method_h_stage2_tx_probe_v2.py` ([image_rx_daemon.py:110](../../DESIGN-CONTROLLER/base_station/image_rx_daemon.py#L110)). That module is a 2,964-line bench probe, which also redefines `print` at module level.
- `image_tx_daemon.py` edits `sys.path` to reach the probe modules ([image_tx_daemon.py:67-79](../../DESIGN-CONTROLLER/firmware/tractor_x8/image_tx_daemon.py#L67-L79)).
- The COBS and CRC helpers are duplicated again in `method_g_stage1_probe.py` (lines 198-244).

**Fix:** move `HostLink`, COBS, CRC and the `HOST_TYPE_*` constants into one small module with its own tests. Have the probes and both daemons import it.

### C4. Comments and docs that contradict the code

- [tractor_h7.ino:552](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L552) says "3 ladder rungs SF7/SF8/SF9, all on BW125". Rung 0 is BW250 ([:564-568](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L564-L568)).
- [tractor_h7.ino:560](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L560) says "handheld emits HB @ 10 Hz". The handheld sends one heartbeat per tick (B10).
- LORA_PROTOCOL.md gives two different airtimes for the same ControlFrame: line 95 says about 92 ms and "does not fit", and line 99 says about 46 ms. Appendix A gives 46.2 ms.
- [nonce_store.py:17-18](../../DESIGN-CONTROLLER/base_station/nonce_store.py#L17-L18) says the M7 "keeps an equivalent counter in flash". It doesn't (B7).
- [lora_bridge.py:188](../../DESIGN-CONTROLLER/base_station/lora_bridge.py#L188) says the attributes "must exist before mqtt.loop_start()". Most of them don't (B9).
- [tractor_opta.ino:142](../../DESIGN-CONTROLLER/firmware/tractor_opta/tractor_opta.ino#L142) says "Library takes mV directly". It takes volts (B4).
- `pair_handheld.py` describes a "256-bit AES-GCM key" and a "secure element" (B16).

### C5. Committed logs and build intermediates

These files are committed:

- **`base_station/`:** `method_C_live_v5.log`, `method_C_live_v5_err.log`, `rx_listen_board_b.log` and `.logs/uvicorn_20260526_090754.log`.
- **`firmware/x8_lora_bootloader_helper/`:** 11 run logs (`publisher*.log`, `rx_*.log`, `tx_*.log`, `stage1_*.log`, `v1_2_*.log`).
  - Keep `fixtures/parser_contract/rx_listen_canonical.log`, which is a test fixture.
- **`firmware/murata_l072/`:**
  - the `.o` and `.d` files in `build_hello/`, `build_ping_rx/`, `build_ping_rx_active/`, `build_ping_tx/` and `build_ping_tx_active/`
  - `build_active.log` and `flash_unitA_patched.log`
  - Keep `build/firmware.*`, which `arduino-ci.yml` and `l072-bench-md5.yml` use. Decide whether the `.bin`, `.elf`, `.hex` and `.map` images in the `build_*` variant folders are needed for bench flashing. If they are, say so in the README, as for `build/`.

Delete the rest, and add `*.log`, `.logs/` and `build_*/**/*.o`/`*.d` patterns to `.gitignore`, with exceptions for the fixtures.

### C6. Python hygiene

- **Unused code.** `ruff --select F` finds 73 unused imports and 23 unused variables, for example `info` at [image_rx_daemon.py:544](../../DESIGN-CONTROLLER/base_station/image_rx_daemon.py#L544) and `saw_rx` at [:1335](../../DESIGN-CONTROLLER/base_station/image_rx_daemon.py#L1335)/[:1465](../../DESIGN-CONTROLLER/base_station/image_rx_daemon.py#L1465).
- **No Python lint in CI.** A `ruff check --select F,E9` job takes seconds, and the pyflakes rules catch real bugs.
- **Lazily created attributes.** `image_rx_daemon.py` creates attributes on first use behind `hasattr()` checks (`_giveup_at`, `_phase_stats`, `_gap_samples` and `_lost_idx_hist`, lines 757-1617). Initialise them in `__init__`.
- **Private attributes set from outside.** `lora_bridge.py` sets four private attributes of `EncodeModeController` directly ([lora_bridge.py:538-542](../../DESIGN-CONTROLLER/base_station/lora_bridge.py#L538-L542)). Give the controller a `force_mode()` method.
- **Two paho-mqtt versions are in use.** The bench harness pushes the 1.6.1 copy in `_paho_pull/` to the boards, while `requirements.txt` asks for `>=2.0` and CI tests 2.x. Pick one version, so the boards run what CI tests.
- **A deprecated asyncio call.** `web_ui.py` calls `asyncio.get_event_loop()` inside a coroutine ([web_ui.py:1857](../../DESIGN-CONTROLLER/base_station/web_ui.py#L1857)). Use `asyncio.get_running_loop()` or `time.monotonic()`.

### C7. Small firmware simplifications

- **A comparison that is always false.** In `apply_stick_curve()`, `v > 127` can never be true for an `int8_t`, as the compiler warns ([tractor_h7.ino:909](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L909)). The `v < -127` branch is needed, for −128.
- **Literal `\u2014` escapes in comments.** These are in [tractor_h7.ino:1118](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L1118) and [:2077](../../DESIGN-CONTROLLER/firmware/tractor_h7/tractor_h7.ino#L2077), and `\u00a7` and `\u2014` appear in `lora_bridge.py` comments (lines 85, 232 and 735). An em dash or a section sign was meant.
- **Batch the Opta's expansion writes.** `apply_valve_coils()` and `all_coils_off()` write each relay with `update = true`, which is one expansion-bus transaction per relay, up to 9 per call. Write with `update = false` and call `updateDigitalOutputs()` once.
- **Rate-limit the Opta's input refresh.** The Opta's `loop()` refreshes six analog inputs and nine input registers on every pass. Limiting that to 10-20 Hz keeps the Modbus response time short (B5).

### C8. CI gaps that let B1 and B3 through

- **Run the SIL with sanitizers in CI.** Build the H7-4 SIL with `-fsanitize=address,undefined`; it already passes clean (section 0.1). Add an oversized-packet case, and ideally a short libFuzzer target on `on_radio_packet()`.
- **Test the base path:**
  - add a base-to-tractor scenario to the SIL (B3)
  - add a bridge test that starts `LoraBridge` against a broker holding a retained `encode_mode_override` (B9).
- **Add a `ruff --select F` job** (C6).
- **Docs-only PRs show no checks.** `arduino-ci.yml` doesn't trigger on `AI NOTES/` or top-level `*.md` changes. That's fine, but worth knowing.

---

## 5. Speed and efficiency

Timings come from this review's cloud container (Python 3.13, cryptography 50). The X8's Cortex-A53 will be several times slower in absolute terms, but the ratios carry over.

| # | Hot path | Now | Suggested | Measured gain |
|---|---|---|---|---|
| P1 | `crc16_ccitt()` ([lora_proto.py:178](../../DESIGN-CONTROLLER/base_station/lora_proto.py#L178)); a copy is in `method_g_stage1_probe.py:198` | a bit-by-bit loop in Python | `binascii.crc_hqx(data, 0xFFFF)`: same polynomial and initial value, bit-exact on random inputs | 106.6 µs → 0.47 µs per 200 B (**228×**) |
| P2 | KISS decoding in `lora_bridge.run()` ([lora_bridge.py:277-282](../../DESIGN-CONTROLLER/base_station/lora_bridge.py#L277-L282)) | a generator called once per byte | split each read on FEND, `bytes.replace()` the two escapes, and carry a partial frame to the next read | 4.3 ms → 0.12 ms per 36.7 kB (**35×**). The output is identical for well-formed streams |
| P3 | `encrypt_frame()` and `decrypt_frame()` ([lora_proto.py:305-322](../../DESIGN-CONTROLLER/base_station/lora_proto.py#L305-L322)) | a new `AESGCM(key)` for every frame | cache one `AESGCM` object per key | 1.9 µs → 0.4 µs per 40 B frame (**4-5×**) |
| P4 | telemetry fan-out ([web_ui.py:1192-1194](../../DESIGN-CONTROLLER/base_station/web_ui.py#L1192-L1194)) | `json.dumps()` once per subscriber | serialise once and send the same string to every subscriber | saves one serialisation per extra open tab |
| P5 | handheld airtime (B10) | control frame and heartbeat every tick: 87 ms | heartbeat only when idle | **46 ms per tick** (−47%), plus a receive window |
| P6 | base airtime when idle (B12) | a neutral frame every 150 ms | neutral frames only when control stops | frees about 31% of the channel |
| P7 | Modbus timeout (B5) | up to 1,000 ms | 30-50 ms | worst-case loop stall about 20× shorter |

These are not worth changing:

- the L072 host path, which already uses DMA and IRQ-safe queues
- the nonce store's once-a-second flush
- `SyntheticCamera`, at 13.6 ms a frame here, which is fine for a test source.

Dropping KISS framing on air is optional: the radio already delimits packets, so it would save 2 bytes per packet. But it needs a protocol version bump, and it gains at most one symbol group on some frames.

---

## 6. Recommended order of work

0. **Before any powered hydraulic test.** These are all small diffs:
   - B1: the length check
   - B2: honour `FLAG_ESTOP_ARMED`, repeat `CMD_ESTOP`, and send neutral sticks while the E-stop is pressed
   - B4: the A0602 channel set-up and units, with the meter check
   - B5: the Modbus timeout
   - B6: boot the M4, and confirm it on the bench
1. **Make the base path work:**
   - B3: base heartbeats
   - B9: the bridge's start-up order and exception guard
   - the matching SIL and bridge tests (C8)
2. **Fix the crypto layer in one change:**
   - fix the `NonceStore` stride now (B8a)
   - build the nonce from an epoch and a 32-bit packet counter (B7)
   - compare absolute counters within an authenticated epoch in the replay window (B8)
   - then do H7-13.
3. **Fix airtime** (B10, B12, P5, P6), then retune the ladder thresholds to the real rates.
4. **Settle two design questions,** and update OPERATIONS_MANUAL.md to match:
   - the E-stop recovery procedure (B11)
   - the strategy for a hung controller (B14)
5. **Clean up:** the remaining Medium and Low findings, C1-C7, P1-P4, and the `ruff` job.

None of these needs an RF transmission to develop or test. The bench checks in Appendix D need a meter, a USB cable and `stty`, plus an M7 build that can't transmit, since the production M7 sketch sends telemetry every second.

---

## Appendix A: LoRa airtime used in B10

The formulas, with T_sym = 2^SF / BW:

- payload symbols = 8 + max(⌈(8·PL − 4·SF + 28 + 16·CRC − 20·IH) / (4·(SF − 2·DE))⌉ · (CR + 4), 0)
- preamble = (8 + 4.25) · T_sym

The settings are SF7, BW 250 kHz, CR 4/5 (CR = 1), an explicit header (IH = 0), CRC on, and no low-data-rate optimisation (DE = 0). That gives T_sym = 0.512 ms and a 6.27 ms preamble.

| PL (bytes on air) | Payload symbols | Airtime |
|---|---|---|
| 46: ControlFrame 16 + nonce 12 + tag 16 + 2 FEND | 78 | 46.2 ms |
| 40: HeartbeatFrame 10 + 28 + 2 | 68 | 41.1 ms |

Random ciphertext adds a KISS escape for each `0xC0` or `0xDB` byte, a 2/256 chance per byte. So a few frames run one symbol group (2.6 ms) longer.

## Appendix B: ASan report for B1

```
injecting KISS frame of 252 bytes (air frame 250)
==ERROR: AddressSanitizer: stack-buffer-overflow on address … thread T0
WRITE of size 222 at … thread T0
    #0 … in memcpy
    #1 … in lp_decrypt  …/lora_proto/crypto_stub.c:54
    #2 … in process_air_frame  …/tractor_h7/tractor_h7.ino:1139
    #3 … in on_radio_packet    …/tractor_h7/tractor_h7.ino:1274
  This frame has 4 object(s):
    [32, 42) 'hb' (line 1183)
    [64, 80) 'cf' (line 1171)
    [96, 108) 'nonce' (line 1136)
    [128, 288) 'pt' (line 1138) <== Memory access at offset 288 overflows this variable
SUMMARY: AddressSanitizer: stack-buffer-overflow … in memcpy
```

The harness is the repo's [`methodg_sil/run.sh`](../../DESIGN-CONTROLLER/firmware/tractor_h7/bench/methodg_sil/run.sh) build, with two changes:

- `-fsanitize=address,undefined` added to the compile flags
- a `main()` that runs `setup()`, waits 200 ms, then sends one KISS-framed 250-byte packet of `0x41` bytes through the fake L072 (`l072_rx_packet()`)

No key is needed: the overflow happens inside `lp_decrypt()`, before any authentication.

## Appendix C: Library behaviour checked for this review

| Library | Behaviour | Source |
|---|---|---|
| paho-mqtt | An exception raised in `on_message` is logged, then re-raised out of the network loop unless `client.suppress_exceptions` is true. With `loop_start()`, that ends the thread | `Client._handle_on_message` in 1.6.1 (the copy in `_paho_pull/` that the bench harness pushes to the boards) and in 2.2.0. `requirements.lock.txt` pins 2.1.0, between the two |
| ArduinoModbus | `ModbusRTUClient` waits 1,000 ms for a reply by default; `setTimeout()` changes that | the library source, in the `ModbusRTUClient` constructor |
| Arduino_Opta_Blueprint | <ul><li>`pinVoltage(ch, float volts)` sets 0-11 V on a channel configured as a voltage DAC.</li><li>`pinCurrent(ch)` returns mA, or 0.0 if the channel isn't configured for it.</li><li>Channels must be set up with `beginChannelAs…()`.</li><li>`setTimeoutForDefaultValues()` and `setDefaultPinVoltage()` make an expansion fall back on its own if the controller stops talking to it.</li><li>Digital expansions have no timeout by default (`0xFFFF`).</li></ul> | `src/AnalogExpansion.h` and `src/DigitalExpansion.h` on `main` |

## Appendix D: Bench checks (no RF)

The production M7 sketch queues telemetry and source-active frames for the radio every second, so it must not run during these checks. Use an M7 bench build that can't transmit. There's no flag for that today; a `LIFETRAC_BENCH_NO_TX` build option that makes `tx_pump()` drop every frame would make these checks routine.

| Finding | What to check | How |
|---|---|---|
| B4 | The A0602 output and input channel mapping, and the 0-10 V scaling | Measure the output terminals with a meter while a test sketch writes 0, 2.5, 5 and 10 V |
| B5 | The Modbus round-trip time between the M7 and the Opta | With an M7 build that can't transmit, time `endTransmission()` over 1,000 writes. Then set the timeout to about 3 times the worst case |
| B6 | Whether the M4 runs | With an M7 build that can't transmit but stamps the shared watchdog fields, watch `LEDB` for a 5 Hz blink and measure PG_3, with and without a `bootM4()` call |
| B17 | Which tty is the H747 link, and how it's configured | Run `stty -a -F /dev/ttymxcN` and a loopback test on the X8, with the L072 held in reset and the radio daemons stopped, so no test bytes can reach the radio |

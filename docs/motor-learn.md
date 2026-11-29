# Motor learner: the saved map (M5)

Part of [MARV V2 firmware](../README.md)

The shadow motor learner (`fw_flight::motor_learn`, [logging](logging.md)) learns theta = omega / V_pack per DShot line
on 17 knots. The owner saves the learned map after landing; at the next boot the saved map is the learner's starting
point. In this build nothing else reads it: the allocator, the sticks, the controllers and every failsafe still use the
card.

## Decision (2026-11-27): the persistent format

**Where.** In the parameter store and its one save path (two 4096 B sectors, non-default values only, written only by an
explicit save with read-back). No new flash region.

**Why packed.** The store and a flash record hold at most 169 parameters (`fw_core::record::MAX_ENTRIES`); the table
had 116. One parameter per knot (4 x 17 + 3 = 71) gives 187 and does not fit. Two knots per `I32` gives 39 and 155 in
all, so every parameter non-default still fits one record.

| Parameter | Type, default | Meaning |
|---|---|---|
| `LRN_VER` | I32, 0 | Schema version: 0 no map, 1 this format |
| `LRN_CARD` | I32, 0 | 24-bit FNV-1a hash of the card constants (`LEVEL_MIN`, `LEVEL_MAX`, `MAX_ROTOR_SPEED`, `SPEED_AT_LEVEL_MIN`, `K_F`, `MASS`) and the learner constants the prior, its band and the K_F bound are built from |
| `LRN_KF` | F32, 0 | The shadow K_F, N/(rad/s)^2; 0 = the card's |
| `LRN_Mm_Pj` | I32, 0 | Motor (DShot line) m = 0..3, pair j = 0..8: knot 2j in bits 0-15, knot 2j+1 in bits 16-31 (the high half of `P8` unused, 0) |

A knot's 16 bits: bits 0-11 a code, 0 = nothing saved (the card prior), else theta = prior x (0.7 + (code - 1) / 4094 x
0.45), the learner's own clamp band, resolution 0.011 % of the prior; bits 12-15 the coverage count
floor(weight / 200 samples), at most 15 (count >= 1 = covered; the weight restored is count x 200, at most 3000
samples, about half the 30 s cap). All `Reboot`, device 0. Every default is 0, so an unsaved map costs no flash.

**Boot.** A usable map (version 1, matching card hash, well-formed knots, K_F within +-12 % of the card) starts the
learner: each saved knot's theta and weight, the saved K_F. No map: the card prior. Anything else: the card prior and
the WARNING `LRN saved map ignored: <schema version | card changed | knot out of range | KF out of range>`.

**Save.** Only disarmed. The live map's covered knots (weight >= 200 samples) replace the saved ones; uncovered knots
keep the saved value or the prior; a stored map that is not usable is not carried over. Then the one flash save
(`MAV_CMD_PREFLIGHT_STORAGE` path, read-back verified). The save writes every non-default parameter, so any unsaved
parameter change is saved with it. `param reset-all` also resets the `LRN_*` parameters (to 0, the card prior), and a
`param save` after it erases the saved map; save the map again with `learn save` after a reset-all if it should be kept.

## Station commands: `MAV_CMD_USER_1` (31010)

On core 0 (`src/learn.rs`; the decisions are `learn_store::plan_write` and `learn_store::read`). A read and every refusal are
answered at once. An accepted save or clear is an action of the one action book (placement I4, 2026-11-29): the answer is
IN_PROGRESS 0 %, the core-0 thread-mode task `flash_saver` runs it (never the radio's interrupt), and one final ACK follows
on the link the command came from; the task checks again before it writes (armed, the live map), so the final ACK can also
be DENIED 1 or 2. A resend of the same command while it runs is answered IN_PROGRESS. `marv-cli learn save` / `clear`
print the `0 %` line, then the result.

| param1 | Operation | Answer |
|---|---|---|
| 1 | read, param2 = index | ACCEPTED with the value in `COMMAND_ACK.result_param2` |
| 2 | save | IN_PROGRESS 0 %, then ACCEPTED, `result_param2` = knots written, INFO `LRN saved: n knots, KF k e-9` |
| 3 | clear (every `LRN_*` to 0, then the flash save) | IN_PROGRESS 0 %, then ACCEPTED, INFO `LRN cleared: card prior from next boot` |

Refusals: DENIED code 1 armed (or throttles sent, or a motor-test spin), DENIED 2 no live map yet, DENIED 3 unknown
operation or index, TEMPORARILY_REJECTED 4 an action is running; FAILED 5 the flash save failed (the parameters are put
back in RAM). DENIED 1 and 2 also come as the final ACK when the task finds them at execution; FAILED with code 0 when the
action passed the storage time limit (3 s). Save and clear send `LRN <save|clear> refused: <why>` (WARNING) with a refusal.

Read indices: 0..67 live knot m x 17 + k; 68 live K_F (f32 bits); 100..167 saved knot (0: nothing saved there, or the
stored map not usable); 168 `LRN_KF` (f32 bits); 169 the stored map's status (0 none, 1 usable, 2 schema version,
3 card changed, 4 knot out of range, 5 KF out of range); 200..216 card prior knot k; 217 the card's K_F (f32 bits);
218 this firmware's card hash. A knot reads as theta in 0.01 rad/s per volt (bits 0-15, at least 1) and the coverage
count in units of 25 samples (bits 16-23; >= 8 covered).

The live map reaches core 0 through `flight::LEARN_MAP` (a seqlock), written by the flight core every 80th disarmed
step and at each disarm.

## Related

[Parameters](parameters.md) · [Logging](logging.md) · [Flight core](flight-core.md)

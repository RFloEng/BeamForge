# Plan: ideas from JBeam.editor

Source: https://github.com/JagaTheGhost/JBeam.editor (v0.5.0, HEAD 7f4084f, MIT). Studied read-only; nothing from it was run.

It is a hand-authoring IDE for BeamNG mods (Electron, React, three.js). It is young (v0.4 and v0.5 are both from December 2026) and well behind
BeamForge in physics. What it offers is around the physics: diagnosis, seeing the result, and talking to the game.

MIT code may be reused in this Apache-2.0 project if its copyright and permission notice are kept. In practice everything here would be rewritten in
Python; credit it where a port follows its source closely.

## Steps, in order

Each step ends with its check. Effort: S, M, L.

### 1. Do row modifiers leak across parts? (diagnosis, S)

The game joins a child part's rows onto its parent's table (`lua/common/jbeam/slotSystem.lua`, `unifyParts`) and resets only the slot options, so a
`beamSpring` or `nodeWeight` set in one part can still apply to the next. BeamForge starts each part with no modifiers (`rigidity.py`, `values.py`;
also `jbeam.py` and `export.py`). This is read from the code on both sides; whether it changes any number in a vanilla car is **not yet known**.

- Add a helper in `beamforge/jbeam.py` that walks rows in the game's merge order (the order of the parts matters and must match the game's).
- Compare, per car, beam values and node weights computed per part and carried over.
- Check: a two-part synthetic test; then a report on the sunburst2 configuration we build on.
- **If nothing differs, stop here and go to step 3.**

**Result.** Settings do carry across parts, but no value BeamForge computes with changes on sunburst2 (39 configurations read, 1 did not load):
no node weight and no beam spring, damping, deform, strength or precompression. No node weight changed on vivace, etk800 or covet either.
Beam differences there: covet quarter glass (spring 1.10 MN/m in game, BeamForge reads 4.3 MN/m), door detents' `beamDeform` on covet and etk800,
and one vivace rally shock. The helper is `jbeam.modifier_leaks`. **Step 2 is skipped**; revisit if covet becomes a base car.

### 2. Fix the leak, if step 1 finds one (S to M)

- `rigidity.py`, `values.py`; `export.py` resets modifiers at the end of the parts it writes.
- Check: the tests pass; node weights, stiff-node count and wheel hold on the Subaru and Delta are reported before and after.
- It could change the soft-suspension numbers (45 % front, 26 % rear softer than the base), in either direction.

### 3. Stiffness and mass picture (M)

- `tools/stiffness_view.py`, like `morph_view.py`: nodes coloured by stability index (capped ones marked), beams by stiffness against the base car's.
  Later, the same colour mode on the vehicle beams in `editor/app.js`.
- Check: the marked nodes are exactly those of `checks.stiff_nodes`.
- This is the tool for deciding where to move mass or add triangulation.

**Result** (`bf_subaru_v5` against sunburst2 `sport_RS_M`): no node is beyond any vanilla car; 250 of 612 have no room, but so do 338 of 649 in
the base itself, because the limit is each node's own base value or the base's median (k index 2.14; vanilla 90th percentile 3.68). The softness
is held by that rule more than by node mass alone: most front suspension nodes at the limit run at 2.4 to 2.9. Candidate next change: let the
link-end nodes go up to the vanilla 90th percentile, tested in game first (the rule was set because pushing ordinary nodes further went
unstable). The colour mode in `editor/app.js` is not done.

**Test car** `bf_subaru_v10` (`--link-cap p90`, installed, not yet driven). Wheel stiffness against the base's (`kinematics.corner_stiffness`),
without and with the option: front lateral 1.35 to 1.79, longitudinal 0.78 to 1.03; rear lateral 0.74 to 1.04, longitudinal 0.77 to 1.10. No node
beyond any vanilla car. The export note "holds the wheel 45 % softer" is measured before the tube links are applied, so it does not show this; it
should be measured after them.

**v10 broke in game** (front subframe blew up 0.02 s after spawn). Cause: the centre node `fx6` took stiffness and damping from both front
corners, all along one axis; the per-node sum of k over mass cannot see that. The measure that does is the largest eigenvalue of
sum (k dt^2 + 2 c dt) u u^T / m per node: sunburst2 max 3.43, v9 3.48, v10 6.24. `--link-cap` now raises stiffness only, and
`kinematics._hold_directional` keeps every node under 3.4 (or its own value without the rise). `bf_subaru_v11` (max 3.39) is built to replace v10; not yet
driven. The same measure belongs in `checks.py` and the stiffness view.

**v11 also broke in game** (0.03 s: front knuckle and steering; 0.08 s: rear upright thrown, subframe ties broken). It has 116 beams stiffer than
v9. So the per-node limit (own value or the base's median) was doing its job, and **raising it is dropped** (the `--link-cap` option was removed from the code and `bf_subaru_v11` deleted); the reading above that the softness was
the rule rather than stability is wrong. The linear checks used here (per node, directional, whole structure without the wheels) all passed v11, so
they are not enough to clear a stiffness change.

### 4. beamng.log digest (S)

- `tools/read_log.py`: for the last spawn, jbeam errors and warnings, the `bfcheck` lines, and broken or deformed beams by part.
- Check: a test on a made-up log, then a real log after driving `bf_subaru_v5`.

### 5. Export lint (S to M)

- In `checks.py`: flexbody group with no nodes, deformGroup with no beams, single-beam breakGroup, slideNode on a missing rail, duplicate or
  zero-length nodes and beams. One addition of our own: how far each flexbody's vertices are from the nearest node of its group.
- Check: tests in `tests/test_checks.py`; run on the Delta export and see whether spoiler, diffuser and hatch are flagged.

### 6. Left/right symmetry after the morph (S)

- `morph.py`: average the moves of mirrored node pairs; no sideways move for centre nodes.
- Only for body skin nodes. SVJ suspension points are never touched, and parts that are asymmetric in the mesh must be left out.
- Check: asymmetry and fit error before and after (`tools/fit_distance.py`), `tests/test_morph.py`.

### 7. Live link to the running game (S to M, uncertain)

- `tools/game_link.py`: JBeam.editor opens the pipe `\\.\pipe\BEAMNGCOMMANDLISTENER` to start a toolchain server, then talks on TCP 127.0.0.1:7000
  (`BN01` + uint32 length + JSON + NUL): `reloadVehicle`, `getPlayerVehicleInfo`, `exec`.
- **Not verified that retail BeamNG.drive answers.** Start with a version query only; if nothing answers, drop the step.
- `exec` runs any Lua in the game, so the tool would expose only reload and read commands.
- Check: by hand, with the game open.

### 8. Own node cage for a mesh piece with no base part (M, only if needed)

For a diffuser or spoiler still wrong after steps 5 and 6: a small box of nodes around the piece, tied on with `mount.py`.

## Left out

- Their suspension solver: `kinematics.py` and `suspension.py` already do more.
- Assembly, file indexing, cog and aero calculators: already covered.
- Dyno, lights, code editor, wizards: BeamForge generates parts and does not edit them by hand.
- Nothing there helps with choosing the sedan or wagon base configuration; that stays our own task.

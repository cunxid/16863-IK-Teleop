# WEBSITE.md — the single source of truth for the lesson website

This file **is** the website, in markdown. `lesson/index.html` is maintained
*from* this file: anyone (human or AI) editing the site must first edit this
file, then make the HTML match it. Given only this file, a competent builder
must be able to reproduce a site with the same style, the same structure, and
the same information density.

Maintenance protocol:

1. After every working conversation that changes content or style decisions,
   update this file **in the same change**.
2. When updating `lesson/index.html`, derive the text, math, figures and
   layout from this file — never invent content that isn't specified here.
3. The Lesson Rule (AGENTS.md) still applies on top: every tracked source
   file's repo-relative path must appear in `lesson/index.html`
   (`uv run check-lesson` enforces it). The two file tables in §0 and §11
   below carry most of those paths — keep them complete.

Project scope: Booster K1 only. One `K1` specification defines the model,
home pose and arm names; `Robot()` always loads it. Simulation, asset setup,
chain export and video rendering have no robot selector. Real mode chooses
only between the default `dryrun` printer and `--robot k1`; both use the same
K1 kinematics, so a separate model-matching option is unnecessary. Keep all
deadman, watchdog, joint-limit, velocity, balance-mode and handback checks.
The driver has one 22-motor layout and commands only arm indices 2–9.
Keep its three stages readable: `booster_commands.py` maps joints, clamps
and blends targets, and packs arm-only SDK messages; `booster_feedback.py`
checks measurements; `booster.py` manages connection, takeover and handback.
Browser demos load the K1 chain and meshes directly, with no robot dropdown.
The appendix maps only `assets/scene_teleop_k1.xml`; model downloads and
generated web assets stay outside Git.

---

## Part A — The style, learned from underactuated.csail.mit.edu/intro.html (studied 2026-12-12)

This profile was extracted by reading the actual chapter, not from memory.
The HTML remake must follow it.

### A.1 Chapter shape (in this order)

1. **Framing paragraphs** right under the title — the intellectual claim of
   the whole book, stated immediately. No welcome, no logistics, no "in this
   course you will". (Theirs: classical control cancels dynamics; outstanding
   performance requires *exploiting* them.)
2. **Motivation** — stories and contrast pairs with media: ASIMO (high-gain,
   cancels dynamics, 20× human cost of transport, cited) **vs** the passive
   dynamic walker (no motors, no computer, walks downhill naturally); birds
   vs aircraft (barn swallow 5000°/s roll vs A-4's 720°/s). Direct commands
   to the reader: "[watch the asimo video below now]". A staged second look:
   "I hope that your first reaction is to be incredibly impressed… Now take
   a second look." Verdicts delivered plainly: "the dynamics of walking is
   beautiful, and should be exploited — not cancelled out."
3. **The common theme** — one short section that distills the thesis into
   two paragraphs and names the field.
4. **Definitions** — a gentle lead ("According to Newton…"), then a formal
   **Definition box** with a numbered equation and precise language
   (surjective map, rank condition), then *discussion paragraphs* that unpack
   subtleties and admit gray areas ("Admittedly, this permits the existence
   of a gray area…"; the model-vs-robot distinction; state-dependence).
5. **Worked Example boxes** — named ("Example: Robot Manipulators"), one
   concrete system, a 3-line derivation from the general equation, a crisp
   iff-conclusion.
6. **Goals for the course** — audience, prerequisites in one sentence, and a
   personal *confession* paragraph ("I have a confession: I actually think
   this material is valuable far beyond robotics… even if you don't have a
   humanoid robot capable of performing a backflip at your immediate
   disposal.").
7. **Exercises** — named scenarios (Atlas Backflip), tied to the chapter's
   numbered equations, multi-part, "briefly justify your answer".
8. **References** — real citations, last.

### A.2 Voice

- First person **singular** for judgment and taste ("I hope", "my favorites
  of all time", "I have a confession"); first person **plural** for doing
  math together ("let's consider", "we will see", "we find that").
- Speak to the reader directly and tell them when to act ("watch the videos
  above now", "Don't worry: … a simulation will be provided for you").
- Every strong claim carries a **measured number** (20× energy, 5000°/s) or
  a citation. Opinions are allowed; unsupported superlatives are not.
- Honest about limits and gray areas; jokes are rare, dry, one sentence.
- Forward references promise payoffs ("we will dedicate effort to… when we
  discuss algorithms for walking").

### A.3 What is in / what is out

IN: ideas, numbered equations, formal definition boxes, worked examples with
derivations, trade-offs, measured numbers, one-line history ("patents for
passively walking toys dating back to the mid 1800's"), media (videos — for
us, live demos), exercises, references.

OUT (verified absent from the chapter body): code listings, install or
tooling instructions, file trees, API names, release notes. The software
(Drake) exists only as companion notebooks the reader is pointed to — our
equivalent is the embedded `web/*.html` demos.

### A.4 Our mapping

Chapter = our whole one-page lesson. Their videos = our live iframes. Their
Drake notebooks = our playground pages. Their Definition boxes = `.box.def`
with numbered equations. Their Examples = our measured war stories, retitled
"Example:" and written with a conclusion sentence. Their contrast pair =
calibrated absolute mapping / mocap rigs **vs** the clutch on commodity
hardware. Their "common theme" = the mocap cubes as the single interface +
nothing-ever-jumps. Their confession = ours about watchdogs/clutches being
general engineering, not robotics.

**Text budget** (hard rules for the HTML):

- ≤ 1 paragraph of motivation per section; ≤ 3 sentences per paragraph where
  possible.
- Every `<h3>` concept subsection contains at least one display equation or
  one figure; equations are numbered `(§.n)` and referenced by number.
- Boxes (`Pitfall` / `Example` / `Try it` / `Note`) stay ≤ 5 lines of prose;
  measured numbers stay — they are the evidence, not decoration.
- **No code excerpts and no code-level explanations** (user directive,
  2026-12-11). The lesson teaches with equations, figures and embedded demos
  only, like Underactuated Robotics. No source-code listings, no API names
  walked through, no file-format/tooling pitfalls (e.g. MJCF asset-path
  resolution). File names may be *mentioned* (the §0 and §11 map tables must
  stay complete — `check-lesson` requires every tracked path to appear), and
  short shell command blocks for *running* the demos are allowed (quickstart,
  serve-web); nothing else executable appears on the page.
- Demos must be **fully web-based**: each embedded demo runs in the browser
  alone (HTML + the `web/js` mirrors + `web/chains/*.json`), no Python
  required. The flagship is `web/05-trajectory-tracking.html` — the K1
  trajectory-tracking demo (lift-in eq 7.1, lemniscate eq 7.2, browser IK
  eqs 5.1–5.6), embedded in §7.

---

## Part B — Design system (how the page must look)

- **One page.** The whole course is one scrolling HTML file,
  `lesson/index.html`, reading *content → demo → content*. Demos are
  same-origin `<iframe>`s onto `web/*.html` (opening demo 05, §4→demo 01,
  §5→demo 02, §6→demo 03, §8→demo 04); webcam iframe carries
  `allow="camera"`.
- **Demos read as inline figures, never scrollboxes** (user directive
  2026-12-12: "all interactive stuff on the page, not in a sliding block").
  Three mechanisms, all required: (1) each demo page adds
  `html.embedded` via a one-line head script when `window.self !==
  window.top`, and `web/style.css` then hides the page's own chrome —
  `nav.top`, `main > h1`, `main > p.subtitle`, and `main > h2` plus every
  following sibling (the interactive region must therefore always sit
  BEFORE the page's first `h2`; keep that invariant when editing demo
  pages); (2) lesson iframes are border-less, `scrolling="no"`,
  `overflow: hidden`, and auto-sized by an inline script at the end of
  `lesson/index.html` (same-origin `scrollHeight` on load + a
  ResizeObserver, so pages that grow — e.g. the webcam page when the camera
  starts — resize the frame); (3) the `figcaption` sits BELOW the iframe,
  muted with a hairline top border, like a figure caption; one line + link
  to the standalone page.
- **Self-contained.** No external JS/CSS/fonts/CDN in the lesson document.
  Math is native **MathML** (`<math display="block">` wrapped in
  `<div class="eq">` with a right-aligned `<span class="eqno">(n.m)</span>`).
  Illustrations are inline **SVG** in `<figure class="fig">` with a
  `figcaption` ("Figure §.n — caption").
- **Typography:** GitHub-ish palette (CSS vars `--ink #1f2328`, `--muted
  #57606a`, `--soft #f6f8fa`, `--line #d0d7de`, `--accent #0969da`, ok/warn/bad
  greens/yellows/reds), 16 px system sans, 54 rem column, h2 sections with a
  top rule, dark code blocks (`#0d1117`).
- **SVG figure style:** flat, no gradients; strokes `#57606a`/ink; the same
  blue/yellow/red/green fills as the pipeline diagram (`#ddf4ff/#54aeff`,
  `#fff8c5/#d4a72c`, `#ffebe9/#ff8182`, `#dafbe1/#4ac26b`); sans-serif labels
  ≥ 12 px; every figure has an `aria-label`.
- **Boxes:** `.box` with left accent border — `try` (green), `pitfall` (red),
  `note` (yellow), plain (blue, used for *Idea*/*Example*).
- **Language:** everything in English (repo rule).

---

## Part C — Content specification, section by section

Notation used below: `p` position (m, world frame), `q` joint angles (rad),
`J` jacobian, `k_p` task gain (1/s), `λ` damping, `Δt` tick, quaternions are
wxyz (MuJoCo order), `⊗` quaternion product. LaTeX here ⇒ MathML in HTML.

**THE ALGORITHM-ONLY RULE (user directive, 2026-12-12 — overrides everything
below where they conflict):** the visible page contains ONLY the algorithm —
prose, numbered equations, SVG figures, embedded demos, exercises, references.
NO code identifiers, NO commands, NO file paths, NO API names, NO install or
tooling talk anywhere in the main body. Everything repository-ish lives in one
collapsed `<details>` **Appendix** at the very end (which is also what
satisfies `check-lesson`: all 34 tracked paths appear there). Displayed
headings carry no "§n" prefixes (Underactuated style); the ids `s3…s10` and
the equation numbers (3.x, 5.x, 6.1, 7.x, 8.x, 11.1) are PRESERVED even where
sections merged, because the demo pages reference them textually.

**THE FK→IK ARC + MINIMAL-PROSE RULE (user directive, 2026-12-12, second
pass):** the page is organized as two questions — *forward kinematics: given
the joints, where is the hand?* then *inverse kinematics: given the hand, what
should the joints be?* — and prose is cut to roughly ONE short lead sentence
per equation. No `.box` elements of any kind in the body (no Idea / Definition
/ Example / Try-it / Note boxes — their essential content is folded into
single sentences next to the relevant equation). No numbered h3 subsections.
Section count: FK, IK, stability, figure-8, frames+clutch, real robot,
exercises, appendix. Within §3 the equations were renumbered so FK comes
first: (3.1) chain FK + palm offset, (3.2) unit quaternion, (3.3)
composition/conjugate, (3.4) log-map error. All other numbers unchanged
((5.1), (7.1), (7.2) are cited by demo pages).

### Header

Title + subtitle stating the two questions verbatim ("Forward kinematics:
given the joints, where is the hand? Inverse kinematics: given the hand, what
should the joints be?"). One framing paragraph (id `motivation` for legacy
anchors): track, don't solve; one damped step 60×/s; "a Booster K1 (four
joints per arm, no wrists)". **Demo 05 embed** immediately. One short
paragraph after it: the lag IS the method (6.1); two rules — cubes are the
only interface, nothing ever jumps. **Pipeline SVG**. TOC.

### Forward kinematics: given the joints, where is the hand? (id `s3`)

One lead sentence (an arm is a chain) → (3.1) `T_i = T_{i−1}·A_i(q_i)`, palm
`p = p_wrist + R_wrist r_palm` (0.18 m, measured; four joints per arm). One
sentence: plug in q, read off p(q) — one line, one unique answer.
**Figure 3.1** (planar 2-link arm + annulus). One sentence introducing
quaternion bookkeeping → (3.2) unit wxyz, (3.3) composition + conjugate
inverse, (3.4) log-map orientation error. **Demo 01 embed**.

### One hand position, many arms (id `s4`)

NEW SECTION (user directive 2026-12-12: "a section about the nullspace,
upper-elbow lower-elbow stuff"), between FK and IK; eq namespace 4.x.
Underactuated voice ("Before we try to invert anything, I want you to see
what makes inversion interesting"). Content: FK is a function, its inverse is
not — the planar 2-link closed form via law of cosines, (4.1)
`cos θ₂ = (‖p‖² − ℓ₁² − ℓ₂²)/(2ℓ₁ℓ₂), θ₂ = ±arccos(·)` — the ± IS
elbow-down vs elbow-up — and (4.2) the θ₁ = atan2 − atan2 follow-up. Add a
third joint ⇒ the two discrete answers melt into a continuum
(**redundancy**, **self-motion**); the differential statement is (4.3)
`N(J) = {q̇ : Jq̇ = 0}, dim N(J) = n − rank J` — the tangent of the
self-motion. Moral sentence: multiple answers are freedom to be *spent*; §5
spends it. **Demo 01 embed lives HERE** (moved from §3; Figure 3.1's caption
says "the §4 demo is this figure, live"); caption walks sliders → pin a
ghost (elbow-up/down, (4.1)) → third link (self-motion continuum, (4.3)).
§5 ties back twice: the rank-nullity paragraph ("what happened to §4's spare
freedom? … least squares quietly made the elbow choice — minimum-norm, zero
self-motion — but zero means unmanaged") and the (5.8) lead ("of all the
arms in §4's continuum, prefer the one that looks most like a relaxed
robot").

### Inverse kinematics: given the hand, what should the joints be? (id `s5`)

Written as a MATHEMATICAL DEVELOPMENT (user directive 2026-12-12: "the IK
part is very engineering, I want the basic mathematical knowledge") — each
engineering step is derived from a standard math concept, named explicitly:

- Lead paragraph (carries id `s4` for legacy anchors): no closed form, so
  never solve — target lives in two cubes, one velocity step per frame.
  (5.1) `v* = k_p(p* − p)`, k_p = 12 s⁻¹.
- Why velocity helps a position problem: FK is nonlinear but differentiable →
  **Taylor expansion** (5.2) `p(q+δq) = p(q) + J(q)δq + O(‖δq‖²)`,
  `J_ij = ∂p_i/∂q_j ∈ ℝ^{3×4}`. Divide by Δt ⇒ ṗ = Jq̇: small steps make
  every step a linear-algebra problem. DoF count (rank J < 6 everywhere ⇒
  m = 3) in the same paragraph.
- (5.3) geometric column `j = a × (p − o)`; **Figure 5.1**.
- Inversion: Jq̇ = v* is 3 eqs / 4 unknowns (underdetermined; no solution if
  v* ∉ range J) + σ→0 at singularities ⇒ **Tikhonov regularization / ridge
  regression**: (5.4) the argmin objective ONLY.
- Convex quadratic ⇒ gradient = 0 (shown inline:
  2Jᵀ(Jq̇−v*) + 2λ²q̇ = 0) ⇒ **regularized normal equations** (5.5)
  `(JᵀJ+λ²I)q̇* = Jᵀv* ⇒ q̇* = Jᵀ(JJᵀ+λ²I)⁻¹v*` (note: second form inverts
  3×3 not 4×4).
- **SVD** J = UΣVᵀ: (5.6) `q̇* = Σᵢ σᵢ/(σᵢ²+λ²)(uᵢᵀv*)vᵢ`; λ=0 recovers the
  pseudoinverse 1/σᵢ (blows up at singularity); λ>0 peaks at 1/(2λ) at σ=λ;
  λ = 0.05.
- **Rank–nullity**: rank J + dim N(J) = n ⇒ 1-D null space; orthogonal
  projector (5.7) `P = I − J⁺J, JP = 0, P² = P = Pᵀ`; anything through P is
  invisible to the hand ⇒ (5.8) `q̇ ← q̇* + P k_q(q_home − q)`.
- Measured subtlety: P needs the exact J⁺ (λ=0 in (5.6)) — damping breaks
  JP = 0 (0.33 vs 0.00 mm). Speed cap + Euler + clip: (5.9).
- Close: "That is the whole algorithm: (5.1)–(5.9), once per arm per frame."
  **Demo 02 embed** (caption cites (5.5); λ→0 / posture-gain-0 experiments).

Cross-reference map after renumbering ((5.1)–(5.6) → (5.1)–(5.9); only (5.1)
is cited by demo pages): header demo caption and §7 close say "(5.1)–(5.9)";
§6 substitutes "(5.1) and (5.5)"; §7 sweep says "(5.6) is deliberately
small"; §9 says "(5.9) guarantees" and the table row "speed cap (5.9)";
appendix ik.py row "(5.1)–(5.9)".

### Stability of the loop (id `s6`)

One lead paragraph (one IK step per frame, pure kinematics, no physics —
real dynamics is exercise 4) → (6.1) stable iff 0 < k_pΔt < 2; **Figure
6.1**. **Demo 03 embed** (3D measured arms).

### A first target: the figure-8 (id `s7`)

One sentence (first thing written into the cubes is a script; smoothstep
lift-in) → (7.1); one sentence with the measured height sweep (30.5 mm at
+10 cm vs 9.9 mm at +18 cm — where the task lives matters) → (7.2)
lemniscate. One closing sentence: the opening demo IS (7.1)–(7.2) driving
(5.1)–(5.6); lag ≈ speed/k_p.

### Coordinate frames and the clutch (id `s8`)

One sentence (hand frame vs robot frame) → (8.1) + matrix, (8.2)
conjugation; **Figure 8.1**. One clutch paragraph (deltas-while-gripped,
mouse analogy, "nobody calibrates a mouse") → (8.3). One paragraph: scale
knob; translation-only (rotation = exercise 5); order (8.1)→(8.3),
latest-only; yaw recentering in one sentence; jitter → (11.1) One-Euro.
One half-line after: still = smooth, fast = light. **Demo 04 embed**
(webcam mirror, `allow="camera"`).

### From simulation to a real robot (id `s9`)

One paragraph (sim is the kinematic brain, 50 Hz copy, robot balances
itself). **Safety layer table** (Layer / Mechanism, 5 rows; the ±27°/tick
measured limit cycle lives inside the Gates row, not a separate box). One
closing paragraph: 2 s linear soft-start blend from the measured arm pose to
the IK's initial pose; this startup motion can occur before the first grip,
so the launcher must describe it explicitly. The two takeover mechanisms
(the `UpperBodyCustomControl` RPC, or a legacy per-motor `weight`, 0 = onboard
controller owns the motor, vendor cap 0.5). Only RPC code 400 selects the
legacy fallback; other rejections abort and timeouts alone are retried.
Neither a rejected RPC nor a successful DDS write proves motor authority.
`src/teleop/booster_feedback.py` keeps measured arm feedback alive: reject
invalid/stale state (0.5 s); after the soft-start, a requested change of at
least 0.1 rad must produce at least 0.01 rad of measured motion within 3 s.
This checks initial motion per commanded joint, not accurate tracking of
every later command; the weight blend can retain a steady tracking offset.
Unresponsive arms stop the stream with an explicit robot-side diagnostic.
The lab's 0.000 rad probe points to unaccepted commands. Booster's official
motion-control compatibility table specifies firmware >= v1.4.0.7 for
`UpperBodyCustomControl`; the installed v1.2.1.9-release predates it. The
minimum is a robot firmware version, not the Python SDK version. Cite
https://docs.booster.tech/docs/developer-guide/cpp/rpc/motion/#firmware-compatibility.
Use the vendor's model-matched update, preserving calibration and configuration;
the vendor upgrade guide requires physical support because motor force stops.
Do not imply that a failed probe alone establishes a firmware defect. Disconnect fades
from the last transmitted weight to zero; cleanup runs after startup errors
too, and extra Ctrl+C presses cannot interrupt handback. No damping command.
Watchdog thought experiment.

### Exercises and references (id `s10`)

FIVE one-to-two-line exercises: (1) trajectory → circle → initials; (2)
resurrect both measured bugs (0.33 mm; 30.5→9.9 mm); (3) head as gimbal (two
atan2); (4) real dynamics PD; (5) rotation through the clutch. References:
MuJoCo docs, booster_assets, Booster portal + SDK, WebXR MDN, Casiez et al.
1€ filter (CHI 2012), mink/pink.

### Appendix: the companion repository (id `appendix`)

One intro paragraph (every file maps to a section; `uv run check-lesson`
enforces it; the notes never require the repo). Three collapsed `<details>`
blocks — the ONLY place code/commands/paths may appear:

1. **Getting started**: the 3-command quickstart block + one paragraph of
   commands (serve-web → localhost:8000/lesson/, export-chain + self-check
   numbers + `tests/test_export_chain.py`, `test-in-sim --source webcam`,
   `test-in-real` / `--robot k1 --stand`).
2. **File map (Python / assets)**: the full table — pyproject.toml,
   setup_assets.py, the K1 scene XML, robot.py, quat.py, ik.py, run_sim.py,
   trajectory.py, mapping.py, webxr/index.html, pico.py, webcam.py,
   run_real.py, real_robot.py, booster.py, booster_commands.py,
   booster_feedback.py, check_lesson.py, render_videos.py,
   export_chain.py, serve_web.py — each with a one-line job and a section
   link; closing sentence mentions `tests/` + `tests/test_webcam_bridge.py`.
3. **File map (the in-page demos)**: mirror-principle paragraph
   (same algorithms, same numbers; `web/style.css`; geometry measured, never
   typed); page table (web/index.html + 01–05 ↔ where each is embedded);
   module table (web/js/quat.js, chain.js, ik3d.js, mapping.js, filters.js,
   hands.js, robotview.js ↔ what each mirrors).

Footer: license lines (MIT code, BSD-3-Clause models, MIT three.js) + the
Lesson Rule sentence.

---

## Part D — Change log

- 2026-12-12 (handedness fix, user report: "the video to robot control is
  reversed"): web/js/hands.js no longer flips MediaPipe's handedness labels.
  The old code followed the legacy doc convention (labels assume a mirrored
  selfie image ⇒ flip for raw streams); current tasks-vision reports
  handedness for the hand as filmed, so the flip itself swapped the sides —
  the user's right hand drove the arm on the opposite screen side. Labels are
  now used directly; the "swap hands" checkbox remains for cameras that
  pre-mirror. The rest of the mirror chain (CSS-mirrored video, x-negation
  before xrToMj, robot facing the viewer, red/left target on screen right)
  was re-verified consistent and unchanged.
- 2026-12-12 (inline demos + nullspace section + voice, user directives:
  "all interactive stuff on the page, not in a sliding block"; "really learn
  how underactuated robotics words stuff"; "a section about the nullspace,
  upper elbow lower elbow stuff"): (1) demos now render as inline figures —
  embed mode added to web/style.css + a one-line head script in all five
  demo pages (hides nav/h1/subtitle/first-h2-and-after when framed; the
  interactive region must stay before the first h2), lesson iframes are
  borderless `scrolling="no"` auto-sized by an inline ResizeObserver script,
  captions moved BELOW the iframes (spec in Part B). (2) New §4 "One hand
  position, many arms" (eqs 4.1–4.3: law-of-cosines elbow-up/down, θ₁
  follow-up, N(J) as the self-motion tangent); demo 01 moved into it; §5's
  rank-nullity and (5.8) paragraphs tie back to it (spec in Part C). (3)
  Voice pass: restored the staged "I hope your first reaction… now look
  closer" after the opening demo; §4/§5 leads carry first-person judgment.
  Checks green (check-lesson 34/34, tag balance, 64 tests, all pages 200).
- 2026-12-12 (IK as mathematics, user directive: "the IK part is very
  engineering, I want the basic mathematical knowledge"): §5 rewritten as a
  derivation chain with the standard concepts named — Taylor expansion (why a
  jacobian exists and why small steps linearize IK), underdetermined systems,
  Tikhonov regularization / ridge regression (the objective (5.4) now stands
  alone), gradient-of-a-convex-quadratic ⇒ regularized normal equations
  (5.5), SVD singular-direction filtering (5.6) showing where σ/(σ²+λ²) and
  the pseudoinverse come from, rank–nullity ⇒ the 1-D null space and the
  orthogonal projector (5.7). Equations renumbered (5.1)–(5.9); all internal
  cross-references updated (map recorded in Part C §5). Checks green.
- 2026-12-12 (FK→IK arc + minimal prose, user directive: "starting from
  forward kinematics … then inverse kinematics … just the equations, too
  much"): page restructured around the two questions; Motivation section
  dissolved into the header (framing + demo 05 + one paragraph + pipeline
  SVG); Targets section folded into the IK lead (id s4 kept on that
  paragraph); ALL body boxes removed (Idea, Definition, both Examples,
  Try-its, Note) — each reduced to one sentence beside its equation; numbered
  h3s removed; §6 renamed "Stability of the loop"; §3 equations reordered FK
  first ((3.1) chain FK; (3.2)–(3.4) quaternions) — safe because only (5.1),
  (7.1), (7.2) are cited by demo pages; appendix cross-references updated
  (quat.py ↔ (3.2)–(3.4), chain.js ↔ (3.1),(5.3), #s4 → #s5, "Motivation" →
  "the opening demo"); exercises tightened to 1–2 lines. Page: 737 lines
  (from 905). Checks green (check-lesson 34/34, tag balance, 64 tests,
  lesson 200). Part C rewritten; the FK→IK + minimal-prose rule recorded at
  the top of Part C.
- 2026-12-12 (algorithm-only remake, user directive: "way too long, no code
  stuff, just the algorithm, as clean as possible"): Part C rewritten to the
  new page structure. Deleted from the visible page: §0 map, §1 environment,
  §2 robot-model section (its K1 facts folded into Motivation/§3 intros, the
  measured pronation fact into §5), the Goals section, §8.1/8.4
  (headset-page/server subsections — concepts kept: 72 Hz stream,
  latest-only, watchdog moved to §9 table), §9 driver subsections and
  hardware boxes, §11 entirely, every *Try it* box containing a command, and
  every file path / flag / API name in body text. Eq (11.1) One-Euro moved
  into §8; exercises cut 8 → 5 (dropped gripper/XRoboToolkit/real-driver
  bring-up) and de-coded; references gained the Casiez 1€ citation. All
  repo content now lives in the collapsed Appendix (3 `<details>` blocks),
  which carries the 34 tracked paths for `check-lesson`. Section ids and
  equation numbers preserved (demo pages cite them); displayed headings
  unnumbered. Page: 905 lines; checks green (check-lesson 34/34, tag balance,
  64 tests).
- 2026-12-12 (style remake, user directive): studied
  underactuated.csail.mit.edu/intro.html first-hand and rewrote Part A as a
  learned style profile (chapter shape, voice, in/out rules). Remade the
  lesson to match: framing paragraphs stating the thesis (track, don't solve)
  directly under the title; a **Motivation** section with the contrast pair
  (calibrated mocap rigs vs the clutch), a live demo with a "watch it now"
  command and a staged "now take a second look" (the lag IS the method); a
  **common theme** section (cubes as the one interface; nothing ever jumps);
  **Goals for these notes** with a confession paragraph; a formal
  `.box.def` **Definition (an underactuated task)** replacing the DoF-budget
  box (rank J = m), with a discussion paragraph; war-story pitfalls retitled
  **Example: … (measured)** with conclusion sentences; §10 renamed Exercises
  and references; §0 reframed as "the companion code".
- 2026-12-12 (mirror mode, user directive): the webcam page is a MIRROR — the
  in-page robot faces the viewer (RobotView default orbit theta = π/2, camera
  on the robot's +x side, all 3D pages), your right hand drives the arm on the
  same screen side (robot's left), left-right motion sign-flipped, depth
  unchanged (hand toward camera = robot hand toward you). The bridge stream
  to Python stays unmirrored — a real robot is driven from behind. Pixel-
  verified: robot renders face-on, red (left-arm) target on screen right.
- 2026-12-12 (later): pixel-verified (headless Chrome canvas capture) that the
  webcam page renders camera-left / real-robot-right side by side. Fixes:
  `[hidden] { display: none !important }` in web/style.css (the `.chip`
  display rule was overriding the `hidden` attribute, leaking the bridge chip
  onto the plain web); serve-web now sends `Cache-Control: no-cache` so
  students never see stale JS after the site updates.
- 2026-12-12: studied https://php-parkour.github.io (reference the user set for
  "interactive demo" quality). Their stack: a static GitHub Pages site whose
  demo is an `<iframe>` onto a Vite-built page running **MuJoCo compiled to
  WebAssembly** (physics in-browser, loads MJCF + meshes), **three.js** for
  rendering, and **onnxruntime-web** running `policy.onnx` in the browser.
  Our adaptation (our sim is kinematic by design, so WASM physics adds
  nothing pedagogically — the visible gap was rendering): `export-chain` now
  also measures the robot's **visual meshes** out of the MuJoCo model into
  `web/chains/{robot}_visual.json` + `{robot}_meshes.bin` (float32 verts +
  uint32 faces per unique mesh; arm parts stored relative to their chain
  joint frame; self-checked against MuJoCo ≤ 10⁻⁹ m), and
  `web/js/robotview.js` gained `loadMeshes()` — pages 03/04/05 now render
  the real K1 body re-posed every frame by the same chain FK, falling back
  to the teaching skeleton when the export is absent. Demo style target:
  php-parkour-consistent (real robot, static hosting, no local dependency).

- 2026-12-11: created this file. Restyled the lesson Underactuated-fashion:
  numbered MathML equations (3.1–11.1), four new SVG figures (planar FK,
  jacobian column, discrete stability, XR↔MJ frames), prose cut to the Part A
  text budget; demos embedded inline (01→§3, 02→§5, 03→§6, 04→§8);
  serve-web binds 127.0.0.1 (loopback only).
- 2026-12-11 (later): webcam page (04) is web-only by default — the sim-bridge
  button, chip and section are `hidden` and revealed ONLY when the page is
  served over https by the Python bridge (`location.protocol === "https:"`).
  On http/serve-web the page is purely camera → in-page robot; no mention of
  local tooling appears in its UI.
- 2026-12-11 (later): removed ALL code excerpts and code-level pitfall boxes
  from the lesson (user: formulas only, like Underactuated; only the two
  run-command blocks remain). Added `web/05-trajectory-tracking.html` — K1
  trajectory tracking fully in the browser — embedded in §7 and listed in the
  §11 and hub tables. Per-section specs in Part C are superseded where they
  mention code excerpts: replace each excerpt with one sentence of prose.
- 2026-12-13 (first K1 hardware session): the driver now speaks both Booster
  firmware generations — new firmware's `UpperBodyCustomControl` RPC, and on
  old firmware (our K1 answers 400 to unknown RPCs, `GetMode` still works)
  the arm-SDK per-motor `weight` blend on the same `rt/joint_ctrl` LowCmd
  (vendor cap 0.5, ramped in with the 2 s soft-start, faded to zero on
  disconnect). Takeover now also requires `GetMode` to report walking. §9's
  closing paragraph explains the two generations.
- 2026-12-13 (later, same session): `ChangeMode` hit RPC code 100 (1 s
  timeout — first RPC after Init racing DDS discovery); the driver now
  retries timed-out RPCs 5 × 1 s like the vendor's arm controller (timeouts
  only; answered errors such as 400 still raise / trigger the weight
  fallback). One parenthetical added to §9's takeover paragraph.
- 2026-12-13 (hardware verdict): single-joint probe proved the lab K1's
  firmware ignores rt/joint_ctrl entirely (0.000 rad in kWalking AND
  kPrepare, PARALLEL/SERIAL × mode 0/0x0A, weight up to 1.0) — both takeover
  mechanisms are unsupported on this vintage; a vendor firmware update is
  required for arm access. §9's takeover paragraph gained the "silent 0 %"
  parenthetical. The VR sending path was verified end-to-end the same day
  (headset → USB websocket → clutch → IK) via a dry-run session.
- 2026-12-13 (diagnostic correction): the earlier firmware-only verdict was
  too strong. The app reports lab K1 firmware `v1.2.1.9-release`.
  Read-only checks find fresh 22-motor state and a DDS reader on
  `rt/joint_ctrl`, but information RPCs still return 400. Add measured initial
  arm-response checks and DDS write-error handling, restrict fallback to 400,
  and protect shutdown from repeated Ctrl+C. The physical movement fix still
  needs compatible onboard arm control to be verified on the robot.
- 2026-12-13 (onboard inspection): SSH confirmed the installed v1.2.1.9-release
  and F1 mapped to ToDampingMode. The official API compatibility table gives
  v1.4.0.7 as the minimum for UpperBodyCustomControl. §9 now states that exact
  requirement and distinguishes robot firmware from the Python SDK version.

- 2026-12-15 (K1-only cleanup, user directive): remove the second robot model,
  scene, motor map, CLI selectors and browser dropdowns. `Robot()` uses K1;
  setup-assets installs it, export-chain measures its chain and meshes, and
  render-videos renders it directly. The real backend is `dryrun` or `k1`.
  Update README, contributor rules, the appendix, and tests together. Keep
  all real-robot safety gates and feedback/handback checks.

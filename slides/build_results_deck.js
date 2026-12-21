// Builds the results deck: the proposal's six slides (same text for motivation, gap and title)
// plus method, protocol and results slides. Every number on a slide is from RESULTS.md / LOG.md;
// figures are the PNGs the project's plotting scripts write under results/.
//
// Usage (from the repo root):
//   NODE_PATH=<dir with pptxgenjs> PPTX_SKILL_DIR=<pptx skill dir> node slides/build_results_deck.js <out.pptx>
// PPTX_SKILL_DIR is optional: if set, its scripts/apply_theme.js writes the deck's theme colours.
const path = require("path");
const pptxgen = require("pptxgenjs");

const ROOT = path.resolve(__dirname, "..");
const OUT = process.argv[2] || path.join(ROOT, "slides", "results_deck.pptx");
const fig = (p) => path.join(ROOT, p);

const THEME = {
  name: "Loopverify",
  headFontFace: "Arial",
  bodyFontFace: "Arial",
  colors: {
    dk1: "2B2A26", lt1: "FFFFFF", dk2: "726E68", lt2: "F6F0E0",
    accent1: "A3461B", accent2: "ECE2C9", accent3: "4E7A3A", accent4: "8A857B",
    accent5: "2B2A26", accent6: "D9CBA8", hlink: "A3461B", folHlink: "726E68",
  },
};
const HEX = { ink: "2B2A26", muted: "726E68", bg: "F6F0E0", card: "ECE2C9", rust: "A3461B", green: "4E7A3A", gray: "8A857B", line: "D9CBA8" };

const pres = new pptxgen();
pres.layout = "LAYOUT_WIDE"; // 13.333 x 7.5 in, same as the proposal deck
pres.theme = { headFontFace: THEME.headFontFace, bodyFontFace: THEME.bodyFontFace };
pres.title = "Uncertainty-Aware Loop-Closure Verification for Visual Graph SLAM: results";
const C = pres.SchemeColor;

const X0 = 0.85, W = 11.63, GAP = 0.3;

pres.defineSlideMaster({
  title: "LV_TITLE",
  background: { color: C.background2 },
  objects: [
    { placeholder: { options: { name: "eyebrow", type: "body", x: X0, y: 1.0, w: W, h: 0.35, fontSize: 12, color: C.accent1, charSpacing: 2, margin: 0, valign: "top" }, text: "" } },
    { placeholder: { options: { name: "title", type: "title", x: X0, y: 1.5, w: 10.5, h: 2.5, fontSize: 40, bold: true, color: C.text1, margin: 0, valign: "top", align: "left" }, text: "" } },
    { placeholder: { options: { name: "body", type: "body", x: X0, y: 4.35, w: 10.5, h: 1.2, fontSize: 18, color: C.text2, margin: 0, valign: "top" }, text: "" } },
  ],
});
pres.defineSlideMaster({
  title: "LV_CONTENT",
  background: { color: C.background2 },
  objects: [
    { placeholder: { options: { name: "eyebrow", type: "body", x: X0, y: 0.7, w: W, h: 0.3, fontSize: 12, color: C.accent1, charSpacing: 2, margin: 0, valign: "top" }, text: "" } },
    { placeholder: { options: { name: "title", type: "title", x: X0, y: 1.05, w: W, h: 0.75, fontSize: 30, bold: true, color: C.text1, margin: 0, valign: "top", align: "left" }, text: "" } },
  ],
  slideNumber: { x: 12.0, y: 6.95, w: 0.6, h: 0.3, fontSize: 10, color: C.text2, align: "right" },
});

function content(section, eyebrow, title) {
  const s = pres.addSlide({ masterName: "LV_CONTENT", sectionTitle: section });
  s.addText(eyebrow.toUpperCase(), { placeholder: "eyebrow" });
  s.addText(title, { placeholder: "title" });
  return s;
}

// A tinted rounded card with a rust heading, body text and an optional muted source line.
function card(s, x, y, w, h, head, body, cite, opts = {}) {
  s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x, y, w, h, rectRadius: 0.08, fill: { color: opts.fill || C.accent2 }, line: { type: "none" }, objectName: `card ${head}` });
  const runs = [{ text: head, options: { bold: true, color: C.accent1, fontSize: opts.headSize || 16, breakLine: true } },
                { text: body, options: { color: C.text1, fontSize: opts.bodySize || 14, breakLine: !!cite, paraSpaceBefore: 6 } }];
  if (cite) runs.push({ text: cite, options: { color: C.text2, fontSize: 12, paraSpaceBefore: 8 } });
  s.addText(runs, { x: x + 0.25, y: y + 0.22, w: w - 0.5, h: h - 0.4, valign: "top", margin: 0, isTextBox: true, objectName: `text ${head}` });
}

// Big number with a label under it.
function stat(s, x, y, w, value, label, color) {
  s.addText(value, { x, y, w, h: 0.75, fontSize: 36, bold: true, color: color || C.accent1, margin: 0, valign: "bottom", isTextBox: true, objectName: `stat ${value}` });
  s.addText(label, { x, y: y + 0.8, w, h: 0.75, fontSize: 14, color: C.text1, margin: 0, valign: "top", isTextBox: true, objectName: `label ${value}` });
}

// A figure on a white rounded card, scaled to the card's inner width.
function figure(s, file, x, y, w, aspect, alt) {
  const pad = 0.15, iw = w - 2 * pad, ih = iw / aspect;
  s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x, y, w, h: ih + 2 * pad, rectRadius: 0.08, fill: { color: C.background1 }, line: { type: "none" }, objectName: `figure card ${path.basename(file)}` });
  s.addImage({ path: fig(file), x: x + pad, y: y + pad, w: iw, h: ih, altText: alt, objectName: path.basename(file) });
  return y + ih + 2 * pad;
}

function caption(s, text, x, y, w) {
  s.addText(text, { x, y, w, h: 0.4, fontSize: 12, color: C.text2, margin: 0, valign: "top", isTextBox: true, objectName: "caption" });
}

// ---------------------------------------------------------------- 1. Title
pres.addSection({ title: "Background" });
{
  const s = pres.addSlide({ masterName: "LV_TITLE", sectionTitle: "Background" });
  s.addText("PROJECT RESULTS · ROBOTIC VISION", { placeholder: "eyebrow" });
  s.addText("Uncertainty-Aware Loop-Closure Verification for Visual Graph SLAM in Repetitive Environments", { placeholder: "title" });
  s.addText("Mustafa Avais · Reg. No. 2023564", { placeholder: "body" });
  s.addNotes("My project is about loop closure in visual SLAM, the step where a robot recognises a place it has visited before and uses that to correct drift. The idea was to make the check that accepts or rejects a loop aware of how uncertain the robot's own odometry is. I will recap the motivation and the gap from the proposal, then show what I built, how I tested it, and what held and what did not.");
}

// ---------------------------------------------------------------- 2-4. Proposal slides, text unchanged
{
  const s = content("Background", "Motivation", "A false loop closure can distort the whole map");
  const w = (W - 2 * GAP) / 3;
  card(s, X0, 2.2, w, 2.05, "Aliasing", "Look-alike places fool appearance-based retrieval, especially in repetitive environments.", "Cadena et al. (2016)");
  card(s, X0 + w + GAP, 2.2, w, 2.05, "Weak geometric checks", "Repeated patterns pass RANSAC inlier tests, so false loops get through.", "Yu et al. (2025)");
  card(s, X0 + 2 * (w + GAP), 2.2, w, 2.05, "Large errors", "On the Warehouse dataset, ORB-SLAM2 error was 15.50 m with false loops and 0.56 m with verification.", "Yu et al. (2025)");
  s.addNotes("One wrong loop can ruin the map. Graph SLAM corrects drift by adding loop constraints. If a loop is wrong, the optimizer pulls two unrelated places together and distorts the whole trajectory. Aliasing: places that look alike fool appearance-based retrieval. Cadena and colleagues identify this as one of the hardest front-end problems. It is worst in repetitive settings such as warehouses, corridors and multi-floor buildings. Weak geometric checks: the standard check counts RANSAC inliers between two images. Yu and colleagues report that repeated patterns pass this test, so false loops get through. Evidence: on the Warehouse dataset, ORB-SLAM2 had 15.50 m trajectory error with false loops and 0.56 m once loops were verified. That is the paper's number; I did not reproduce it. That dataset has no true revisits, so every accepted loop there is wrong.");
}
{
  const s = content("Background", "Gap in the literature", "Existing methods leave one gap");
  const w = (W - 2 * GAP) / 3;
  card(s, X0, 2.2, w, 2.05, "Robust back-ends", "They act after a loop is proposed and add computation.", "Cadena et al. (2016); Yu et al. (2025)");
  card(s, X0 + w + GAP, 2.2, w, 2.05, "Trajectory prior", "ROVER uses a fixed, strict threshold and is limited by odometry drift.", "Yu et al. (2025)");
  card(s, X0 + 2 * (w + GAP), 2.2, w, 2.05, "Uncertainty gating", "It prunes candidates but does not calibrate the verification decision.", "MASt3R-Fusion (2025)");
  s.addNotes("The existing approaches each leave something open. Robust back-ends, such as switchable constraints, RRR and graduated non-convexity, down-weight bad loops during optimization; they act after the loop has been proposed and add computation. ROVER (2025) adds a candidate loop to the pose graph, optimizes, and measures how much the trajectory changes: a true loop changes it gently, a false one violently. It uses a fixed, strict threshold, and the authors say it is limited by odometry drift and list an online uncertainty estimator as future work. Uncertainty gating elsewhere, such as MASt3R-Fusion, prunes candidates but does not calibrate the verification decision. So the gap is an adaptive, uncertainty-aware threshold for trajectory-based verification.");
}
{
  const s = content("Background", "Project title", "How the title follows from the literature");
  const w = (W - GAP) / 2;
  card(s, X0, 2.2, w, 1.75, "Uncertainty-aware", "Odometry uncertainty grows with distance, so it should shape trust in a loop.");
  card(s, X0 + w + GAP, 2.2, w, 1.75, "Loop-closure verification", "Verification is scarcely studied compared with retrieval.");
  card(s, X0, 4.25, w, 1.75, "Visual graph SLAM", "Pose graphs with ORB-SLAM2-style front-ends are the baseline.");
  card(s, X0 + w + GAP, 4.25, w, 1.75, "Repetitive environments", "Warehouses, corridors and multi-floor buildings cause aliasing.");
  s.addNotes("Uncertainty-aware: odometry uncertainty grows with distance travelled, so it should shape how much I trust a loop. Loop-closure verification: the literature has focused on retrieval; verification, which protects precision, is scarcely studied. Visual graph SLAM: a pose graph with an ORB-SLAM2 front-end is the baseline. Repetitive environments: warehouses, corridors and multi-floor buildings, where aliasing is worst and where ROVER was evaluated.");
}

// ---------------------------------------------------------------- 5. Approach as built
pres.addSection({ title: "Method" });
{
  const s = content("Method", "Approach", "What I built: three adaptive rules on top of ROVER");
  const w = (W - 3 * GAP) / 4;
  const items = [
    ["V0 · Baseline", "ROVER on stereo ORB-SLAM2: add the loop, optimise the pose graph, accept if the trajectory moves less than τ = 0.5."],
    ["V1 · Path length", "Allow more change after a longer path between the two keyframes: σ(L) = d₀·√L."],
    ["V2 · Fitted drift", "σ(L) = a·Lᵇ, fitted on validation odometry against ground truth."],
    ["V3 · Statistical gate", "Mahalanobis test of the loop residual against the drift covariance (χ², p = 0.99)."],
  ];
  items.forEach(([h, b], i) => card(s, X0 + i * (w + GAP), 2.2, w, 2.55, h, b));
  s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x: X0, y: 5.05, w: W, h: 1.45, rectRadius: 0.08, fill: { color: C.background1 }, line: { type: "none" }, objectName: "rule card" });
  s.addText([
    { text: "Adaptive rule for V1 and V2", options: { bold: true, color: C.accent1, fontSize: 16, breakLine: true } },
    { text: "accept if  (s − τ_floor) / σ(L)  ≤  γ", options: { fontSize: 22, bold: true, color: C.text1, breakLine: true, paraSpaceBefore: 4 } },
    { text: "s = ROVER score, L = path length between the loop's keyframes, τ_floor = 0.5; γ is tuned on validation data only.", options: { fontSize: 14, color: C.text2, paraSpaceBefore: 4 } },
  ], { x: X0 + 0.25, y: 5.2, w: W - 0.5, h: 1.2, margin: 0, valign: "top", isTextBox: true, objectName: "rule text" });
  s.addNotes("V0 is the baseline: ROVER inside ORB-SLAM2. It adds the candidate loop to the pose graph, optimises, and accepts it if the trajectory moves less than a fixed 0.5. V1 and V2 keep ROVER's score but divide it by how much drift we expect over the path between the two keyframes: V1 assumes a random walk, square root of path length, V2 uses a drift law fitted on validation data. V3 is the statistical gate from the proposal: a Mahalanobis test of the loop residual against the drift covariance. All thresholds are tuned on validation data only. The verifier runs inside ORB-SLAM2 in C++ and matches the Python reference on every test candidate.");
}

// ---------------------------------------------------------------- 6. Data and protocol
{
  const s = content("Method", "Data and protocol", "Tuned on validation data, reported once on test data");
  const w = 3.45, aw = (W - 3 * w) / 2;
  const xs = [X0, X0 + w + aw, X0 + 2 * (w + aw)];
  card(s, xs[0], 2.2, w, 3.6, "Validation", "Warehouse robot1: simulated (Isaac Sim), no revisits\nbuilding_day: real (FusionPortable), with revisits\nSynthetic validation seeds: Sphere2500 and Manhattan3500 with injected false loops", null, { bodySize: 14 });
  card(s, xs[1], 2.2, w, 3.6, "Fitted and tuned", "Drift model (d₀, a, b)\nThresholds γ and τ\nLabel tolerance: 2 m / 45°\nV3 measurement noise", null, { bodySize: 14 });
  card(s, xs[2], 2.2, w, 3.6, "Test", "Escalator: real (FusionPortable), 980 true and 109 false loop candidates\n5 synthetic test seeds per graph and drift level", null, { bodySize: 14 });
  [0, 1].forEach((i) => s.addShape(pres.shapes.LINE, { x: xs[i] + w + 0.12, y: 4.0, w: aw - 0.24, h: 0, line: { color: C.accent1, width: 2, endArrowType: "triangle" }, objectName: `arrow ${i}` }));
  caption(s, "Cross-floor and Hotel were dropped: neither is publicly released. No parameter was fitted on the test data.", X0, 6.15, W);
  s.addNotes("The rule from the start was: tune only on validation data and report once on separate test data. The real test sequence is Escalator from FusionPortable, with 980 true and 109 false loop candidates. Validation came from three places: Warehouse, which turned out to be simulated and has no revisits; building_day, a second real FusionPortable sequence with revisits, which I added later; and validation seeds of two synthetic pose graphs with injected false loops. Cross-floor and Hotel from the proposal are not publicly released, so I dropped them. The label tolerance, what counts as a true loop, was also chosen on building_day.");
}

// ---------------------------------------------------------------- 7. Hypotheses
pres.addSection({ title: "Results" });
{
  const s = content("Results", "Verdict", "One hypothesis held, one partly, one not");
  const rows = [
    ["Partly held", C.accent1, "H1 · More true loops at equal precision", "Yes on synthetic data at moderate drift. On the real test sequence the ranking is better, but no tuned operating point beats ROVER."],
    ["Not supported", C.text1, "H2 · The advantage grows with drift", "The gain peaks at moderate drift and disappears or reverses at the highest."],
    ["Held", C.accent3, "H3 · The adaptive gate adds little runtime", "The threshold adds less than 0.1 % to ROVER's 157 ms per candidate."],
  ];
  rows.forEach(([verdict, col, head, body], i) => {
    const y = 2.15 + i * 1.5;
    s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x: X0, y, w: W, h: 1.3, rectRadius: 0.08, fill: { color: C.accent2 }, line: { type: "none" }, objectName: `row ${i}` });
    s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x: X0 + 0.25, y: y + 0.4, w: 2.0, h: 0.5, rectRadius: 0.25, fill: { color: col }, line: { type: "none" }, objectName: `pill ${i}` });
    s.addText(verdict, { x: X0 + 0.25, y: y + 0.4, w: 2.0, h: 0.5, fontSize: 14, bold: true, color: C.background1, align: "center", valign: "middle", margin: 0, isTextBox: true, objectName: `pill text ${i}` });
    s.addText([{ text: head, options: { bold: true, fontSize: 16, color: C.accent1, breakLine: true } },
               { text: body, options: { fontSize: 14, color: C.text1, paraSpaceBefore: 4 } }],
      { x: X0 + 2.55, y: y + 0.15, w: W - 2.8, h: 1.0, valign: "middle", margin: 0, isTextBox: true, objectName: `row text ${i}` });
  });
  s.addNotes("Here is the short answer. H1, more true loops at the same precision: partly. It holds on synthetic data at moderate drift, and on real data the adaptive score ranks loops better, but no threshold tuned on validation data beat ROVER's own operating point on the real test sequence. H2, that the benefit grows with drift: not supported; it peaks at moderate drift and disappears at the highest. H3, little runtime cost: held. The next slides show the evidence for each.");
}

// ---------------------------------------------------------------- 8. E2 ranking
{
  const s = content("Results", "Real data · ranking", "On real data the adaptive score ranks loops better");
  stat(s, X0, 2.2, 3.2, "80% → 99%", "maximum recall at precision 1, ROVER → V2 (Escalator)");
  stat(s, X0, 4.0, 3.2, "21%", "of true loops accepted by ROVER at its fixed τ = 0.5, with no false ones");
  const bottom = figure(s, "results/m5/e2/fig_e2_escalator_pr.png", 4.45, 2.2, 8.03, 1575 / 660,
    "Precision-recall curves of V0 to V3 on Escalator. With same-pass matches left out, V1 and V2 keep precision 1 up to 98 percent recall, V0 up to 80 percent.");
  caption(s, "E2, Escalator test set, 980 true and 109 false candidates. Right panel: the project's label (same-pass matches left out).", 4.45, bottom + 0.15, 8.03);
  s.addNotes("This is the main positive result on real data. On Escalator, if you rank candidates by ROVER's score divided by the expected drift, you can accept 98 to 99 percent of true loops before the first false one, against 80 percent with ROVER's raw score. But at its fixed threshold of 0.5, ROVER accepts only 21 percent of true loops: after 130 to 235 metres of travel, true loops move the trajectory more than 0.5. The figure uses the 2 m / 30 degree label; at the validation-chosen 2 m / 45 degrees the numbers are identical to 0.1 point. One caveat: this ranking gain needs a label tolerance of at least 2 m and 30 degrees.");
}

// ---------------------------------------------------------------- 9. E2/E2b/E2c operating point
{
  const s = content("Results", "Real data · operating point", "But no tuned threshold beat ROVER on the test sequence");
  const bottom = figure(s, "results/m8/e2c/fig_e2c.png", X0, 2.1, W, 2000 / 680,
    "Bar charts of true loops accepted, false loops accepted and maximum recall for ROVER and V2 tuned on three validation sources.");
  s.addText("Warehouse drifts about 10× less than Escalator, so thresholds tuned there are far too loose. building_day has wrong loops that ROVER scores ≈ 0, which leaves no room to loosen (γ = 0).",
    { x: X0, y: bottom + 0.2, w: W, h: 0.7, fontSize: 14, color: C.text1, margin: 0, valign: "top", isTextBox: true, objectName: "takeaway" });
  s.addNotes("The ranking is better, but a verifier needs one threshold, and that threshold has to be tuned on validation data. Tuned on Warehouse, V2 accepts all true loops but also 108 of 109 false ones. Adding 600 injected false loops to Warehouse did not fix it: the problem is that Warehouse drifts about ten times less than Escalator. Tuned on building_day, a real sequence with revisits, the false acceptances disappear, but so does the gain: building_day contains wrong loops where camera and odometry both miss the same motion, ROVER scores them near zero, and the tuning rule then allows no loosening. V2 then gives exactly ROVER's 201 true and 0 false.");
}

// ---------------------------------------------------------------- 10. Synthetic E6, native chart
{
  const s = content("Results", "Synthetic pose graphs", "Tuned on realistic false loops, V2 wins at moderate drift");
  s.addChart(pres.charts.BAR, [
    { name: "Fixed threshold, tuned", labels: ["k = 0.01", "k = 0.03", "k = 0.1", "k = 0.3"], values: [100, 83.4, 59.6, 40.0] },
    { name: "V2", labels: ["k = 0.01", "k = 0.03", "k = 0.1", "k = 0.3"], values: [100, 93.8, 75.2, 39.8] },
  ], {
    x: X0, y: 2.1, w: 7.4, h: 4.5, barDir: "col", barGrouping: "clustered", barGapWidthPct: 60,
    chartColors: [HEX.gray, HEX.rust], showLegend: true, legendPos: "t", legendFontSize: 12, legendColor: HEX.ink, legendFontFace: "+mn-lt",
    showTitle: true, title: "Manhattan3500: true loops kept at the tuned threshold (%)", titleFontSize: 14, titleColor: HEX.ink, titleFontFace: "+mn-lt",
    showValue: true, dataLabelPosition: "outEnd", dataLabelFormatCode: "0", dataLabelFontSize: 12, dataLabelColor: HEX.ink, dataLabelFontFace: "+mn-lt",
    catAxisLabelColor: HEX.ink, catAxisLabelFontSize: 12, catAxisLabelFontFace: "+mn-lt", catAxisTitle: "odometry noise k (m/√m)", showCatAxisTitle: true, catAxisTitleColor: HEX.muted, catAxisTitleFontSize: 12,
    valAxisHidden: true, valAxisMinVal: 0, valAxisMaxVal: 110, valGridLine: { style: "none" }, catGridLine: { style: "none" },
    plotArea: { fill: { color: HEX.bg } }, objectName: "E6 chart",
  });
  stat(s, 8.75, 2.2, 3.7, "0 vs 0.8", "false loops accepted per 100 on Sphere2500 at k = 0.1 (V2 vs tuned fixed); both keep every true loop");
  stat(s, 8.75, 4.1, 3.7, "Gone at k = 0.3", "at the highest drift the tuned fixed threshold ranks as well or better (Sphere MR 95 vs 85)", C.text1);
  s.addNotes("To test the idea under control I used two standard pose-graph benchmarks and injected false loops that copy the offset of a real loop, so they look like perceptual aliasing. Thresholds were tuned on validation seeds and reported on five test seeds. At moderate drift V2 keeps clearly more true loops than a fixed threshold tuned the same way: 94 against 83 percent and 75 against 60 percent on Manhattan, with almost no false ones. On Sphere at k = 0.1 both keep every true loop, but the fixed threshold lets 0.8 false loops per 100 through and V2 none. At the highest drift the advantage is gone. Values are means over 5 test seeds.");
}

// ---------------------------------------------------------------- 11. E3 seeds
{
  const s = content("Results", "Drift stress test", "The gain does not grow with drift");
  const bottom = figure(s, "results/m8/e3_seeds/fig_e3_seeds.png", X0, 2.1, 7.9, 1500 / 600,
    "Left: maximum recall of V0, V1 and V2 on Escalator against added odometry noise. Right: per-seed gap between V2 and V0.");
  caption(s, "E3, Escalator with added odometry noise, 5 seeds per level.", X0, bottom + 0.15, 7.9);
  card(s, 9.05, 2.1, 3.43, 3.7, "V2 − V0, MR points", "k = 0: 18.7\nk = 0.01: 15.4 ± 10.7\nk = 0.02: 28.5 ± 24.3\nk = 0.05: 18.6 ± 20.2", "The spread over seeds is larger than any trend.");
  s.addNotes("H2 said the advantage should grow as drift grows. I added random-walk noise to the Escalator odometry at four levels, five seeds each, refitting the drift model on noisy validation data each time. V2 never falls behind V0 in any of the 15 noisy runs, but the gap does not grow: 19, 15, 29, 19 points, and the seed-to-seed spread is larger than any trend. Together with the synthetic result, H2 is not supported.");
}

// ---------------------------------------------------------------- 12. E4 + E5
{
  const s = content("Results", "Inside ORB-SLAM2", "No accuracy gain end to end, and no runtime cost");
  const bottom = figure(s, "results/m8/e4_repeat/fig_e4_repeat.png", X0, 2.1, 7.4, 1440 / 720,
    "Dot plot of trajectory error for six variants, five runs each. Variants that apply true loops average 4.31 to 4.35 m, those that reject them 4.02 to 4.10 m.");
  caption(s, "E4, 5 runs per variant; the verifier sits after ORB-SLAM2's own check, so only true loops reached it.", X0, bottom + 0.15, 7.4);
  stat(s, 8.6, 2.1, 3.88, "157 ms", "ROVER verification per candidate (median, one core)");
  stat(s, 8.6, 3.75, 3.88, "< 0.1 ms", "added by the adaptive threshold");
  stat(s, 8.6, 5.4, 3.88, "+0.28 m", "ATE when true loops are closed on Escalator (p = 1.6e-5)", C.text1);
  s.addNotes("Inside the full system the verifier sits after ORB-SLAM2's own geometric check. On Escalator every loop that got that far was true, so this experiment only measures the cost of rejecting good loops. With five runs per variant, the runs that close loops end about 0.28 m worse than those that reject them, and that difference is significant. The error comes from the escalator rides, where stereo ORB-SLAM2 without an IMU does not see the motion; loop closure cannot fix that. Runtime: ROVER's check takes 157 ms per candidate, and the adaptive threshold adds nothing measurable, so H3 holds.");
}

// ---------------------------------------------------------------- 13. V3
{
  const s = content("Results", "Statistical gate", "The Mahalanobis gate (V3) did not work");
  const w = (W - 2 * GAP) / 3;
  const items = [
    ["0% → 18%", "Escalator true loops kept: with the Warehouse drift model, then with building_day's drift and measurement noise"],
    ["97–98%", "true loops kept at low synthetic drift after adding a loop measurement-noise term (was 2–46%)"],
    ["8.8 per 100", "false loops still accepted at the highest synthetic drift (Manhattan, k = 0.3)"],
  ];
  items.forEach(([v, l], i) => {
    const x = X0 + i * (w + GAP);
    s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x, y: 2.2, w, h: 3.0, rectRadius: 0.08, fill: { color: C.accent2 }, line: { type: "none" }, objectName: `v3 card ${i}` });
    stat(s, x + 0.25, 2.45, w - 0.5, v, l, i === 1 ? C.accent3 : C.accent1);
  });
  caption(s, "Its covariance comes from a drift model, and no confidence level p from 0.9 to 0.9999 works across drift levels (E7).", X0, 5.5, W);
  s.addNotes("The statistical gate was the centre of the proposal, and it failed. Its covariance comes from the drift model, so on Escalator, where drift is far beyond anything in validation, it rejects every true loop; with building_day's model it keeps 18 percent. At low synthetic drift it rejected most true loops because it ignored the loop measurement's own noise; adding that term fixed it, 97 to 98 percent with no false ones. At the highest drift it still accepts 8.8 false loops per 100. No single confidence level works across drift levels.");
}

// ---------------------------------------------------------------- 14. Conclusions
pres.addSection({ title: "Conclusions" });
{
  const s = content("Conclusions", "Conclusions", "Adaptive thresholds help only under specific conditions");
  const w = (W - GAP) / 2;
  card(s, X0, 2.15, w, 1.95, "What worked", "Scaling ROVER's score by the expected drift ranks loops better on real and synthetic data, at no runtime cost.");
  card(s, X0 + w + GAP, 2.15, w, 1.95, "When it pays off", "Moderate drift, and validation data with realistic false loops and a drift scale like the test's.");
  card(s, X0, 4.35, w, 1.95, "Limits", "One real test sequence with revisits; stereo ORB-SLAM2 without IMU (ROVER used VINS-Fusion); one synthetic noise and false-loop model.");
  card(s, X0 + w + GAP, 4.35, w, 1.95, "Next step", "Tune and test on more real sequences that contain both revisits and look-alike places.");
  s.addNotes("To sum up. Normalising ROVER's score by the expected drift ranks loops better and costs nothing in runtime. But it only beats an equally tuned fixed threshold at moderate drift, when the validation data contains realistic false loops and drifts like the test data. It does not fix a badly drifting system, and tuning it on data without false loops makes it dangerously permissive. The main limits are one real test sequence, weaker odometry than ROVER's, and one synthetic noise model. The natural next step is more real sequences with both revisits and look-alike places, for tuning and testing. All code, configs, raw results and figures are in the public repository, and every number on these slides is traceable to LOG.md.");
}

(async () => {
  await pres.writeFile({ fileName: OUT });
  if (process.env.PPTX_SKILL_DIR) {
    const { applyTheme } = require(path.join(process.env.PPTX_SKILL_DIR, "scripts", "apply_theme.js"));
    await applyTheme(OUT, THEME);
  }
  console.log("wrote", OUT);
})();

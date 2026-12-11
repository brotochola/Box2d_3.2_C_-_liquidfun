// WeedJS physics harness runner: links crowd.c against one or more Weed builds of libbox2d.a and runs them in
// Node, alternating builds round by round (A B, B A, ...), so drift lands on both sides.
//
//   node wasm/tests/crowd_harness/run.mjs --build build_wasm_weed_ltofull [--build ../other/build_wasm_weed_ltofull]
//        [--rounds 4] [--bodies 38000] [--steps 600] [--warmup 120] [--workers 4] [--seed 2654435769]
//        [--orders 0,1,2] [--window 60] [--reorders 0,30,120,600] [--pairs 30,120,600] [--churn 100] [--per-step 1]
//
// --orders (WeedJS E-322): the walkers' creation orders to run with each build (crowd.c: 0 spawn order, 1 Morton order
// of the spawn places, 2 spawn order with the awake set shuffled); each build and order is an arm, alternated round by
// round like the builds.
// --reorders (WeedJS E-322): b2World_ReorderAwakeBodies every N steps (crowd.c's reorder argument: N > 0 timed apart
// from the step, N < 0 by the world setting inside the step, 0 never); each build, order and reorder is an arm. The
// deltas then compare meanWithReorderMs too (the step's mean with the reorders' own time added), and count the rounds
// each arm beat the first one on it.
// --pairs (WeedJS E-322): each run steps the crowd of --reorders' first value and its twin with the pair's reorder in
// the same process (crowd.c's pairReorder), so the machine's other work lands on both; each build, order and pair value
// is an arm, and each run is its own A/B. On a machine that other work shares, use this for any claim of a few percent.
// --churn (WeedJS E-322): walkers that fall asleep and wake before every step (crowd.c's churn), so the awake order keeps
// drifting as Predator's does.
// --per-step 1 (WeedJS E-322 pool): every measured step prints a line to stderr as it runs (crowd.c's perStep).
// The tail (WeedJS E-322 pool): each run also gives the measured steps' p99 and longest step, with and without the
// reorder called from outside added, and the reorder's longest occurrence; with a negative reorder value the reorder runs
// inside the step (where WeedJS runs it) and its own time comes from b2Profile.reorder.
// --weed 1 (WeedJS E-325): crowd.c's weed mode, the crowd made and stepped through the WeedJS glue (step_world, with its
// sleep paint and moved-body export): links wasm_wrapper.c and LiquidFun's sources of the build's checkout with the
// harness. The summary adds the glue's numbers (b2World_Step's own time, the glue's time around it, the paint's and the
// export's own times, moved bodies a step, bodies that fell asleep) and the weedHash of every run, which must be the same
// in every build that claims the same exports. --idle P and --fast K (weed mode): crowd.c's idle and fast.
//
// --build is a build folder of build_for_weed.bat (or the same CMake flags): it holds box2d/src/libbox2d.a,
// and the include folder is the box2d/include of the checkout around it. Needs emcc on PATH (emsdk_env).
// Prints every run's JSON line, then per build the median of the runs' mean step, of each b2Profile stage (ms;
// the Weed build times only collide, solve and sleepIslands) and the pose hashes, then each build's deltas against the first. A change
// that claims bit-identical results must give every build the same poseHash. Step times from a shared or busy
// machine are a screen, not a verdict: WeedJS decides physics changes in its owner scene and Predator gate.
import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
const args = process.argv.slice(2);
const builds = [];
const opt = { rounds: 4, bodies: 38000, steps: 600, warmup: 120, workers: 4, seed: 2654435769, window: 60, churn: 0, perStep: 0, weed: 0, idle: 0, fast: 0 };
let orders = [0];
let reorders = [0];
let pairs = [];
const list = (value) => String(value).split(',').map(Number);
for (let i = 0; i < args.length; i++) {
  // --per-step sets opt.perStep.
  const key = args[i].replace(/^--/, '').replace(/-([a-z])/g, (_, c) => c.toUpperCase());
  const value = args[++i];
  if (key === 'build') builds.push(path.resolve(value));
  else if (key === 'orders') orders = list(value);
  else if (key === 'reorders') reorders = list(value);
  else if (key === 'pairs') pairs = list(value);
  else if (key in opt) opt[key] = Number(value);
  else throw new Error(`unknown option --${key}`);
}
if (builds.length === 0) throw new Error('give at least one --build <folder>');

function link(build, index) {
  const lib = path.join(build, 'box2d', 'src', 'libbox2d.a');
  const include = path.join(build, '..', 'box2d', 'include');
  if (!fs.existsSync(lib)) throw new Error(`no ${lib}`);
  const out = path.join(build, 'crowd_harness');
  fs.mkdirSync(out, { recursive: true });
  const js = path.join(out, 'crowd.js');
  // Each build links the harness of its own checkout (a build from before an API the harness calls still links);
  // a build folder outside a checkout takes this one.
  const ownHarness = path.join(build, '..', 'wasm', 'tests', 'crowd_harness', 'crowd.c');
  const source = fs.existsSync(ownHarness) ? ownHarness : path.join(here, 'crowd.c');
  // Weed mode: the glue of the build's checkout (crowd.c includes wasm_wrapper.c) and LiquidFun beside it, built as the
  // release library is (NDEBUG: no asserts, whose handler the library leaves out).
  const checkout = path.join(build, '..');
  const liquidFun = path.join(checkout, 'box2d+liquidfun', 'src');
  const posePublish = path.join(checkout, 'box2d', 'src', 'pose_publish.c'); // none in a checkout from before W15
  const weed = opt.weed
    ? [
        '-DCROWD_WEED', '-DNDEBUG', '-I', path.join(checkout, 'box2d', 'src'), '-I', path.join(checkout, 'box2d+liquidfun', 'include'),
        ...fs.readdirSync(liquidFun).filter((name) => name.endsWith('.c')).map((name) => path.join(liquidFun, name)),
        ...(fs.existsSync(posePublish) ? [posePublish] : []),
      ]
    : [];
  // The library's own flags (wasm/CMakeLists.txt): its objects are LTO bitcode, so the link is -flto=full too.
  // A pair runs two worlds, each with its workers.
  execFileSync('emcc', [
    '-O3', '-flto=full', '-pthread', '-msimd128', '-msse2', '-ffast-math', '-fno-trapping-math',
    '-I', include, ...weed, source, lib,
    '-sENVIRONMENT=node', '-sEXIT_RUNTIME=1', `-sPTHREAD_POOL_SIZE=${2 * opt.workers}`,
    '-sINITIAL_MEMORY=1024MB', '-sALLOW_MEMORY_GROWTH=0', '-sSTACK_SIZE=1MB', '-sDEFAULT_PTHREAD_STACK_SIZE=1MB',
    '-o', js,
  ], { stdio: 'inherit' });
  console.error(`linked build ${index}: ${js}`);
  return js;
}

const programs = builds.map(link);
const arms = builds.flatMap((_, b) =>
  orders.flatMap((o) =>
    pairs.length > 0 ? pairs.map((p) => ({ b, o, r: reorders[0], p })) : reorders.map((r) => ({ b, o, r, p: 0 })),
  ),
);
const runs = arms.map(() => []);
for (let round = 0; round < opt.rounds; round++) {
  const sequence = arms.map((_, i) => i);
  if (round % 2 === 1) sequence.reverse();
  for (const a of sequence) {
    const { b, o, r, p } = arms[a];
    const line = execFileSync(process.execPath, [
      programs[b], String(opt.bodies), String(opt.steps), String(opt.warmup), String(opt.workers), String(opt.seed),
      String(o), String(opt.window), String(r), String(p), String(opt.churn), String(opt.perStep),
      String(opt.idle), String(opt.fast),
    ], { encoding: 'utf8', maxBuffer: 16 * 1024 * 1024, stdio: ['ignore', 'pipe', 'inherit'] }).trim().split('\n').pop();
    const result = JSON.parse(line);
    runs[a].push(result);
    console.log(JSON.stringify({ arm: a, build: b, round, ...result }));
  }
}

const median = (xs) => {
  const s = [...xs].sort((a, b) => a - b);
  return s.length % 2 ? s[(s.length - 1) / 2] : (s[s.length / 2 - 1] + s[s.length / 2]) / 2;
};
const fixed = (x) => Number(x.toFixed(4));

if (pairs.length > 0) {
  // Each run is its own A/B: the twin against the crowd beside it, in the same process and the same seconds.
  const pct = (x, y) => ((x - y) / y) * 100;
  for (const [a, list] of runs.entries()) {
    const deltas = list.map((r) => pct(r.pair.meanWithReorderMs, r.meanWithReorderMs));
    const stepDeltas = list.map((r) => pct(r.pair.meanMs, r.meanMs));
    const stagePct = Object.fromEntries(
      Object.keys(list[0].stages)
        .filter((s) => list[0].stages[s] >= 0.05)
        .map((s) => [s, fixed(median(list.map((r) => pct(r.pair.stages[s], r.stages[s]))))]),
    );
    console.log(JSON.stringify({
      pairSummary: a, build: arms[a].b, order: arms[a].o, reorder: arms[a].r, pairReorder: arms[a].p, churn: opt.churn,
      medianMeanMs: fixed(median(list.map((r) => r.meanMs))),
      medianPairMeanMs: fixed(median(list.map((r) => r.pair.meanMs))),
      medianPairReorderMs: fixed(median(list.map((r) => r.pair.reorderMeanMs))),
      medianPairReorderMaxMs: fixed(median(list.map((r) => r.pair.reorderMaxMs))),
      medianPairReorderPerCycleMs: fixed(median(list.map((r) => r.pair.reorderPerCycleMs ?? 0))),
      medianP99Ms: fixed(median(list.map((r) => r.p99WithReorderMs))),
      medianPairP99Ms: fixed(median(list.map((r) => r.pair.p99WithReorderMs))),
      medianMaxMs: fixed(median(list.map((r) => r.maxWithReorderMs))),
      medianPairMaxMs: fixed(median(list.map((r) => r.pair.maxWithReorderMs))),
      medianDeltaPct: fixed(median(stepDeltas)),
      medianDeltaWithReorderPct: fixed(median(deltas)),
      deltasWithReorderPct: deltas.map(fixed),
      roundsWon: `${deltas.filter((d) => d < 0).length}/${deltas.length}`,
      stagePct,
      poseHashSame: list.every((r) => r.poseHash === r.pair.poseHash),
      poseHashes: [...new Set(list.map((r) => r.poseHash))],
    }));
  }
  process.exit(0);
}

const stageNames = Object.keys(runs[0][0].stages);
const summary = runs.map((list, a) => ({
  arm: a,
  build: arms[a].b,
  order: arms[a].o,
  reorder: arms[a].r,
  folder: builds[arms[a].b],
  medianMeanMs: fixed(median(list.map((r) => r.meanMs))),
  medianMeanWithReorderMs: fixed(median(list.map((r) => r.meanWithReorderMs ?? r.meanMs))),
  medianReorderMs: fixed(median(list.map((r) => r.reorderMeanMs ?? 0))),
  medianReorderMaxMs: fixed(median(list.map((r) => r.reorderMaxMs ?? 0))),
  medianReorderPerCycleMs: fixed(median(list.map((r) => r.reorderPerCycleMs ?? 0))),
  medianP99Ms: fixed(median(list.map((r) => r.p99WithReorderMs ?? r.p95Ms))),
  medianMaxMs: fixed(median(list.map((r) => r.maxWithReorderMs ?? 0))),
  means: list.map((r) => r.meanMs),
  stages: Object.fromEntries(stageNames.map((k) => [k, fixed(median(list.map((r) => r.stages[k])))])),
  poseHashes: [...new Set(list.map((r) => r.poseHash))],
  windowMeans: (list[0].windowMeans || []).map((_, w) => fixed(median(list.map((r) => r.windowMeans[w])))),
  nearPairShare: fixed(median(list.map((r) => r.nearPairShare ?? 0))),
  medianIdDistance: median(list.map((r) => r.medianIdDistance ?? 0)),
  ...(opt.weed
    ? {
        weed: {
          b2StepMs: fixed(median(list.map((r) => r.b2StepMs))),
          wrapperMs: fixed(median(list.map((r) => r.wrapperMs))),
          paintMs: fixed(median(list.map((r) => r.paintMs))),
          exportMs: fixed(median(list.map((r) => r.exportMs))),
          movedMean: fixed(median(list.map((r) => r.movedMean))),
          fellAsleep: median(list.map((r) => r.fellAsleep)),
          weedHashes: [...new Set(list.map((r) => r.weedHash))],
        },
      }
    : {}),
}));
for (const s of summary) console.log(JSON.stringify({ summary: s }));
if (arms.length > 1) {
  const base = summary[0];
  const pct = (x, y) => Number((((x - y) / y) * 100).toFixed(2));
  for (const s of summary.slice(1)) {
    const same = s.poseHashes.length === 1 && base.poseHashes.length === 1 && s.poseHashes[0] === base.poseHashes[0];
    // Stages under 0.05 ms in the first build are left out: their percentages are noise.
    const stagePct = Object.fromEntries(
      stageNames.filter((k) => base.stages[k] >= 0.05).map((k) => [k, pct(s.stages[k], base.stages[k])]),
    );
    // Rounds this arm beat the first arm on the step's mean with the reorders' own time added.
    const roundsWon = runs[s.arm].filter((r, i) => (r.meanWithReorderMs ?? r.meanMs) < (runs[0][i].meanWithReorderMs ?? runs[0][i].meanMs)).length;
    const weedSame = opt.weed
      ? s.weed.weedHashes.length === 1 && base.weed.weedHashes.length === 1 && s.weed.weedHashes[0] === base.weed.weedHashes[0]
      : undefined;
    const weedDeltas = opt.weed
      ? {
          wrapperDeltaMs: fixed(s.weed.wrapperMs - base.weed.wrapperMs),
          b2StepDeltaPct: pct(s.weed.b2StepMs, base.weed.b2StepMs),
          weedHashSame: weedSame,
        }
      : {};
    console.log(JSON.stringify({
      versus: 0, arm: s.arm, build: s.build, order: s.order, reorder: s.reorder, ...weedDeltas,
      deltaPct: pct(s.medianMeanMs, base.medianMeanMs),
      deltaWithReorderPct: pct(s.medianMeanWithReorderMs, base.medianMeanWithReorderMs),
      roundsWon: `${roundsWon}/${runs[s.arm].length}`,
      poseHashSame: same, stagePct,
    }));
  }
}

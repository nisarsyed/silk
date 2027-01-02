// Runs silk away from the page's thread, so that scrolling and touch stay
// smooth even when a step is slow. silk.js starts it and talks to it.

const STEP_SLOW = 4; // ms at ease; pulled into folds, a step takes 3 to 4 times as long
const SIZES = [96, 64, 48, 32];
// The pins are gathered, so it hangs in folds. Meters; see web_create.
const CURTAIN = { width: 1.6, height: 1, gather: 0.93, fold: 0.018 };

const ready = (async () => {
  const response = await fetch(new URL('silk.wasm', import.meta.url));
  if (!response.ok) throw new Error(`silk.wasm: HTTP ${response.status}`);
  const compiled = await WebAssembly.compile(await response.arrayBuffer());
  const imports = {};
  for (const { module, name } of WebAssembly.Module.imports(compiled)) {
    (imports[module] ??= {})[name] = () => 0;
  }
  const instance = await WebAssembly.instantiate(compiled, imports);
  instance.exports._initialize?.();
  return instance.exports;
})();
ready.catch(() => {}); // reported by the first message that needs it

const floats = (silk, pointer, count) => new Float32Array(silk.memory.buffer, pointer, count);

// Hangs a new cloth. With `settle` it swings in first, so it is first seen
// at ease; with `auto` as well, it moves down to a size this device can step
// quickly.
function hang(silk, { cells, auto, wind, run, shape = CURTAIN, settle = true, lands = false }) {
  const { width, height, gather, fold } = shape;
  for (;;) {
    const rows = Math.max(1, Math.round((cells * height) / width));
    if (!silk.web_create(cells, rows, width, height, gather, fold, lands ? 1 : 0)) {
      throw new Error('Not enough memory.');
    }
    if (!settle) break;
    const smaller = auto ? SIZES.find((size) => size < cells) : undefined;
    let slow = false;
    for (let k = 0; k < 180 && !slow; k += 10) {
      const start = performance.now();
      silk.web_step(10, k < 90 ? 1.2 : wind * 0.55);
      // The first steps also pay for compiling the code.
      slow = smaller && k >= 20 && (performance.now() - start) / 10 > STEP_SLOW;
    }
    if (!slow) break;
    cells = smaller;
  }
  const positions = floats(silk, silk.web_positions(), 3 * silk.web_vertex_count()).slice();
  const pins = floats(silk, silk.web_pins(), 3 * silk.web_pin_count()).slice();
  postMessage(
    { type: 'hung', run, cells, columns: silk.web_columns(), positions, pins },
    [positions.buffer, pins.buffer],
  );
}

// Holds a sheet over the ball, or with `settle` lets it come to rest first.
function drop(silk, { cells, run, settle }) {
  if (!silk.web_ball_create(cells)) throw new Error('Not enough memory.');
  if (settle) silk.web_step(180, 0);
  const positions = floats(silk, silk.web_positions(), 3 * silk.web_vertex_count()).slice();
  const ball = floats(silk, silk.web_ball(), 3).slice();
  postMessage(
    { type: 'hung', run, columns: silk.web_columns(), positions, ball, radius: silk.web_ball_radius() },
    [positions.buffer],
  );
}

function step(silk, { winds, run, spare }) {
  const start = performance.now();
  for (const wind of winds) silk.web_step(1, wind);
  const ms = (performance.now() - start) / winds.length;
  const now = floats(silk, silk.web_positions(), 3 * silk.web_vertex_count());
  const positions = spare?.length === now.length ? spare : new Float32Array(now.length);
  positions.set(now);
  postMessage(
    {
      type: 'moved', run, positions, steps: winds.length, ms,
      speed: silk.web_speed(), top: silk.web_top(), ball: floats(silk, silk.web_ball(), 3).slice(),
    },
    [positions.buffer],
  );
}

// Times 60 steps of a fixed scene, or 88 for the heap to fold up in: 4, then a
// multiple of every group size, so that result codes compare across devices.
// Browsers round their clocks to as much as 1 ms, so steps are timed in groups
// long enough to measure.
async function time(silk, { cells, solver, scene, id }) {
  const number = { swing: 0, ball: 1, heap: 2 }[scene];
  if (!silk.web_bench_begin(cells, solver === 'global' ? 1 : 0, number)) {
    throw new Error('Not enough memory.');
  }
  let start = performance.now();
  silk.web_bench_step(4);
  const estimate = (performance.now() - start) / 4;
  const group = [1, 2, 4, 7, 14].find((size) => size * estimate >= 12) ?? 28;
  const times = [];
  for (let done = 4; done < (scene === 'heap' ? 88 : 60); done += group) {
    await new Promise((resolve) => setTimeout(resolve));
    start = performance.now();
    silk.web_bench_step(group);
    times.push((performance.now() - start) / group);
  }
  const hash = (silk.web_bench_hash() >>> 0).toString(16).padStart(8, '0');
  silk.web_bench_end();
  times.sort((a, b) => a - b);
  postMessage({
    type: 'timed', id,
    result: { cells, solver, scene, ms: times[times.length >> 1], worst: times.at(-1), hash },
  });
}

const actions = {
  hang,
  drop,
  step,
  time,
  grab: (silk, { at }) => silk.web_grab(...at),
  pull: (silk, { at }) => silk.web_grab_move(...at),
  release: (silk) => silk.web_release(),
  open: (silk) => silk.web_floor_open(),
  roll: (silk, { at }) => silk.web_ball_move(...at),
  pin: (silk, { pin }) => silk.web_pin_toggle(pin),
};

// WebKit can leave a message waiting for up to a second while a worker is
// idle, which stalls the cloth. A timer that runs while messages keep coming
// wakes it in time.
let timer = 0;
let heard = 0;
function stayAwake() {
  heard = performance.now();
  timer ||= setInterval(() => {
    if (performance.now() - heard < 2000) return;
    clearInterval(timer);
    timer = 0;
  }, 8);
}

onmessage = async ({ data }) => {
  stayAwake();
  try {
    await actions[data.type](await ready, data);
  } catch (error) {
    postMessage({ type: 'failed', id: data.id, message: error.message });
  }
};

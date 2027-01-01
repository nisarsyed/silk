// A sheet over a ball you can drag, drawn with WebGL 2. It needs silk.js,
// silk-worker.js and silk.wasm beside it.
//
//   import { mountBall } from './silk-ball.js';
//   const scene = await mountBall(canvas, { cells: 48 });
//
// Colors come from the page's CSS variables --cloth and --ball.

import {
  STEP, SURFACE, SHADOW_SIZE, SHADOW_FRAGMENT, grid, program, raycast, rgba,
  shadowMap, startWorker, texture,
} from './silk.js';

// The camera looks down a little, so that the floor shows. Meters.
const EYE = [0, 1.3, 3];
const LOOK_AT = [0, 0.45, 0];
const VIEW = [1.9, 1.5]; // what must stay visible around LOOK_AT
const BALL_REACH = { x: 0.6, low: 0.3, high: 0.95 };
const FINGER = 1.2; // a press this many radii from the ball still takes it
const REST_SPEED = 2e-3; // m/s
const REST_STEPS = 30;

const CAMERA = `
uniform mat3 u_turn; // rows: right, up, back
uniform vec2 u_scale;
uniform vec3 u_eye;
vec4 onScreen(vec3 p) {
  vec3 q = (p - u_eye) * u_turn;
  return vec4(q.xy * u_scale, (-q.z - 0.2) / 19.8 * 2.0 * -q.z + q.z, -q.z);
}`;

// The light, and the box it sees: 3 m wide, 4 m deep.
const LIGHT = `
const vec3 LIGHT = vec3(-0.4364, 0.7638, 0.4755);
vec3 inLight(vec3 p) {
  vec3 right = normalize(cross(vec3(0.0, 1.0, 0.0), LIGHT));
  vec3 up = cross(LIGHT, right);
  p.y -= 0.35;
  return vec3(dot(p, right) / 1.5, dot(p, up) / 1.5, -dot(p, LIGHT) / 2.0);
}`;

const SHADE = `#version 300 es
precision highp float;
precision highp sampler2DShadow;
uniform sampler2DShadow u_shadow;
uniform vec3 u_eye;
out vec4 o_color;
${LIGHT}
// Share of the light that reaches p, over a disk of the shadow map.
float lit(vec3 p, float radius, float bias) {
  vec3 q = inLight(p) * 0.5 + 0.5;
  if (any(lessThan(q.xy, vec2(0.02))) || any(greaterThan(q.xy, vec2(0.98)))) return 1.0;
  // The samples turn from pixel to pixel, which hides that they are few.
  float noise = fract(52.9829 * fract(dot(gl_FragCoord.xy, vec2(0.06711, 0.00584))));
  float sum = 0.0;
  for (int k = 0; k < 16; k++) {
    float r = sqrt((float(k) + 0.5) / 16.0) * radius, a = float(k) * 2.39996 + noise * 6.28318;
    sum += texture(u_shadow, vec3(q.xy + r * vec2(cos(a), sin(a)), q.z - bias));
  }
  return sum / 16.0;
}
vec3 shown(vec3 color) { return pow(color / (1.0 + 0.12 * color), vec3(1.0 / 2.2)); }`;

const CLOTH_VERTEX = `${SURFACE}
${CAMERA}
out vec3 v_position;
out vec3 v_across;
out vec3 v_down;
out vec2 v_uv;
void main() {
  surface(v_position, v_across, v_down);
  gl_Position = onScreen(v_position);
  v_uv = a_uv;
}`;

const CLOTH_FRAGMENT = `${SHADE}
uniform vec3 u_cloth; // linear
in vec3 v_position;
in vec3 v_across;
in vec3 v_down;
in vec2 v_uv;
void main() {
  vec3 eye = normalize(u_eye - v_position);
  vec3 n = normalize(cross(v_down, v_across));
  if (dot(n, eye) < 0.0) n = -n;
  float facing = dot(n, LIGHT);
  float light = lit(v_position + n * (facing < 0.0 ? -0.008 : 0.008), 0.004, 0.003);
  float front = max(0.0, (facing + 0.1) / 1.1) * light;
  float through = max(0.0, -facing) * light;
  float grazing = 1.0 - max(0.0, dot(n, eye));
  // A woven check, which shows how the cloth slides and stretches.
  vec2 at = v_uv * 10.0, wide = fwidth(at);
  vec2 band = smoothstep(-wide, wide, abs(fract(at) - 0.5) - 0.25);
  vec3 base = mix(u_cloth, vec3(0.66), 0.5 * (band.x + band.y));
  float shine = pow(max(0.0, dot(n, normalize(LIGHT + eye))), 24.0);
  o_color = vec4(shown(base * (0.17 + 0.07 * n.y + 1.05 * front)
    + base * u_cloth * 0.9 * through + 0.05 * shine * light
    + u_cloth * 0.3 * grazing * grazing * grazing), 1.0);
}`;

const BALL_VERTEX = `#version 300 es
${CAMERA}
uniform vec4 u_ball; // center, radius
in vec2 a_uv;
out vec3 v_normal;
void main() {
  float a = a_uv.x * 6.28318531, b = a_uv.y * 3.14159265;
  v_normal = vec3(sin(b) * cos(a), cos(b), sin(b) * sin(a));
  gl_Position = onScreen(u_ball.xyz + u_ball.w * v_normal);
}`;

const BALL_FRAGMENT = `${SHADE}
uniform vec4 u_ball;
uniform vec3 u_color; // linear
in vec3 v_normal;
void main() {
  vec3 n = normalize(v_normal), p = u_ball.xyz + u_ball.w * n;
  vec3 eye = normalize(u_eye - p);
  float front = max(0.0, dot(n, LIGHT)) * lit(p + 0.01 * n, 0.004, 0.003);
  float shine = pow(max(0.0, dot(n, normalize(LIGHT + eye))), 60.0);
  o_color = vec4(shown(u_color * (0.3 + 0.1 * n.y + 0.95 * front) + 0.25 * shine * front), 1.0);
}`;

const CLOTH_CASTER = `${SURFACE}
${LIGHT}
void main() {
  vec3 p, across, down;
  surface(p, across, down);
  gl_Position = vec4(inLight(p), 1.0);
}`;

const BALL_CASTER = `#version 300 es
${LIGHT}
uniform vec4 u_ball;
in vec2 a_uv;
void main() {
  float a = a_uv.x * 6.28318531, b = a_uv.y * 3.14159265;
  vec3 n = vec3(sin(b) * cos(a), cos(b), sin(b) * sin(a));
  gl_Position = vec4(inLight(u_ball.xyz + u_ball.w * n), 1.0);
}`;

const FLOOR_VERTEX = `#version 300 es
${CAMERA}
out vec3 v_position;
void main() {
  v_position = vec3(gl_VertexID % 2 == 0 ? -2.5 : 2.5, 0.0, gl_VertexID < 2 ? -2.5 : 2.0);
  gl_Position = onScreen(v_position);
}`;

const FLOOR_FRAGMENT = `${SHADE}
uniform vec4 u_floor; // light on a dark page, and how dark the shadow is
in vec3 v_position;
void main() {
  float fade = exp(-1.1 * dot(v_position.xz, v_position.xz));
  float blocked = 1.0 - lit(v_position, 0.014, 0.004);
  vec3 light = u_floor.rgb * fade * (1.0 - 0.85 * blocked);
  o_color = vec4(light, max(max(light.r, max(light.g, light.b)), u_floor.a * blocked * min(1.0, 2.0 * fade)));
}`;

const linear = (color) => color.slice(0, 3).map((c) => c ** 2.2);
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const unit = (a) => a.map((c) => c / Math.hypot(...a));
const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0],
];
const clamp = (x, low, high) => Math.min(high, Math.max(low, x));

const BACK = unit(EYE.map((c, k) => c - LOOK_AT[k]));
const RIGHT = unit(cross([0, 1, 0], BACK));
const UP = cross(BACK, RIGHT);
const DISTANCE = Math.hypot(...EYE.map((c, k) => c - LOOK_AT[k]));

// options: cells, the sheet's points along each edge, less one.
export async function mountBall(canvas, options = {}) {
  const gl = canvas.getContext('webgl2', { alpha: true, antialias: true });
  if (!gl) throw new Error('This browser has no WebGL 2.');
  const calm = matchMedia('(prefers-reduced-motion: reduce)').matches;
  const state = {
    cells: options.cells ?? 48,
    debt: 0, last: 0, pace: STEP, still: 0, frame: 0, visible: true,
    pointer: null, // { id, ball, offset, z }
    run: 0, busy: false, spare: null,
  };
  // The picture lies between two states; `ahead` is the one after them.
  let cloth; // { columns, rows, from, to, span, ahead, drawn, ballFrom, ballTo, ball }
  const stats = { steps: [], frames: [] };
  let resources;
  let colors;
  let dropped;

  const keep = (list, value) => {
    list.push(value);
    if (list.length > 240) list.shift();
  };

  const worker = startWorker();
  worker.onmessage = ({ data }) => {
    if (data.type === 'failed') { dropped?.reject(new Error(data.message)); return; }
    if (data.run !== state.run) return;
    state.busy = false;
    if (data.type === 'hung') {
      cloth = {
        columns: data.columns, rows: data.columns, radius: data.radius,
        from: data.positions, to: data.positions, span: STEP, ahead: null,
        drawn: data.positions.slice(),
        ballFrom: data.ball, ballTo: data.ball, ball: [...data.ball],
      };
      Object.assign(state, { spare: null, debt: 0 });
      stats.steps.length = stats.frames.length = 0;
      if (resources) uploadPoints();
      dropped.resolve();
      wake();
    } else {
      cloth.ahead = data;
      keep(stats.steps, data.ms);
    }
  };
  worker.onerror = (event) => dropped?.reject(new Error(event.message || 'the solver could not start'));

  function drop() {
    state.pointer = null;
    state.run++;
    const done = new Promise((resolve, reject) => { dropped = { resolve, reject }; });
    worker.postMessage({ type: 'drop', run: state.run, cells: state.cells, settle: calm });
    return done;
  }

  function readColors() {
    const style = getComputedStyle(document.documentElement);
    const get = (name, fallback) => rgba(style.getPropertyValue(name).trim() || fallback);
    const page = rgba(getComputedStyle(document.body).backgroundColor);
    const dark = page[3] > 0.5 && 0.3 * page[0] + 0.6 * page[1] + 0.1 * page[2] < 0.35;
    colors = {
      cloth: linear(get('--cloth', '#2f6f92')),
      ball: linear(get('--ball', '#d9774f')),
      floor: dark ? [0.15, 0.17, 0.19, 0] : [0, 0, 0, 0.28],
    };
  }

  function mesh(owners, across, aspect) {
    const { uvs, indices } = grid(across, aspect);
    const [points, order] = [gl.createBuffer(), gl.createBuffer()];
    const arrays = owners.map((owner) => {
      const array = gl.createVertexArray();
      gl.bindVertexArray(array);
      gl.bindBuffer(gl.ARRAY_BUFFER, points);
      const at = gl.getAttribLocation(owner.program, 'a_uv');
      gl.enableVertexAttribArray(at);
      gl.vertexAttribPointer(at, 2, gl.FLOAT, false, 0, 0);
      gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, order);
      return array;
    });
    gl.bufferData(gl.ARRAY_BUFFER, uvs, gl.STATIC_DRAW);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, indices, gl.STATIC_DRAW);
    gl.bindVertexArray(null);
    return { arrays, count: indices.length };
  }

  // Everything that lives on the GPU; again after a lost context.
  function createResources() {
    const made = {
      cloth: program(gl, CLOTH_VERTEX, CLOTH_FRAGMENT),
      ball: program(gl, BALL_VERTEX, BALL_FRAGMENT),
      floor: program(gl, FLOOR_VERTEX, FLOOR_FRAGMENT),
      clothCaster: program(gl, CLOTH_CASTER, SHADOW_FRAGMENT),
      ballCaster: program(gl, BALL_CASTER, SHADOW_FRAGMENT),
      empty: gl.createVertexArray(),
      points: null,
    };
    made.sheet = mesh([made.cloth, made.clothCaster], 160, 1);
    made.globe = mesh([made.ball, made.ballCaster], 64, 0.5);
    Object.assign(made, shadowMap(gl));
    resources = made;
    uploadPoints();
  }

  function uploadPoints() {
    gl.deleteTexture(resources.points);
    resources.points = texture(gl, gl.NEAREST, gl.NEAREST);
    gl.texStorage2D(gl.TEXTURE_2D, 1, gl.RGB32F, cloth.columns, cloth.rows);
  }

  function scale() {
    const aspect = canvas.clientWidth / canvas.clientHeight;
    const s = Math.min((2 * DISTANCE) / VIEW[1], (2 * DISTANCE * aspect) / VIEW[0]);
    return [s / aspect, s];
  }

  function bind(slot, what) {
    gl.activeTexture(gl.TEXTURE0 + slot);
    gl.bindTexture(gl.TEXTURE_2D, what);
  }

  function use({ program: p, at }) {
    gl.useProgram(p);
    if (at.points) gl.uniform1i(at.points, 0);
    if (at.shadow) gl.uniform1i(at.shadow, 1);
    if (at.turn) gl.uniformMatrix3fv(at.turn, false, [...RIGHT, ...UP, ...BACK]);
    if (at.scale) gl.uniform2fv(at.scale, scale());
    if (at.eye) gl.uniform3fv(at.eye, EYE);
    if (at.ball) gl.uniform4f(at.ball, ...cloth.ball, cloth.radius);
    return at;
  }

  function drawMesh({ arrays, count }, which) {
    gl.bindVertexArray(arrays[which]);
    gl.drawElements(gl.TRIANGLES, count, gl.UNSIGNED_INT, 0);
  }

  function draw() {
    if (!resources || gl.isContextLost()) return;
    const ratio = Math.min(2, devicePixelRatio || 1);
    const width = Math.max(1, Math.round(canvas.clientWidth * ratio));
    const height = Math.max(1, Math.round(canvas.clientHeight * ratio));
    if (canvas.width !== width || canvas.height !== height) Object.assign(canvas, { width, height });
    bind(0, resources.points);
    gl.texSubImage2D(gl.TEXTURE_2D, 0, 0, 0, cloth.columns, cloth.rows, gl.RGB, gl.FLOAT, cloth.drawn);

    // What the light sees. The map must not be bound while it is drawn to.
    bind(1, null);
    gl.bindFramebuffer(gl.FRAMEBUFFER, resources.target);
    gl.viewport(0, 0, SHADOW_SIZE, SHADOW_SIZE);
    gl.enable(gl.DEPTH_TEST);
    gl.disable(gl.BLEND);
    gl.clear(gl.DEPTH_BUFFER_BIT);
    use(resources.clothCaster);
    drawMesh(resources.sheet, 1);
    use(resources.ballCaster);
    drawMesh(resources.globe, 1);

    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.viewport(0, 0, width, height);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    bind(1, resources.map);
    gl.uniform3fv(use(resources.cloth).cloth, colors.cloth);
    drawMesh(resources.sheet, 0);
    gl.uniform3fv(use(resources.ball).color, colors.ball);
    drawMesh(resources.globe, 0);
    gl.uniform4fv(use(resources.floor).floor, colors.floor);
    gl.bindVertexArray(resources.empty);
    gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
    gl.bindVertexArray(null);
  }

  // Asks for the next state: one step, or more when frames come slowly.
  function request() {
    if (state.busy || cloth.ahead) return;
    const steps = clamp(Math.round(state.pace / STEP), 1, 3);
    const { spare } = state;
    Object.assign(state, { busy: true, spare: null });
    worker.postMessage(
      { type: 'step', run: state.run, winds: new Array(steps).fill(0), spare },
      spare ? [spare.buffer] : [],
    );
  }

  function advance() {
    const { ahead } = cloth;
    if (cloth.from !== cloth.to) state.spare = cloth.from;
    state.debt -= cloth.span;
    Object.assign(cloth, {
      from: cloth.to, to: ahead.positions, ballFrom: cloth.ballTo, ballTo: ahead.ball,
      span: ahead.steps * STEP, ahead: null,
    });
    state.still = state.pointer || ahead.speed > REST_SPEED ? 0 : state.still + ahead.steps;
  }

  function tick(now) {
    state.frame = 0;
    if (!state.visible || document.hidden) return;
    if (state.last) {
      const passed = (now - state.last) / 1000;
      keep(stats.frames, 1000 * passed);
      state.pace += 0.1 * (Math.min(passed, 0.1) - state.pace);
      state.debt += passed;
    }
    state.last = now;
    if (state.debt >= cloth.span && cloth.ahead) advance();
    // A solver that falls behind slows the scene down instead of skipping.
    state.debt = Math.min(state.debt, cloth.span);
    request();
    const alpha = state.debt / cloth.span;
    const { from, to, drawn, ballFrom, ballTo, ball } = cloth;
    for (let i = 0; i < drawn.length; i++) drawn[i] = from[i] + alpha * (to[i] - from[i]);
    for (let i = 0; i < 3; i++) ball[i] = ballFrom[i] + alpha * (ballTo[i] - ballFrom[i]);
    draw();
    if (state.still < REST_STEPS) state.frame ||= requestAnimationFrame(tick);
    else state.last = 0; // sleeps until something wakes it
  }

  function wake() {
    state.still = 0;
    if (!state.frame) state.last = 0;
    if (cloth) state.frame ||= requestAnimationFrame(tick);
  }

  // The direction through a point of the page, with a z of -1, and where it
  // meets depth z.
  function ray(event) {
    const box = canvas.getBoundingClientRect();
    const [sx, sy] = scale();
    const a = ((event.clientX - box.left) / box.width * 2 - 1) / sx;
    const b = (1 - (event.clientY - box.top) / box.height * 2) / sy;
    const way = RIGHT.map((c, k) => a * c + b * UP[k] - BACK[k]);
    const [x, y] = [way[0] / -way[2], way[1] / -way[2]];
    return { x, y, at: (z) => [EYE[0] + x * (EYE[2] - z), EYE[1] + y * (EYE[2] - z), z] };
  }

  // What a press here takes hold of: the ball, also through the cloth on it,
  // or else the cloth.
  function target(event) {
    const r = ray(event);
    const way = unit([r.x, r.y, -1]);
    const to = cloth.ball.map((c, k) => c - EYE[k]);
    const along = dot(to, way);
    if (dot(to, to) - along * along < (FINGER * cloth.radius) ** 2) {
      const [x, y] = r.at(cloth.ball[2]);
      return { ball: true, offset: [cloth.ball[0] - x, cloth.ball[1] - y] };
    }
    const distance = raycast(cloth, EYE[1], EYE[2], r.x, r.y);
    return distance < 0 ? null : { ball: false, point: r.at(EYE[2] - distance) };
  }

  try {
    await drop();
    readColors();
    createResources();
  } catch (error) {
    worker.terminate();
    throw error;
  }

  const listeners = new AbortController();
  const on = (node, type, handler, extra) => node.addEventListener(
    type, handler, { signal: listeners.signal, ...extra },
  );
  on(canvas, 'pointerdown', (event) => {
    if (state.pointer || event.button > 0) return;
    const held = target(event);
    if (!held) return;
    state.pointer = { id: event.pointerId, ...held };
    if (!held.ball) worker.postMessage({ type: 'grab', at: held.point });
    canvas.setPointerCapture(event.pointerId);
    canvas.style.cursor = 'grabbing';
    wake();
  });
  on(canvas, 'pointermove', (event) => {
    const held = state.pointer;
    if (!held) {
      if (event.pointerType === 'mouse') canvas.style.cursor = target(event) ? 'grab' : '';
      return;
    }
    if (held.id !== event.pointerId) return;
    if (held.ball) {
      const [x, y, z] = ray(event).at(cloth.ball[2]);
      worker.postMessage({ type: 'roll', at: [
        clamp(x + held.offset[0], -BALL_REACH.x, BALL_REACH.x),
        clamp(y + held.offset[1], BALL_REACH.low, BALL_REACH.high), z] });
    } else {
      const [x, y, z] = ray(event).at(held.point[2]);
      worker.postMessage({ type: 'pull', at: [clamp(x, -1, 1), clamp(y, 0.02, 1.3), z] });
    }
    wake();
  });
  const end = (event) => {
    if (state.pointer?.id !== event.pointerId) return;
    if (!state.pointer.ball) worker.postMessage({ type: 'release' });
    state.pointer = null;
    canvas.style.cursor = '';
    wake();
  };
  on(canvas, 'pointerup', end);
  on(canvas, 'pointercancel', end);
  // Touching the ball or cloth plays with it; touching beside it scrolls.
  on(canvas, 'touchstart', (event) => {
    if (state.pointer || target(event.changedTouches[0])) event.preventDefault();
  }, { passive: false });
  on(canvas, 'webglcontextlost', (event) => { event.preventDefault(); resources = null; });
  on(canvas, 'webglcontextrestored', () => { createResources(); wake(); });
  on(document, 'visibilitychange', wake);
  const seen = new IntersectionObserver(([entry]) => {
    state.visible = entry.isIntersecting;
    if (state.visible) wake();
  });
  const resized = new ResizeObserver(wake);
  const themed = new MutationObserver(() => { readColors(); wake(); });
  seen.observe(canvas);
  resized.observe(canvas);
  themed.observe(document.documentElement, { attributeFilter: ['data-theme', 'class'] });

  return {
    stats,
    get asleep() { return !state.frame; },
    // Resolves once the new sheet is in the air.
    resize(cells) { state.cells = cells; return drop(); },
    reset: drop,
    destroy() {
      listeners.abort();
      for (const observer of [seen, resized, themed]) observer.disconnect();
      cancelAnimationFrame(state.frame);
      worker.terminate();
      gl.getExtension('WEBGL_lose_context')?.loseContext();
    },
  };
}

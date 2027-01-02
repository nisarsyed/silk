// A hanging cloth to play with, drawn with WebGL 2, and a speed test. No
// dependencies: a page needs this file, silk-worker.js and silk.wasm side by
// side.
//
//   import { mount } from './silk.js';
//   const cloth = await mount(canvas, { text: 'silk' });
//
// Colors come from the page's CSS variables --cloth, --cloth-text and
// --cloth-pin, and are read again when <html> changes its data-theme or
// class. The canvas is see-through: the shadow falls on the page behind it.

export const STEP = 1 / 60;
export const EYE = 2.6; // camera distance from the cloth's plane, m
// What must stay visible at the cloth's plane, m. In the default wind the
// cloth billows to look 2 m wide.
const VIEW = [2.1, 1.5];
const VIEW_CENTER = -0.06;
const PIN_REACH = 0.07; // tap radius around a pin, m
const GRAB_LIMIT = 1.1; // how far from the middle a grab may pull, m
const REST_SPEED = 1e-3; // m/s
const REST_STEPS = 20;
export const SHADOW_SIZE = 1024;

// The cloth's surface: a uniform cubic B-spline through the simulated points,
// which are the texels of u_points. The mesh drawn is finer than the one
// simulated, and its normals come from the spline, so folds are round. Points
// past an edge are mirrored through it, which keeps the edges in place.
export const SURFACE = `#version 300 es
precision highp float;
precision highp sampler2D;
uniform sampler2D u_points;
in vec2 a_uv;
vec3 pointAt(ivec2 at, ivec2 last) {
  ivec2 inside = clamp(at, ivec2(0), last);
  vec3 p = texelFetch(u_points, inside, 0).xyz;
  ivec2 past = at - inside;
  if (past == ivec2(0)) return p;
  return 2.0 * p - texelFetch(u_points, inside - past, 0).xyz;
}
vec4 weights(float t) {
  float s = 1.0 - t;
  return vec4(s * s * s, 4.0 - 6.0 * t * t + 3.0 * t * t * t,
              4.0 - 6.0 * s * s + 3.0 * s * s * s, t * t * t) / 6.0;
}
vec4 slopes(float t) {
  float s = 1.0 - t;
  return vec4(-s * s, t * (3.0 * t - 4.0), s * (4.0 - 3.0 * s), t * t) * 0.5;
}
void surface(out vec3 position, out vec3 across, out vec3 down) {
  ivec2 last = textureSize(u_points, 0) - 1;
  vec2 g = a_uv * vec2(last);
  ivec2 cell = min(ivec2(g), last - 1);
  vec2 t = g - vec2(cell);
  vec4 wx = weights(t.x), wy = weights(t.y), sx = slopes(t.x), sy = slopes(t.y);
  position = across = down = vec3(0.0);
  for (int j = 0; j < 4; j++) {
    vec3 row = vec3(0.0), slope = vec3(0.0);
    for (int i = 0; i < 4; i++) {
      vec3 p = pointAt(cell + ivec2(i - 1, j - 1), last);
      row += wx[i] * p;
      slope += sx[i] * p;
    }
    position += wy[j] * row;
    across += wy[j] * slope;
    down += sy[j] * row;
  }
}`;

const CLOTH_VERTEX = `${SURFACE}
uniform vec4 u_view; // scale x, scale y, eye distance, center y
out vec3 v_position;
out vec3 v_across;
out vec3 v_down;
out vec2 v_uv;
void main() {
  surface(v_position, v_across, v_down);
  float depth = u_view.z - v_position.z;
  gl_Position = vec4(v_position.x * u_view.x,
                     (v_position.y - u_view.w) * u_view.y,
                     (depth - 0.2) / 19.8 * 2.0 * depth - depth, depth);
  v_uv = a_uv;
}`;

// The light, and the square box it sees: 2.6 m wide, 4 m deep.
export const LIGHT = `
const vec3 LIGHT = vec3(-0.4035, 0.5649, 0.7198);
vec3 inLight(vec3 p) {
  vec3 right = normalize(cross(vec3(0.0, 1.0, 0.0), LIGHT));
  vec3 up = cross(LIGHT, right);
  p.y += 0.1;
  return vec3(dot(p, right) / 1.3, dot(p, up) / 1.3, -dot(p, LIGHT) / 2.0);
}`;

export const SHADOW_VERTEX = `${SURFACE}
${LIGHT}
void main() {
  vec3 p, across, down;
  surface(p, across, down);
  gl_Position = vec4(inLight(p), 1.0);
}`;

export const SHADOW_FRAGMENT = `#version 300 es
void main() {}`;

const CLOTH_FRAGMENT = `#version 300 es
precision highp float;
precision highp sampler2DShadow;
uniform sampler2D u_print;
uniform sampler2DShadow u_shadow;
uniform vec4 u_view;
uniform vec3 u_cloth; // linear
uniform vec3 u_ink;
uniform float u_threads; // across the cloth
in vec3 v_position;
in vec3 v_across;
in vec3 v_down;
in vec2 v_uv;
out vec4 o_color;
${LIGHT}
float hash(float n) { return fract(sin(n * 91.345) * 47453.5); }
float lit(vec3 p) {
  vec3 q = inLight(p) * 0.5 + 0.5;
  float sum = 0.0;
  for (int j = -1; j <= 1; j++)
    for (int i = -1; i <= 1; i++)
      sum += texture(u_shadow, vec3(q.xy + vec2(i, j) * 0.0022, q.z - 0.003));
  return sum / 9.0;
}
// Highlight of light running along threads (Kajiya and Kay, 1989).
float gloss(vec3 thread, vec3 halfway, float sharpness) {
  float d = dot(thread, halfway);
  return pow(sqrt(max(0.0, 1.0 - d * d)), sharpness);
}
void main() {
  vec3 eye = normalize(vec3(0.0, u_view.w, u_view.z) - v_position);
  vec3 across = normalize(v_across), down = normalize(v_down);
  vec3 n = normalize(cross(down, across));
  if (dot(n, eye) < 0.0) n = -n;

  // A plain weave, each thread a little different. It fades out where the
  // threads get too small for the screen.
  vec2 thread = v_uv * vec2(1.0, 0.625) * u_threads;
  vec2 size = fwidth(thread);
  float seen = 1.0 - smoothstep(0.35, 0.65, max(size.x, size.y));
  vec2 bump = abs(sin(3.14159 * thread));
  bool over = mod(floor(thread.x) + floor(thread.y), 2.0) < 1.0;
  float weave = (over ? bump.x * (0.6 + 0.4 * bump.y) : 0.8 * bump.y * (0.6 + 0.4 * bump.x));
  float uneven = hash(floor(thread.x)) + hash(floor(thread.y) + 311.0) - 1.0;
  float tone = 1.0 + seen * (0.22 * (weave - 0.55) + 0.09 * uneven);

  float facing = dot(n, LIGHT);
  float light = lit(v_position + n * (facing < 0.0 ? -0.006 : 0.006));
  float front = max(0.0, (facing + 0.15) / 1.15) * light;
  float through = max(0.0, -facing) * light;
  float grazing = 1.0 - max(0.0, dot(n, eye));

  vec3 base = mix(u_cloth, u_ink, texture(u_print, v_uv).a) * tone;
  vec3 halfway = normalize(LIGHT + eye);
  // Satin: one sharp highlight where both thread directions agree.
  float shine = gloss(down, halfway, 140.0) * gloss(across, halfway, 50.0);
  vec3 color = base * (0.13 + 0.06 * n.y + 1.15 * front * front)
    + base * u_cloth * 1.6 * through
    + mix(u_cloth, vec3(1.0), 0.35) * 0.34 * shine * light * tone
    + u_cloth * 0.5 * grazing * grazing * grazing;
  o_color = vec4(pow(color / (1.0 + 0.12 * color), vec3(1.0 / 2.2)), 1.0);
}`;

// The page behind the cloth: a soft shadow, and on a dark page a pool of
// light for it to fall in.
export const WALL_VERTEX = `#version 300 es
out vec2 v_at;
void main() {
  v_at = vec2(gl_VertexID == 1 ? 3.0 : -1.0, gl_VertexID == 2 ? 3.0 : -1.0);
  gl_Position = vec4(v_at, 1.0, 1.0);
}`;

export const WALL_FRAGMENT = `#version 300 es
precision highp float;
precision highp sampler2DShadow;
uniform sampler2DShadow u_shadow;
uniform vec4 u_view;
uniform vec4 u_pool; // light on a dark page, and how dark the shadow is
uniform vec2 u_wall; // its depth, and whether to fade out at the edges
in vec2 v_at;
out vec4 o_color;
${LIGHT}
void main() {
  float depth = u_view.z - u_wall.x;
  vec3 p = vec3(v_at.x * depth / u_view.x, v_at.y * depth / u_view.y + u_view.w, u_wall.x);
  vec3 q = inLight(p) * 0.5 + 0.5;
  // The samples turn from pixel to pixel, which hides that they are few.
  float noise = fract(52.9829 * fract(dot(gl_FragCoord.xy, vec2(0.06711, 0.00584))));
  float blocked = 0.0;
  for (int k = 0; k < 24; k++) {
    float r = sqrt((float(k) + 0.5) / 24.0) * 0.034, a = float(k) * 2.39996 + noise * 6.28318;
    blocked += 1.0 - texture(u_shadow, vec3(q.xy + r * vec2(cos(a), sin(a)), q.z - 0.01));
  }
  blocked /= 24.0;
  if (any(lessThan(q.xy, vec2(0.04))) || any(greaterThan(q.xy, vec2(0.96)))) blocked = 0.0;
  vec2 edge = smoothstep(1.0, 0.72, abs(v_at));
  float fade = mix(1.0, edge.x * edge.y, u_wall.y);
  float pool = exp(-1.1 * dot(p.xy - vec2(-0.15, 0.05), p.xy - vec2(-0.15, 0.05)));
  // A shade of noise hides the steps between dark colors.
  vec3 light = u_pool.rgb * pool * (1.0 - 0.8 * blocked) * fade;
  light = max(vec3(0.0), light + step(0.001, light) * (noise - 0.5) / 255.0);
  o_color = vec4(light, max(max(light.r, max(light.g, light.b)), u_pool.a * blocked * fade));
}`;

const PIN_VERTEX = `#version 300 es
uniform vec4 u_view;
uniform float u_size;
in vec4 a_pin; // xyz, held
out float v_held;
void main() {
  float depth = u_view.z - a_pin.z;
  gl_Position = vec4(a_pin.x * u_view.x, (a_pin.y - u_view.w) * u_view.y,
                     -depth, depth);
  gl_PointSize = u_size;
  v_held = a_pin.w;
}`;

const PIN_FRAGMENT = `#version 300 es
precision highp float;
uniform vec3 u_pin;
in float v_held;
out vec4 o_color;
void main() {
  vec2 at = gl_PointCoord * 2.0 - 1.0;
  float r = length(at);
  float disk = 1.0 - smoothstep(0.82, 1.0, r);
  float ring = disk * smoothstep(0.55, 0.72, r);
  float glint = 1.0 - smoothstep(0.0, 0.55, length(at + vec2(0.3, 0.35)));
  float a = mix(ring * 0.75, disk, v_held);
  o_color = vec4(mix(u_pin * (1.0 - 0.35 * r), vec3(1.0), 0.6 * glint * v_held) * a, a);
}`;

export function program(gl, vertex, fragment) {
  const p = gl.createProgram();
  const shaders = [[gl.VERTEX_SHADER, vertex], [gl.FRAGMENT_SHADER, fragment]].map(
    ([type, source]) => {
      const shader = gl.createShader(type);
      gl.shaderSource(shader, source);
      gl.compileShader(shader);
      gl.attachShader(p, shader);
      return shader;
    },
  );
  gl.linkProgram(p);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS) && !gl.isContextLost()) {
    throw new Error(shaders.map((s) => gl.getShaderInfoLog(s)).join('') ||
      gl.getProgramInfoLog(p) || 'shader failed');
  }
  const at = {};
  for (let k = gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS) - 1; k >= 0; k--) {
    const { name } = gl.getActiveUniform(p, k);
    at[name.slice(2)] = gl.getUniformLocation(p, name);
  }
  return { program: p, at };
}

// Any CSS color as red, green, blue and alpha in [0, 1].
export function rgba(color) {
  const context = rgba.context ??= Object.assign(
    document.createElement('canvas'), { width: 1, height: 1 },
  ).getContext('2d', { willReadFrequently: true });
  context.clearRect(0, 0, 1, 1);
  context.fillStyle = color;
  context.fillRect(0, 0, 1, 1);
  return [...context.getImageData(0, 0, 1, 1).data].map((c) => c / 255);
}

const linear = (color) => color.slice(0, 3).map((c) => c ** 2.2);

// A flat mesh over the unit square, `across` cells wide and `aspect` times as
// many down.
export function grid(across, aspect) {
  const down = Math.max(1, Math.round(across * aspect));
  const uvs = new Float32Array(2 * (across + 1) * (down + 1));
  for (let j = 0, k = 0; j <= down; j++) {
    for (let i = 0; i <= across; i++) {
      uvs[k++] = i / across;
      uvs[k++] = j / down;
    }
  }
  const indices = new Uint32Array(6 * across * down);
  for (let j = 0, k = 0; j < down; j++) {
    for (let i = 0; i < across; i++, k += 6) {
      const a = j * (across + 1) + i;
      const b = a + across + 1;
      indices.set([a, b, a + 1, a + 1, b, b + 1], k);
    }
  }
  return { uvs, indices };
}

// Where the ray from the eye, at (0, eyeY, eyeZ), along (x, y, -1) first meets the cloth, as a
// distance along it, or -1 (Moller and Trumbore, 1997).
export function raycast({ drawn, columns, rows }, eyeY, eyeZ, x, y) {
  let nearest = -1;
  const triangle = (a, b, c) => {
    const ax = drawn[a], ay = drawn[a + 1], az = drawn[a + 2];
    const e1x = drawn[b] - ax, e1y = drawn[b + 1] - ay, e1z = drawn[b + 2] - az;
    const e2x = drawn[c] - ax, e2y = drawn[c + 1] - ay, e2z = drawn[c + 2] - az;
    const px = y * e2z + e2y, py = -e2x - x * e2z, pz = x * e2y - y * e2x;
    const det = e1x * px + e1y * py + e1z * pz;
    if (Math.abs(det) < 1e-12) return;
    const sx = -ax, sy = eyeY - ay, sz = eyeZ - az;
    const u = (sx * px + sy * py + sz * pz) / det;
    if (u < 0 || u > 1) return;
    const qx = sy * e1z - sz * e1y, qy = sz * e1x - sx * e1z, qz = sx * e1y - sy * e1x;
    const v = (x * qx + y * qy - qz) / det;
    if (v < 0 || u + v > 1) return;
    const d = (e2x * qx + e2y * qy + e2z * qz) / det;
    if (d > 0 && (nearest < 0 || d < nearest)) nearest = d;
  };
  for (let j = 0; j + 1 < rows; j++) {
    for (let i = 0; i + 1 < columns; i++) {
      const a = 3 * (j * columns + i);
      const b = a + 3 * columns;
      triangle(a, b, a + 3);
      triangle(a + 3, b, b + 3);
    }
  }
  return nearest;
}

export function texture(gl, min, mag) {
  const made = gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D, made);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, min);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, mag);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
  return made;
}

// A depth texture to draw the light's view into, and its framebuffer.
export function shadowMap(gl) {
  const map = texture(gl, gl.LINEAR, gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_COMPARE_MODE, gl.COMPARE_REF_TO_TEXTURE);
  gl.texStorage2D(gl.TEXTURE_2D, 1, gl.DEPTH_COMPONENT24, SHADOW_SIZE, SHADOW_SIZE);
  const target = gl.createFramebuffer();
  gl.bindFramebuffer(gl.FRAMEBUFFER, target);
  gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.TEXTURE_2D, map, 0);
  gl.drawBuffers([gl.NONE]);
  gl.readBuffer(gl.NONE);
  gl.bindFramebuffer(gl.FRAMEBUFFER, null);
  return { map, target };
}

export const startWorker = () => new Worker(new URL('silk-worker.js', import.meta.url), { type: 'module' });

export const median = (list) => {
  const sorted = [...list].sort((a, b) => a - b);
  return sorted[sorted.length >> 1] ?? 0;
};

// options: text, font, wind (m/s), and cells, the cloth's detail: a multiple
// of 16, or 'auto' to suit the device.
export async function mount(canvas, options = {}) {
  const gl = canvas.getContext('webgl2', { alpha: true, antialias: true });
  if (!gl) throw new Error('This browser has no WebGL 2.');
  const calm = matchMedia('(prefers-reduced-motion: reduce)');
  const state = {
    text: options.text ?? 'silk',
    font: options.font ?? 'ui-monospace, Menlo, Consolas, monospace',
    cells: options.cells ?? 'auto',
    wind: calm.matches ? 0 : options.wind ?? 1.5,
    time: 0,
    debt: 0, // time shown past `from`, s
    last: 0,
    pace: STEP, // usual time between frames, s
    still: 0,
    frame: 0,
    visible: true,
    frozen: calm.matches, // a still picture until someone touches it
    pointer: null, // { id, x, y, z, pin, grabbing, moved }
    run: 0, // counts hangings, to drop answers about an earlier cloth
    busy: false,
    spare: null,
  };
  // What is on screen lies between two states of the cloth; `ahead` is the
  // one after them, asked for early so that it is ready in time.
  let cloth; // { cells, columns, rows, pins, held, from, to, span, ahead, drawn }
  const stats = { steps: [], frames: [] };
  let resources;
  let colors;

  const worker = startWorker();
  let hung; // settles the promise of the hanging under way
  worker.onmessage = ({ data }) => {
    if (data.type === 'failed') { hung?.reject(new Error(data.message)); return; }
    if (data.run !== state.run) return;
    if (data.type === 'hung') {
      cloth = {
        cells: data.cells, columns: data.columns, rows: data.positions.length / 3 / data.columns,
        pins: data.pins, held: new Array(data.pins.length / 3).fill(true),
        from: data.positions, to: data.positions, span: STEP, ahead: null,
        drawn: data.positions.slice(),
      };
      state.busy = false;
      state.spare = null;
      state.debt = 0;
      stats.steps.length = 0;
      if (resources) uploadMesh();
      hung.resolve();
      wake();
    } else {
      state.busy = false;
      cloth.ahead = data;
      keep(stats.steps, data.ms);
    }
  };
  worker.onerror = (event) => hung?.reject(new Error(event.message || 'the solver could not start'));

  function hang() {
    state.pointer = null;
    state.run++;
    const done = new Promise((resolve, reject) => { hung = { resolve, reject }; });
    const auto = state.cells === 'auto';
    // Phones get a cloth that suits a small screen.
    const cells = auto ? (matchMedia('(pointer: coarse)').matches ? 64 : 96) : state.cells;
    worker.postMessage({ type: 'hang', run: state.run, cells, auto, wind: state.wind });
    return done;
  }

  function readColors() {
    const style = getComputedStyle(document.documentElement);
    const get = (name, fallback) => rgba(style.getPropertyValue(name).trim() || fallback);
    const pages = [document.body, document.documentElement]
      .map((node) => rgba(getComputedStyle(node).backgroundColor));
    const page = pages.find((color) => color[3] > 0.5) ?? [1, 1, 1];
    const dark = 0.3 * page[0] + 0.6 * page[1] + 0.1 * page[2] < 0.35;
    const cloth = get('--cloth', '#2f6f92');
    colors = {
      cloth: linear(cloth),
      ink: linear(get('--cloth-text', '#f2f6f9')),
      pin: get('--cloth-pin', '#6cb8dc').slice(0, 3),
      pool: dark ? [...cloth.slice(0, 3).map((c) => 0.07 + 0.16 * c), 0] : [0, 0, 0, 0.2],
    };
  }

  // The text, as the alpha of a texture over the whole cloth.
  function print() {
    const size = Math.min(2048, gl.getParameter(gl.MAX_TEXTURE_SIZE));
    const sheet = Object.assign(document.createElement('canvas'), {
      width: size, height: size / 2,
    });
    const context = sheet.getContext('2d');
    // The sheet is 1.6 by 1 m but the texture 2 by 1: squeeze to match.
    context.scale(1.25, 1);
    const width = size / 1.25;
    let height = size / 5;
    const face = () => { context.font = `700 ${height}px ${state.font}`; };
    face();
    height *= Math.min(1, (0.84 * width) / context.measureText(state.text).width);
    face();
    context.textAlign = 'center';
    context.textBaseline = 'middle';
    context.fillStyle = '#fff';
    context.fillText(state.text, width / 2, size / 4);
    gl.bindTexture(gl.TEXTURE_2D, resources.print);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, sheet);
    gl.generateMipmap(gl.TEXTURE_2D);
  }

  // Everything that lives on the GPU; again after a lost context.
  function createResources() {
    resources = {
      cloth: program(gl, CLOTH_VERTEX, CLOTH_FRAGMENT),
      caster: program(gl, SHADOW_VERTEX, SHADOW_FRAGMENT),
      wall: program(gl, WALL_VERTEX, WALL_FRAGMENT),
      pins: program(gl, PIN_VERTEX, PIN_FRAGMENT),
      print: texture(gl, gl.LINEAR_MIPMAP_LINEAR, gl.LINEAR),
      uvs: gl.createBuffer(),
      indices: gl.createBuffer(),
      pinData: gl.createBuffer(),
      clothArray: gl.createVertexArray(),
      casterArray: gl.createVertexArray(),
      wallArray: gl.createVertexArray(),
      pinArray: gl.createVertexArray(),
      points: null,
      indexCount: 0,
    };
    gl.bindTexture(gl.TEXTURE_2D, resources.print);
    const sharp = gl.getExtension('EXT_texture_filter_anisotropic');
    if (sharp) gl.texParameteri(gl.TEXTURE_2D, sharp.TEXTURE_MAX_ANISOTROPY_EXT, 8);
    print();

    ({ map: resources.shadow, target: resources.shadowTarget } = shadowMap(gl));

    gl.bindVertexArray(resources.pinArray);
    gl.bindBuffer(gl.ARRAY_BUFFER, resources.pinData);
    const at = gl.getAttribLocation(resources.pins.program, 'a_pin');
    gl.enableVertexAttribArray(at);
    gl.vertexAttribPointer(at, 4, gl.FLOAT, false, 0, 0);
    gl.bindVertexArray(null);
    uploadMesh();
  }

  // The mesh to draw, and a texture for the simulated points.
  function uploadMesh() {
    const { columns, rows } = cloth;
    gl.deleteTexture(resources.points);
    resources.points = texture(gl, gl.NEAREST, gl.NEAREST);
    gl.texStorage2D(gl.TEXTURE_2D, 1, gl.RGB32F, columns, rows);

    const { uvs, indices } = grid(Math.max(192, 2 * (columns - 1)), 0.625);
    resources.indexCount = indices.length;
    gl.bindVertexArray(null);
    gl.bindBuffer(gl.ARRAY_BUFFER, resources.uvs);
    gl.bufferData(gl.ARRAY_BUFFER, uvs, gl.STATIC_DRAW);
    for (const [array, owner] of [
      [resources.clothArray, resources.cloth], [resources.casterArray, resources.caster],
    ]) {
      gl.bindVertexArray(array);
      const at = gl.getAttribLocation(owner.program, 'a_uv');
      gl.enableVertexAttribArray(at);
      gl.vertexAttribPointer(at, 2, gl.FLOAT, false, 0, 0);
      gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, resources.indices);
    }
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, indices, gl.STATIC_DRAW);
    gl.bindVertexArray(null);
  }

  // Scale from meters to clip space at depth 1, keeping VIEW visible.
  function view() {
    const aspect = canvas.width / canvas.height;
    const scale = Math.min(2 * EYE / VIEW[1], (2 * EYE * aspect) / VIEW[0]);
    return [scale / aspect, scale, EYE, VIEW_CENTER];
  }

  function bind(unit, what) {
    gl.activeTexture(gl.TEXTURE0 + unit);
    gl.bindTexture(gl.TEXTURE_2D, what);
  }

  function draw() {
    if (!resources || gl.isContextLost()) return;
    const ratio = Math.min(2, devicePixelRatio || 1);
    const width = Math.max(1, Math.round(canvas.clientWidth * ratio));
    const height = Math.max(1, Math.round(canvas.clientHeight * ratio));
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
    const { cloth: fabric, caster, wall, pins } = resources;
    const v = view();
    bind(0, resources.points);
    gl.texSubImage2D(gl.TEXTURE_2D, 0, 0, 0, cloth.columns, cloth.rows, gl.RGB, gl.FLOAT, cloth.drawn);

    // The cloth as the light sees it. The shadow map must not be bound for
    // reading while it is drawn to.
    bind(1, null);
    gl.bindFramebuffer(gl.FRAMEBUFFER, resources.shadowTarget);
    gl.viewport(0, 0, SHADOW_SIZE, SHADOW_SIZE);
    gl.enable(gl.DEPTH_TEST);
    gl.disable(gl.BLEND);
    gl.clear(gl.DEPTH_BUFFER_BIT);
    gl.useProgram(caster.program);
    gl.uniform1i(caster.at.points, 0);
    gl.bindVertexArray(resources.casterArray);
    gl.drawElements(gl.TRIANGLES, resources.indexCount, gl.UNSIGNED_INT, 0);

    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.viewport(0, 0, width, height);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    bind(1, resources.shadow);
    bind(2, resources.print);
    gl.useProgram(fabric.program);
    gl.uniform1i(fabric.at.points, 0);
    gl.uniform1i(fabric.at.shadow, 1);
    gl.uniform1i(fabric.at.print, 2);
    gl.uniform4fv(fabric.at.view, v);
    gl.uniform3fv(fabric.at.cloth, colors.cloth);
    gl.uniform3fv(fabric.at.ink, colors.ink);
    // About four pixels to a thread, but never coarser than cloth looks.
    const pixels = (1.6 * v[0] * width) / 2 / EYE;
    gl.uniform1f(fabric.at.threads, Math.min(260, Math.max(130, pixels / 4)));
    gl.bindVertexArray(resources.clothArray);
    gl.drawElements(gl.TRIANGLES, resources.indexCount, gl.UNSIGNED_INT, 0);

    // The wall goes only where the cloth is not.
    gl.depthFunc(gl.LEQUAL);
    gl.useProgram(wall.program);
    gl.uniform1i(wall.at.shadow, 1);
    gl.uniform4fv(wall.at.view, v);
    gl.uniform4fv(wall.at.pool, colors.pool);
    gl.uniform2f(wall.at.wall, -0.28, 1);
    gl.bindVertexArray(resources.wallArray);
    gl.drawArrays(gl.TRIANGLES, 0, 3);
    gl.depthFunc(gl.LESS);

    const count = cloth.held.length;
    const data = new Float32Array(4 * count);
    for (let k = 0; k < count; k++) {
      data.set(cloth.pins.subarray(3 * k, 3 * k + 3), 4 * k);
      data[4 * k + 3] = cloth.held[k] ? 1 : 0;
    }
    gl.disable(gl.DEPTH_TEST);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
    gl.useProgram(pins.program);
    gl.uniform4fv(pins.at.view, v);
    gl.uniform1f(pins.at.size, 12 * ratio);
    gl.uniform3fv(pins.at.pin, colors.pin);
    gl.bindVertexArray(resources.pinArray);
    gl.bindBuffer(gl.ARRAY_BUFFER, resources.pinData);
    gl.bufferData(gl.ARRAY_BUFFER, data, gl.STREAM_DRAW);
    gl.drawArrays(gl.POINTS, 0, count);
    gl.bindVertexArray(null);
  }

  function gust() {
    const t = state.time;
    return state.wind * (0.55 + 0.45 * Math.sin(0.9 * t) * Math.sin(0.37 * t + 1) +
      0.35 * Math.sin(2.3 * t));
  }

  function keep(list, value) {
    list.push(value);
    if (list.length > 240) list.shift();
  }

  // Asks for the next state: one step, or more when frames come slowly.
  function request() {
    if (state.busy || cloth.ahead) return;
    const steps = Math.min(3, Math.max(1, Math.round(state.pace / STEP)));
    const winds = [];
    for (let k = 0; k < steps; k++) {
      winds.push(gust());
      state.time += STEP;
    }
    state.busy = true;
    const { spare } = state;
    state.spare = null;
    worker.postMessage({ type: 'step', run: state.run, winds, spare }, spare ? [spare.buffer] : []);
  }

  function advance() {
    const { ahead } = cloth;
    if (cloth.from !== cloth.to) state.spare = cloth.from;
    cloth.from = cloth.to;
    cloth.to = ahead.positions;
    state.debt -= cloth.span;
    cloth.span = ahead.steps * STEP;
    cloth.ahead = null;
    const moving = state.wind > 0 || state.pointer?.grabbing || ahead.speed > REST_SPEED;
    state.still = moving ? 0 : state.still + ahead.steps;
    // Dropped and out of sight: hang it up again.
    if (ahead.top < -2.5) hang();
  }

  function tick(now) {
    state.frame = 0;
    if (!state.visible || document.hidden) return;
    if (state.frozen) { draw(); return; }
    if (state.last) {
      const passed = (now - state.last) / 1000;
      keep(stats.frames, 1000 * passed);
      state.pace += 0.1 * (Math.min(passed, 0.1) - state.pace);
      state.debt += passed;
    }
    state.last = now;
    if (state.debt >= cloth.span && cloth.ahead) advance();
    // A solver that falls behind slows the cloth down instead of skipping.
    state.debt = Math.min(state.debt, cloth.span);
    request();
    const { from, to, drawn } = cloth;
    const alpha = state.debt / cloth.span;
    for (let i = 0; i < drawn.length; i++) drawn[i] = from[i] + alpha * (to[i] - from[i]);
    draw();
    if (state.still < REST_STEPS) schedule();
    else state.last = 0; // sleeps until something wakes it
  }

  function schedule() {
    if (!state.frame) state.frame = requestAnimationFrame(tick);
  }

  function wake() {
    state.still = 0;
    if (!state.frame) state.last = 0;
    if (cloth) schedule();
  }

  // The ray through a point of the page: at(z) is where it meets depth z.
  function ray(event) {
    const box = canvas.getBoundingClientRect();
    const [sx, sy] = view();
    const x = ((event.clientX - box.left) / box.width * 2 - 1) / sx;
    const y = (1 - (event.clientY - box.top) / box.height * 2) / sy;
    return { x, y, at: (z) => [x * (EYE - z), y * (EYE - z) + VIEW_CENTER, z] };
  }

  // What a press at this point would take hold of.
  function target(event) {
    const r = ray(event);
    let pin = -1;
    let best = PIN_REACH;
    for (let k = 0; k < cloth.held.length; k++) {
      const [px, py, pz] = cloth.pins.subarray(3 * k, 3 * k + 3);
      const [x, y] = r.at(pz);
      const d = Math.hypot(x - px, y - py);
      if (d < best) [pin, best] = [k, d];
    }
    if (pin >= 0) return { pin, point: null };
    const distance = raycast(cloth, VIEW_CENTER, EYE, r.x, r.y);
    return { pin, point: distance < 0 ? null : r.at(EYE - distance) };
  }

  // Nothing below may run before there is a cloth to act on.
  try {
    await hang();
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
    const { pin, point } = target(event);
    if (pin < 0 && !point) return;
    state.frozen = false;
    if (point) worker.postMessage({ type: 'grab', at: point });
    state.pointer = {
      id: event.pointerId, pin, x: event.clientX, y: event.clientY,
      z: point ? point[2] : 0, grabbing: Boolean(point), moved: false,
    };
    canvas.setPointerCapture(event.pointerId);
    canvas.style.cursor = point ? 'grabbing' : 'pointer';
    wake();
  });
  on(canvas, 'pointermove', (event) => {
    const p = state.pointer;
    if (!p) {
      if (event.pointerType === 'mouse') {
        const { pin, point } = target(event);
        canvas.style.cursor = pin >= 0 ? 'pointer' : point ? 'grab' : '';
      }
      return;
    }
    if (p.id !== event.pointerId) return;
    const distance = Math.hypot(event.clientX - p.x, event.clientY - p.y);
    if (distance > 8) p.moved = true;
    if (!p.grabbing) return;
    // Pulling also brings the cloth a little toward the viewer.
    const lift = Math.min(0.35, (0.8 * distance) / canvas.clientWidth);
    let [x, y, z] = ray(event).at(p.z + lift);
    const far = Math.hypot(x, y) / GRAB_LIMIT;
    if (far > 1) [x, y] = [x / far, y / far];
    worker.postMessage({ type: 'pull', at: [x, y, z] });
    wake();
  });
  const end = (event) => {
    const p = state.pointer;
    if (!p || p.id !== event.pointerId) return;
    state.pointer = null;
    if (p.grabbing) worker.postMessage({ type: 'release' });
    if (p.pin >= 0 && !p.moved && event.type === 'pointerup') {
      cloth.held[p.pin] = !cloth.held[p.pin];
      worker.postMessage({ type: 'pin', pin: p.pin });
    }
    canvas.style.cursor = '';
    wake();
  };
  on(canvas, 'pointerup', end);
  on(canvas, 'pointercancel', end);
  // Touching the cloth plays with it; touching beside it scrolls the page.
  on(canvas, 'touchstart', (event) => {
    if (state.pointer) { event.preventDefault(); return; }
    const { pin, point } = target(event.changedTouches[0]);
    if (pin >= 0 || point) event.preventDefault();
  }, { passive: false });
  on(canvas, 'webglcontextlost', (event) => { event.preventDefault(); resources = null; });
  on(canvas, 'webglcontextrestored', () => { createResources(); wake(); });
  on(document, 'visibilitychange', wake);

  const seen = new IntersectionObserver(([entry]) => {
    state.visible = entry.isIntersecting;
    if (state.visible) wake();
  });
  const resized = new ResizeObserver(wake);
  const repaint = () => { readColors(); wake(); };
  const themed = new MutationObserver(repaint);

  seen.observe(canvas);
  resized.observe(canvas);
  themed.observe(document.documentElement, { attributeFilter: ['data-theme', 'class'] });
  on(matchMedia('(prefers-color-scheme: light)'), 'change', repaint);

  return {
    stats,
    get cells() { return cloth.cells; },
    get vertices() { return cloth.to.length / 3; },
    get asleep() { return !state.frame; },
    get wind() { return state.wind; },
    set wind(value) { state.wind = Math.max(0, value); state.frozen = false; wake(); },
    set text(value) { state.text = value; if (resources) print(); wake(); },
    // Resolves once the new cloth hangs.
    resize(cells) { state.cells = cells; return hang(); },
    reset: hang,
    pause() { state.visible = false; },
    resume() { state.visible = true; wake(); },
    destroy() {
      listeners.abort();
      for (const observer of [seen, resized, themed]) observer.disconnect();
      cancelAnimationFrame(state.frame);
      worker.terminate();
      gl.getExtension('WEBGL_lose_context')?.loseContext();
    },
  };
}

// Times silk on this device, one cloth at a time: calls `report` with each
// { cells, solver, scene, ms, worst, hash } as it is done. The scene is
// 'swing', 'ball' or 'heap'.
export async function speedTest(scenes, report) {
  const worker = startWorker();
  try {
    for (const [id, { cells, solver, scene = 'swing' }] of scenes.entries()) {
      report(await new Promise((resolve, reject) => {
        worker.onmessage = ({ data }) => {
          if (data.type === 'failed') reject(new Error(data.message));
          else resolve(data.result);
        };
        worker.onerror = (event) => reject(new Error(event.message || 'the solver could not start'));
        worker.postMessage({ type: 'time', id, cells, solver, scene });
      }));
    }
  } finally {
    worker.terminate();
  }
}

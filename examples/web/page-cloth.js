// Turns the page you are reading into cloth. The part of the page in view is
// drawn into a picture, the picture is put on a sheet of silk that exactly
// covers the window, and whatever the page looks like next waits behind it.
//
//   const sheet = pageCloth({ flip });
//   sheet.drop();            // the page falls off and `flip`ped is behind it
//
// `flip` switches the page's theme, and switches it back when called again.
// Elements marked data-not-cloth stay out of the picture. `fallPace` is how
// fast the page falls, where 1 is the true speed of a sheet 1.6 m long. A
// slower fall looks like a larger sheet. With `lands` it folds up into a
// heap at the foot of the window before it drops out of view; otherwise it
// falls straight through.

import {
  EYE, LIGHT, SHADOW_FRAGMENT, SHADOW_SIZE, SHADOW_VERTEX, STEP, SURFACE,
  WALL_FRAGMENT, WALL_VERTEX, grid, program, raycast, rgba, shadowMap, startWorker, texture,
} from './silk.js';

const LONG_SIDE = 1.6; // m, of the window
const PINS = 9; // along the top; see web.c
const PIXELS_MAX = 4096;
const WALL = -0.12; // m, depth of the page behind; see web.c
const LOOK_DOWN = 0.04; // m the camera sinks during a fall, to see the heap
const HEAP_TIME = 2.2; // s of its own time until the heap drops out of view

const PAGE_VERTEX = `${SURFACE}
uniform vec4 u_view;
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

// Lit so that flat, front-on cloth keeps exactly the page's own colors.
const PAGE_FRAGMENT = `#version 300 es
precision highp float;
precision highp sampler2DShadow;
uniform sampler2D u_page;
uniform sampler2DShadow u_shadow;
uniform vec4 u_view;
uniform vec3 u_paper; // the page's background, linear
uniform float u_dark; // 1 for a dark page
uniform float u_fabric; // 0 looks like the page, 1 like cloth
uniform float u_threads;
in vec3 v_position;
in vec3 v_across;
in vec3 v_down;
in vec2 v_uv;
out vec4 o_color;
${LIGHT}
float lit(vec3 p) {
  vec3 q = inLight(p) * 0.5 + 0.5;
  if (any(lessThan(q.xy, vec2(0.01))) || any(greaterThan(q.xy, vec2(0.99)))) return 1.0;
  float sum = 0.0;
  for (int j = -1; j <= 1; j++)
    for (int i = -1; i <= 1; i++)
      sum += texture(u_shadow, vec3(q.xy + vec2(i, j) * 0.0022, q.z - 0.003));
  return sum / 9.0;
}
float satin(vec3 down, vec3 across, vec3 halfway) {
  float d = dot(down, halfway), a = dot(across, halfway);
  return pow(max(0.0, 1.0 - d * d), 60.0) * pow(max(0.0, 1.0 - a * a), 22.0);
}
void main() {
  const float FLAT = 0.757; // front, below, of cloth that faces the viewer
  vec3 eye = normalize(vec3(0.0, u_view.w, u_view.z) - v_position);
  vec3 across = normalize(v_across), down = normalize(v_down);
  vec3 n = normalize(cross(down, across));
  bool back = dot(n, eye) < 0.0;
  if (back) n = -n;

  vec3 base = pow(texture(u_page, v_uv, -0.5).rgb, vec3(2.2));
  if (back) base = mix(base, u_paper, 0.85); // print barely shows through

  vec2 thread = v_uv * u_threads * vec2(1.0, length(v_down) / length(v_across));
  vec2 bump = abs(sin(3.14159 * v_uv * u_threads));
  float seen = 1.0 - smoothstep(0.35, 0.65, max(fwidth(thread.x), fwidth(thread.y)));
  float tone = 1.0 + 0.10 * seen * (bump.x * bump.y - 0.4);

  float facing = dot(n, LIGHT);
  float light = lit(v_position + n * (facing < 0.0 ? -0.006 : 0.006));
  float front = max(0.0, (facing + 0.15) / 1.15) * light;
  float through = max(0.0, -facing) * light;
  float grazing = 1.0 - max(0.0, dot(n, eye));
  float shade = (0.19 + 1.15 * front * front + 0.6 * through) / (0.19 + 1.15 * FLAT * FLAT);
  // A light page is already as bright as the screen gets, so cloth that turns
  // toward the light cannot show it. There, any turn away from flat shades.
  float turned = front - FLAT;
  float onLight = min(shade, 1.0) * (1.0 - 1.5 * max(0.0, turned)) * (1.0 - 0.25 * grazing);
  shade = mix(onLight, shade, u_dark);
  vec3 halfway = normalize(LIGHT + eye);
  float shine = satin(down, across, halfway)
    - satin(vec3(0.0, -1.0, 0.0), vec3(1.0, 0.0, 0.0), halfway);

  vec3 cloth = base * shade * tone + max(0.0, shine) * light * mix(0.05, 0.08, u_dark);
  // Shade cannot show on near-black cloth, so its folds also catch some light.
  cloth += u_dark * vec3(0.8, 0.95, 1.1) *
    (0.05 * max(0.0, turned) + 0.012 * abs(turned) + 0.05 * grazing * grazing);
  o_color = vec4(pow(mix(base, cloth, u_fabric), vec3(1.0 / 2.2)), 1.0);
}`;

// Draws what is in view of the page into a canvas. It covers what a page of
// text is made of: backgrounds, borders, text, underlines, list markers and
// pictures. It does not see pseudo-elements, form controls or CSS transforms.
async function photograph(width, height, scale) {
  const sheet = Object.assign(document.createElement('canvas'), {
    width: Math.round(width * scale), height: Math.round(height * scale),
  });
  const pen = sheet.getContext('2d');
  pen.scale(sheet.width / width, sheet.height / height);
  pen.fillStyle = paper();
  pen.fillRect(0, 0, width, height);
  pen.textBaseline = 'alphabetic';
  const inView = (r) => r.bottom > 0 && r.top < height && r.right > 0 && r.left < width;
  const visible = (color) => color !== 'transparent' && !/, 0\)$|\/ 0\)$/.test(color);

  // Pictures made of markup need to be loaded before they can be drawn.
  const vectors = new Map();
  await Promise.all([...document.querySelectorAll('body svg')].map(async (svg) => {
    if (svg.closest('[data-not-cloth]') || !inView(svg.getBoundingClientRect())) return;
    const copy = svg.cloneNode(true);
    const box = svg.getBoundingClientRect();
    copy.setAttribute('xmlns', 'http://www.w3.org/2000/svg');
    copy.setAttribute('width', box.width);
    copy.setAttribute('height', box.height);
    copy.style.color = getComputedStyle(svg).color;
    const image = new Image();
    image.src = `data:image/svg+xml,${encodeURIComponent(new XMLSerializer().serializeToString(copy))}`;
    await image.decode().then(() => vectors.set(svg, image), () => {});
  }));

  function box(style, r) {
    const radius = Math.min(parseFloat(style.borderTopLeftRadius) || 0, r.width / 2, r.height / 2);
    const outline = () => {
      pen.beginPath();
      if (radius) pen.roundRect(r.left, r.top, r.width, r.height, radius);
      else pen.rect(r.left, r.top, r.width, r.height);
    };
    if (visible(style.backgroundColor)) {
      outline();
      pen.fillStyle = style.backgroundColor;
      pen.fill();
    }
    const sides = ['Top', 'Right', 'Bottom', 'Left'].map((side) => ({
      width: style[`border${side}Style`] === 'none' ? 0 : parseFloat(style[`border${side}Width`]),
      color: style[`border${side}Color`],
    }));
    const [top, right, bottom, left] = sides;
    if (radius && top.width) {
      pen.save();
      outline();
      pen.clip();
      pen.strokeStyle = top.color;
      pen.lineWidth = 2 * top.width;
      pen.stroke();
      pen.restore();
      return;
    }
    for (const [side, x, y, w, h] of [
      [top, r.left, r.top, r.width, top.width],
      [bottom, r.left, r.bottom - bottom.width, r.width, bottom.width],
      [left, r.left, r.top, left.width, r.height],
      [right, r.right - right.width, r.top, right.width, r.height],
    ]) {
      if (!side.width) continue;
      pen.fillStyle = side.color;
      pen.fillRect(x, y, w, h);
    }
  }

  function setFont(style) {
    pen.font = `${style.fontStyle} ${style.fontWeight} ${style.fontSize} ${style.fontFamily}`;
    pen.fillStyle = style.color;
    if ('letterSpacing' in pen) {
      pen.letterSpacing = style.letterSpacing === 'normal' ? '0px' : style.letterSpacing;
    }
    const { fontBoundingBoxAscent: up, fontBoundingBoxDescent: down } = pen.measureText('x');
    return (r) => r.top + (r.height - up - down) / 2 + up;
  }

  function underline(node, style) {
    for (let e = node.parentElement; e && e !== document.body; e = e.parentElement) {
      const own = getComputedStyle(e);
      if (own.textDecorationLine.includes('underline')) return own;
      if (own.display !== 'inline') return null;
    }
    return null;
  }

  // Each word goes where the browser put it, so lines break the same way.
  const range = document.createRange();
  function words(node, style) {
    range.selectNodeContents(node);
    const lines = [...range.getClientRects()].filter(inView);
    if (!lines.length) return;
    const baseline = setFont(style);
    const upper = style.textTransform === 'uppercase';
    const say = (from, to) => {
      range.setStart(node, from);
      range.setEnd(node, to);
      const rects = range.getClientRects();
      if (rects.length > 1 && to - from > 1) { // broken inside the word
        for (let k = from; k < to; k++) say(k, k + 1);
        return;
      }
      const [r] = rects;
      if (!r || !inView(r)) return;
      const text = node.data.slice(from, to);
      pen.fillText(upper ? text.toUpperCase() : text, r.left, baseline(r));
    };
    for (const match of node.data.matchAll(/\S+/g)) say(match.index, match.index + match[0].length);
    const line = underline(node, style);
    if (line) {
      const size = parseFloat(style.fontSize);
      const thick = parseFloat(line.textDecorationThickness) || Math.max(1, size / 16);
      const drop = parseFloat(line.textUnderlineOffset) || size * 0.1;
      pen.fillStyle = line.textDecorationColor;
      for (const r of lines) pen.fillRect(r.left, baseline(r) + drop, r.width, thick);
    }
  }

  function marker(item, style) {
    if (style.display !== 'list-item' || style.listStyleType === 'none') return;
    range.selectNodeContents(item);
    const [first] = range.getClientRects();
    if (!first) return;
    const baseline = setFont(style)(first);
    const size = parseFloat(style.fontSize);
    if (style.listStyleType === 'decimal') {
      const text = `${[...item.parentElement.children].indexOf(item) + 1}. `;
      pen.fillText(text, first.left - pen.measureText(text).width, baseline);
    } else {
      pen.beginPath();
      pen.arc(first.left - 0.82 * size, baseline - 0.31 * size, 0.18 * size, 0, 7);
      pen.fill();
    }
  }

  function paint(element) {
    if (element.dataset?.notCloth !== undefined) return;
    const style = getComputedStyle(element);
    if (style.display === 'none' || style.visibility === 'hidden') return;
    const r = element.getBoundingClientRect();
    const clips = style.overflowX !== 'visible' && element !== document.body;
    if (clips && !inView(r)) return;
    pen.save();
    pen.globalAlpha *= Number(style.opacity);
    if (element !== document.body && style.display !== 'contents' && inView(r)) {
      box(style, r);
      marker(element, style);
    }
    const picture = element.localName === 'svg' ? vectors.get(element) : element;
    if (/^(img|canvas|video|svg)$/.test(element.localName)) {
      if (picture && inView(r) && r.width) pen.drawImage(picture, r.left, r.top, r.width, r.height);
    } else {
      if (clips) {
        pen.beginPath();
        pen.rect(r.left, r.top, r.width, r.height);
        pen.clip();
      }
      for (const child of element.childNodes) {
        if (child.nodeType === Node.TEXT_NODE) words(child, style);
        else if (child.nodeType === Node.ELEMENT_NODE) paint(child);
      }
    }
    pen.restore();
  }
  paint(document.body);
  return sheet;
}

// How far the page shows below the window, CSS pixels. Since version 26, Safari
// on an iPhone draws the page behind its floating toolbar, but ends the window
// above it. It does not say how tall either bar is; 60 is about what the one
// with the clock takes at the top.
function behindToolbar() {
  const version = /iPhone.* Version\/(\d+)/.exec(navigator.userAgent);
  if (!version || Number(version[1]) < 26) return 0;
  const upright = window.innerHeight > window.innerWidth;
  const tall = (upright ? Math.max : Math.min)(screen.width, screen.height);
  return Math.min(160, Math.max(0, tall - window.innerHeight - (upright ? 60 : 0)));
}

// The page's background color.
function paper() {
  const colors = [document.body, document.documentElement]
    .map((node) => getComputedStyle(node).backgroundColor);
  return colors.find((color) => rgba(color)[3] > 0.5) ?? '#fff';
}

export function pageCloth({ flip, fallPace = 0.7, lands = true }) {
  const canvas = document.createElement('canvas');
  canvas.dataset.notCloth = '';
  canvas.setAttribute('aria-hidden', 'true');
  canvas.style.cssText = `position: fixed; inset: 0 auto auto 0; z-index: 1000; display: none;
    touch-action: none; user-select: none; -webkit-user-select: none; -webkit-touch-callout: none;`;
  const gl = canvas.getContext('webgl2', { alpha: true, antialias: true });
  const calm = matchMedia('(prefers-reduced-motion: reduce)');

  let ready; // the promise of `prepare`
  let worker;
  let gpu;
  let detail = 96; // cells along the window's longer side
  let run = 0; // counts sheets, to drop answers about an earlier one
  let answer; // resolves the hanging under way
  let sheet = null; // the sheet in use; see `cover`

  function setUp() {
    gpu = {
      page: program(gl, PAGE_VERTEX, PAGE_FRAGMENT),
      caster: program(gl, SHADOW_VERTEX, SHADOW_FRAGMENT),
      wall: program(gl, WALL_VERTEX, WALL_FRAGMENT),
      shadow: shadowMap(gl),
      picture: texture(gl, gl.LINEAR_MIPMAP_LINEAR, gl.LINEAR),
      points: null,
      uvs: gl.createBuffer(),
      indices: gl.createBuffer(),
      pageArray: gl.createVertexArray(),
      casterArray: gl.createVertexArray(),
      wallArray: gl.createVertexArray(),
      count: 0,
    };
    gl.bindTexture(gl.TEXTURE_2D, gpu.picture);
    const sharp = gl.getExtension('EXT_texture_filter_anisotropic');
    if (sharp) gl.texParameteri(gl.TEXTURE_2D, sharp.TEXTURE_MAX_ANISOTROPY_EXT, 8);
  }

  function ask(message) {
    run++;
    return new Promise((resolve, reject) => {
      answer = { resolve, reject };
      worker.postMessage({ type: 'hang', run, wind: 0, ...message });
    });
  }

  // Loads silk and finds the detail this device can keep up with, ahead of
  // the first use so that it starts at once.
  function prepare() {
    ready ??= (async () => {
      if (!gl) throw new Error('This browser has no WebGL 2.');
      worker = startWorker();
      worker.onerror = (event) => answer?.reject(new Error(event.message || 'the solver could not start'));
      worker.onmessage = ({ data }) => {
        if (data.type === 'failed') answer?.reject(new Error(data.message));
        else if (data.run !== run) return;
        else if (data.type === 'hung') answer.resolve(data);
        else if (sheet) { sheet.busy = false; sheet.ahead = data; }
      };
      const start = matchMedia('(pointer: coarse)').matches ? 64 : 96;
      ({ cells: detail } = await ask({ cells: start, auto: true }));
      setUp();
      document.body.append(canvas);
    })();
    return ready;
  }
  canvas.addEventListener('webglcontextlost', (event) => { event.preventDefault(); finish(); gpu = null; });
  canvas.addEventListener('webglcontextrestored', setUp);

  // Lays a sheet with the page's picture over the page, then flips the page.
  async function cover(landing) {
    await prepare();
    finish();
    if (!gpu) throw new Error('The graphics context was lost.');
    const width = document.documentElement.clientWidth;
    const below = behindToolbar();
    const height = window.innerHeight + below;
    const scale = Math.min(devicePixelRatio || 1, 3, PIXELS_MAX / Math.max(width, height),
      gl.getParameter(gl.MAX_TEXTURE_SIZE) / Math.max(width, height));
    const meters = LONG_SIDE / Math.max(width, height); // per CSS pixel
    const along = landing ? Math.max(32, Math.round(detail * 2 / 3 / 8) * 8) : detail; // folds cost time
    const cells = Math.max(16, 8 * Math.round((along * Math.min(1, width / height)) / 8));
    const shape = { width: width * meters, height: height * meters, gather: 1, fold: 0 };
    const [hung, picture] = await Promise.all([
      ask({ cells, shape, settle: false, lands: landing }), photograph(width, height, scale),
    ]);
    const background = rgba(paper()).slice(0, 3);
    sheet = {
      width, height, shape,
      columns: hung.columns, rows: hung.positions.length / 3 / hung.columns,
      from: hung.positions, to: hung.positions, drawn: hung.positions.slice(),
      ahead: null, span: STEP, busy: false, spare: null,
      debt: 0, last: 0, pace: STEP, age: 0,
      wind: 0, held: new Array(PINS).fill(true), falling: [], steps: 0,
      paper: background.map((c) => c ** 2.2),
      dark: 0.3 * background[0] + 0.6 * background[1] + 0.1 * background[2] < 0.35 ? 1 : 0,
      view: [2 * EYE / shape.width, 2 * EYE / shape.height, EYE, 0],
      frame: 0, frames: [], ended: null, leaving: 0,
      rate: 1, // how fast its time runs
      landing, fallen: -1, // s since it was let go
      flipped: false, // only for a look behind: flip back when it ends
    };
    canvas.width = picture.width;
    canvas.height = picture.height;
    canvas.style.width = `${width}px`;
    canvas.style.height = `${height}px`;
    canvas.style.opacity = 1;
    canvas.style.transition = '';
    upload(picture);
    draw();
    canvas.style.display = 'block';
    if (below) {
      // Safari cuts fixed elements off at the toolbar, but not the page itself.
      Object.assign(canvas.style, { position: 'absolute', top: '0', left: '0' });
      const at = canvas.getBoundingClientRect();
      canvas.style.top = `${-at.top}px`;
      canvas.style.left = `${-at.left}px`;
    }
    flip();
    sheet.flipped = true;
    const done = new Promise((resolve) => { sheet.ended = resolve; });
    sheet.frame = requestAnimationFrame(tick);
    return { sheet, done };
  }

  function upload(picture) {
    gl.bindTexture(gl.TEXTURE_2D, gpu.picture);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, picture);
    gl.generateMipmap(gl.TEXTURE_2D);
    gl.deleteTexture(gpu.points);
    gpu.points = texture(gl, gl.NEAREST, gl.NEAREST);
    gl.texStorage2D(gl.TEXTURE_2D, 1, gl.RGB32F, sheet.columns, sheet.rows);
    const aspect = sheet.height / sheet.width;
    const { uvs, indices } = grid(Math.round(aspect > 1 ? 224 / aspect : 224), aspect);
    gpu.count = indices.length;
    gl.bindVertexArray(null);
    gl.bindBuffer(gl.ARRAY_BUFFER, gpu.uvs);
    gl.bufferData(gl.ARRAY_BUFFER, uvs, gl.STATIC_DRAW);
    for (const [array, owner] of [[gpu.pageArray, gpu.page], [gpu.casterArray, gpu.caster]]) {
      gl.bindVertexArray(array);
      const at = gl.getAttribLocation(owner.program, 'a_uv');
      gl.enableVertexAttribArray(at);
      gl.vertexAttribPointer(at, 2, gl.FLOAT, false, 0, 0);
      gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, gpu.indices);
    }
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, indices, gl.STATIC_DRAW);
    gl.bindVertexArray(null);
  }

  function bind(unit, what) {
    gl.activeTexture(gl.TEXTURE0 + unit);
    gl.bindTexture(gl.TEXTURE_2D, what);
  }

  function draw() {
    if (!gpu || gl.isContextLost()) return;
    const { page, caster, wall } = gpu;
    bind(0, gpu.points);
    gl.texSubImage2D(gl.TEXTURE_2D, 0, 0, 0, sheet.columns, sheet.rows, gl.RGB, gl.FLOAT, sheet.drawn);
    bind(1, null);
    gl.bindFramebuffer(gl.FRAMEBUFFER, gpu.shadow.target);
    gl.viewport(0, 0, SHADOW_SIZE, SHADOW_SIZE);
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
    gl.clear(gl.DEPTH_BUFFER_BIT);
    gl.useProgram(caster.program);
    gl.uniform1i(caster.at.points, 0);
    gl.bindVertexArray(gpu.casterArray);
    gl.drawElements(gl.TRIANGLES, gpu.count, gl.UNSIGNED_INT, 0);

    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.viewport(0, 0, canvas.width, canvas.height);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    bind(1, gpu.shadow.map);
    bind(2, gpu.picture);
    gl.useProgram(page.program);
    gl.uniform1i(page.at.points, 0);
    gl.uniform1i(page.at.shadow, 1);
    gl.uniform1i(page.at.page, 2);
    gl.uniform4fv(page.at.view, sheet.view);
    gl.uniform3fv(page.at.paper, sheet.paper);
    gl.uniform1f(page.at.dark, sheet.dark);
    gl.uniform1f(page.at.fabric, Math.min(1, sheet.age / 0.25));
    gl.uniform1f(page.at.threads, canvas.width / 5);
    gl.bindVertexArray(gpu.pageArray);
    gl.drawElements(gl.TRIANGLES, gpu.count, gl.UNSIGNED_INT, 0);

    gl.useProgram(wall.program);
    gl.uniform1i(wall.at.shadow, 1);
    gl.uniform4fv(wall.at.view, sheet.view);
    gl.uniform4f(wall.at.pool, 0, 0, 0, 0.28 * Math.min(1, sheet.age / 0.25));
    gl.uniform2f(wall.at.wall, WALL, 0);
    gl.bindVertexArray(gpu.wallArray);
    gl.drawArrays(gl.TRIANGLES, 0, 3);
    gl.bindVertexArray(null);
  }

  // Asks for the next state, letting go of the next pin when it is time.
  function request() {
    if (sheet.busy || sheet.ahead) return;
    const steps = Math.min(3, Math.max(1, Math.round(sheet.pace / STEP)));
    for (let k = 0; k < steps; k++) {
      sheet.steps++;
      if (sheet.falling.length && sheet.steps % 3 === 0) hold(sheet.falling.shift(), false);
    }
    sheet.busy = true;
    const { spare } = sheet;
    sheet.spare = null;
    worker.postMessage(
      { type: 'step', run, winds: new Array(steps).fill(sheet.wind), spare },
      spare ? [spare.buffer] : [],
    );
  }

  function tick(now) {
    const s = sheet;
    s.frame = requestAnimationFrame(tick);
    if (s.last) {
      const passed = (now - s.last) / 1000;
      s.frames.push(1000 * passed);
      s.pace += 0.1 * (Math.min(passed, 0.1) - s.pace);
      s.debt += s.rate * passed;
      s.age += Math.min(passed, 0.1);
      if (s.landing && s.fallen >= 0) {
        s.fallen += s.rate * Math.min(passed, 0.1);
        const t = Math.min(1, s.fallen / 0.8);
        s.view[3] = -LOOK_DOWN * t * t * (3 - 2 * t);
      }
    }
    s.last = now;
    if (s.debt >= s.span && s.ahead) {
      if (s.from !== s.to) s.spare = s.from;
      s.from = s.to;
      s.to = s.ahead.positions;
      s.debt -= s.span;
      s.span = s.ahead.steps * STEP;
      if (s.ahead.top < -0.5 * s.shape.height - (s.landing ? 0.3 : 0.15)) { finish(); return; }
      s.ahead = null;
    }
    s.debt = Math.min(s.debt, s.span);
    request();
    const alpha = s.debt / s.span;
    for (let i = 0; i < s.drawn.length; i++) s.drawn[i] = s.from[i] + alpha * (s.to[i] - s.from[i]);
    draw();
  }

  // Takes the sheet away at once.
  function finish() {
    if (!sheet) return;
    const { ended, frame, leaving, flipped } = sheet;
    cancelAnimationFrame(frame);
    clearTimeout(leaving);
    canvas.style.display = 'none';
    sheet = null;
    if (flipped) flip();
    ended?.();
  }
  window.addEventListener('resize', () => {
    // Phones resize the window as their toolbars slide away.
    if (sheet && document.documentElement.clientWidth !== sheet.width) finish();
  });

  function hold(pin, held) {
    if (sheet.held[pin] === held) return;
    sheet.held[pin] = held;
    worker.postMessage({ type: 'pin', pin });
  }

  // Lets the sheet fall, coming off its pins from the right.
  function fall() {
    if (sheet.fallen >= 0) return; // letting go of the cord asks again
    worker.postMessage({ type: 'release' });
    canvas.style.pointerEvents = 'none'; // the page behind is live already
    sheet.wind = sheet.landing ? -0.6 : 1.4; // toward the page behind, to fold up there
    sheet.rate = fallPace;
    sheet.flipped = false;
    sheet.falling = sheet.held.map((held, pin) => (held ? pin : -1)).filter((pin) => pin >= 0).reverse();
    sheet.fallen = 0;
    sheet.leaving = sheet.landing
      ? setTimeout(openFloor, 1000 * HEAP_TIME / fallPace) : setTimeout(finish, 5000 / fallPace);
  }

  function openFloor() {
    worker.postMessage({ type: 'open' });
    sheet.leaving = setTimeout(finish, 3000 / fallPace);
  }

  function fade(ms) {
    canvas.style.transition = `opacity ${ms}ms`;
    canvas.style.opacity = 0;
    sheet.leaving = setTimeout(finish, ms);
  }

  // Hangs the sheet back up and turns it into the page again.
  function putBack() {
    const s = sheet;
    worker.postMessage({ type: 'release' });
    canvas.style.pointerEvents = 'none';
    s.wind = 0;
    for (let pin = 0; pin < PINS; pin++) hold(pin, true);
    s.leaving = setTimeout(() => {
      flip();
      s.flipped = false;
      fade(350);
    }, 700);
  }

  // Where a point of the window lies at depth z.
  const place = (x, y, z) => [
    (x / sheet.width * 2 - 1) * (EYE - z) / sheet.view[0],
    (1 - y / sheet.height * 2) * (EYE - z) / sheet.view[1], z,
  ];
  // How far a pull of so many pixels brings the cloth toward the viewer, m.
  const lift = (distance) => Math.min(0.3, (0.5 * distance * LONG_SIDE) /
    Math.max(sheet.width, sheet.height));

  async function plain() {
    flip();
  }

  // The page falls off. Resolves when it is gone.
  async function drop() {
    if (calm.matches) return plain();
    let covered;
    try { covered = await cover(lands); } catch { return plain(); }
    canvas.style.pointerEvents = 'none';
    fall();
    return covered.done;
  }

  // Peels the page off by hand, starting at a point near its top right.
  // Returns { move(x, y), end() }: end() drops the page if it was pulled far
  // enough, and otherwise puts it back.
  function peel(startX, startY) {
    let at = [startX, startY];
    let ended = false;
    let held = null; // the sheet, once it is there
    const update = () => {
      if (!held || held !== sheet || held.falling.length) return;
      const distance = Math.hypot(at[0] - startX, at[1] - startY);
      worker.postMessage({ type: 'pull', at: place(at[0], at[1], lift(distance)) });
      const loose = Math.floor((distance - 20) / (0.05 * held.height));
      for (let k = 0; k < PINS; k++) hold(PINS - 1 - k, k >= loose);
      if (loose >= PINS) fall();
    };
    const settle = () => {
      if (!held || held !== sheet || held.falling.length) return;
      const loose = held.held.filter((pinned) => !pinned).length;
      if (loose >= 3) fall();
      else if (loose < PINS) putBack();
    };
    if (calm.matches) return { move() {}, end() { flip(); } };
    cover(lands).then(() => {
      held = sheet;
      worker.postMessage({ type: 'grab', at: place(startX, startY, 0) });
      update();
      if (ended) settle();
    }, () => flip());
    return {
      move(x, y) { at = [x, y]; update(); },
      end() { ended = true; settle(); },
    };
  }

  // Leaves the page hanging as cloth, to be pulled anywhere, until stop().
  async function play() {
    const { done } = await cover(false);
    canvas.style.pointerEvents = 'auto';
    sheet.wind = 0.5;
    return { done, stop() { if (sheet) putBack(); } };
  }

  let grip = null; // { id, x, y, z }
  canvas.addEventListener('pointerdown', (event) => {
    if (grip || !sheet || event.button > 0) return;
    const [x, y] = place(event.clientX, event.clientY, EYE - 1);
    const distance = raycast(sheet, 0, EYE, x, y);
    if (distance < 0) return;
    const z = EYE - distance;
    grip = { id: event.pointerId, x: event.clientX, y: event.clientY, z };
    worker.postMessage({ type: 'grab', at: place(event.clientX, event.clientY, z) });
    canvas.setPointerCapture(event.pointerId);
    canvas.style.cursor = 'grabbing';
  });
  canvas.addEventListener('pointermove', (event) => {
    if (!sheet || grip?.id !== event.pointerId) return;
    const distance = Math.hypot(event.clientX - grip.x, event.clientY - grip.y);
    worker.postMessage({ type: 'pull', at: place(event.clientX, event.clientY, grip.z + lift(distance)) });
  });
  for (const type of ['pointerup', 'pointercancel']) {
    canvas.addEventListener(type, (event) => {
      if (grip?.id !== event.pointerId) return;
      grip = null;
      canvas.style.cursor = 'grab';
      worker.postMessage({ type: 'release' });
    });
  }
  canvas.addEventListener('wheel', (event) => event.preventDefault(), { passive: false });
  canvas.style.cursor = 'grab';

  return {
    prepare, drop, peel, play,
    get active() { return sheet !== null; },
    get frames() { return sheet?.frames ?? []; },
    get detail() { return detail; },
  };
}

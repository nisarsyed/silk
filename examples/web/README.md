# Browser demo

A hanging cloth to pull around, and a speed test for the device it runs on.
It needs [Emscripten](https://emscripten.org/) to build, and a browser with
WebGL 2 and WebAssembly SIMD to run (Safari 16.4 or later).

```sh
emcmake cmake --preset web
cmake --build --preset web
python3 -m http.server --directory build/web/web 8137
```

Then open <http://localhost:8137>. `?text=hello` prints other text on the
cloth, and `?cells=96` starts with a finer one.

To try it on a phone, serve it over `https`. On iOS 27, Safari does not
compile code on plain `http` pages
([WebKit bug 324968](https://bugs.webkit.org/show_bug.cgi?id=324968)), and
silk then runs 10 to 30 times slower. `localhost` is not affected on a Mac.

- `web.c`: the functions the page calls, and the scene.
- `silk-worker.js`: runs silk on its own thread, and picks a cloth size that
  suits the device.
- `silk.js`: draws with WebGL 2 and handles dragging. The mesh it draws is a
  smooth surface through the simulated points, computed in the vertex shader.
  It has no dependencies; `mount(canvas, { text })` is all another page needs.
- `index.html`: the page around it.
- `page-cloth.js` and `page.html`: a page that turns to cloth itself, at
  <http://localhost:8137/page.html>. Pull the cord and the page folds
  up into a heap and drops out of view, with the other theme behind it;
  `?land=0` lets it fall straight through instead. It draws text, boxes and pictures onto the
  cloth, but not pseudo-elements, form fields or CSS transforms.
- `silk-ball.js` and `ball.html`: a sheet over a ball you can drag, at
  <http://localhost:8137/ball.html>.

The preset also builds silk's test suite; `ctest --preset web` runs it.

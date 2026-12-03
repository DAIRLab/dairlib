#!/usr/bin/env python3
"""The figure window of the visualizers' figure mode (--figure_mode).

Opens a Meshcat page in its own Chrome window, controlled over the DevTools
protocol. In that window:
  - The Scene panel's visibility checkboxes belong to you. Once you click one,
    the visualizer's own show/hide commands and redraws no longer change that
    object, and an object the visualizer deletes and draws again comes back
    the way you left it. Reloading the page keeps your choices.
  - Captures render the window's current view to a PNG at the requested size,
    without the grid and axes (and without the background gradient, for
    "white"), supersampled and downsampled for smooth edges.

The visualizer starts this script and writes capture requests to its stdin,
one JSON object per line:
  {"output": PATH, "width": W, "height": H, "supersample": S, "white": BOOL}
The script, and its window, exit when the visualizer closes stdin.

Needs google-chrome (or chromium) and Pillow.
"""

import argparse
import base64
import fcntl
import io
import json
import os
import select
import shutil
import subprocess
import sys
import tempfile
import time

from PIL import Image

CHROMES = ["google-chrome", "google-chrome-stable", "chromium-browser",
           "chromium"]

# Installed in the Meshcat page (now and on every reload): makes the Scene
# panel's visibility checkboxes win over the server.
USER_VISIBILITY_PATCH = r"""
(() => {
  const install = () => {
    if (typeof viewer === "undefined" || !viewer.scene_tree) return false;
    if (viewer.__figure_patched) return true;
    viewer.__figure_patched = true;
    const KEY = "meshcat_figure_user_visibility";
    let saved = {};
    try { saved = JSON.parse(sessionStorage.getItem(KEY) || "{}"); } catch (e) {}
    const user = new Map(Object.entries(saved));
    const persist = () => {
      try { sessionStorage.setItem(KEY, JSON.stringify(Object.fromEntries(user))); }
      catch (e) {}
    };
    const P = viewer.scene_tree.constructor.prototype;
    const original = {set_property: P.set_property, set_object: P.set_object,
                      add_child: P.add_child, create_controls: P.create_controls};
    window.__figure_original_set_property = original.set_property;
    // A node's path: names up the tree of SceneNodes (not three.js objects,
    // which set_object replaces).
    const path_of = node => node.__figure_parent === undefined ? "" :
        path_of(node.__figure_parent) + "/" + node.__figure_name;
    const apply = node => {
      const path = path_of(node);
      if (user.has(path)) {
        const visible = user.get(path);
        node.object.visible = visible;
        if (node.vis_controller) node.vis_controller.updateDisplay();
        node.folder.domElement.classList.toggle(
            "meshcat-hidden-scene-element", !visible);
      }
      for (const child of Object.values(node.children)) apply(child);
    };
    const hook = node => {
      if (!node.vis_controller) return;
      node.vis_controller.onChange(visible => {
        user.set(path_of(node), visible);
        persist();
        node.on_update();
      });
    };
    const adopt = node => {
      for (const [name, child] of Object.entries(node.children)) {
        child.__figure_parent = node;
        child.__figure_name = name;
        adopt(child);
      }
    };
    P.create_controls = function () {
      original.create_controls.call(this);
      hook(this);
    };
    P.add_child = function (object) {
      const child = original.add_child.call(this, object);
      child.__figure_parent = this;
      child.__figure_name = object.name;
      adopt(child);
      apply(child);
      return child;
    };
    P.set_object = function (object) {
      original.set_object.call(this, object);
      apply(this);
    };
    P.set_property = function (property, value, path) {
      if (property === "visible" && user.has(path_of(this))) return;
      return original.set_property.call(this, property, value, path);
    };
    // Nodes that existed before the patch.
    const hook_all = node => {
      hook(node);
      for (const child of Object.values(node.children)) hook_all(child);
    };
    adopt(viewer.scene_tree);
    hook_all(viewer.scene_tree);
    apply(viewer.scene_tree);
    return true;
  };
  if (!install()) {
    const timer = setInterval(() => { if (install()) clearInterval(timer); }, 50);
  }
})();
"""

CAPTURE = r"""
(() => {
  const s = %s;
  const set = window.__figure_original_set_property ||
              viewer.scene_tree.constructor.prototype.set_property;
  const names = ["Grid", "Axes"].concat(s.white ? ["Background"] : []);
  const nodes = names.map(name => viewer.scene_tree.find([name]));
  const before = nodes.map(node => node.object.visible);
  nodes.forEach(node => set.call(node, "visible", false, [node]));
  try {
    const ratio = viewer.renderer.getPixelRatio();
    return viewer.capture_image(s.width / ratio, s.height / ratio);
  } finally {
    nodes.forEach((node, i) => set.call(node, "visible", before[i], [node]));
  }
})()
"""


class DevTools:
    """A Chrome showing `url`, driven over --remote-debugging-pipe."""

    def __init__(self, chrome, url, headless, width=1600, height=1000):
        self.profile = tempfile.mkdtemp(prefix="meshcat_figure_")
        to_chrome, self._write = os.pipe()
        self._read, from_chrome = os.pipe()
        # Park the child's ends above fd 4 so placing them on 3 and 4 cannot
        # clobber one another.
        child_in = fcntl.fcntl(to_chrome, fcntl.F_DUPFD, 10)
        child_out = fcntl.fcntl(from_chrome, fcntl.F_DUPFD, 10)
        for fd in (to_chrome, from_chrome):
            os.close(fd)

        def place_pipes():
            os.dup2(child_in, 3)
            os.dup2(child_out, 4)

        args = [chrome, "--remote-debugging-pipe", "--no-first-run",
                "--no-default-browser-check", "--disable-extensions",
                f"--user-data-dir={self.profile}",
                f"--window-size={width},{height}"]
        if headless:
            args += ["--headless=new", "--use-angle=swiftshader",
                     "--enable-unsafe-swiftshader", "--hide-scrollbars", url]
        else:
            # The flag only matters without a GPU (software WebGL fallback).
            args += ["--enable-unsafe-swiftshader", f"--app={url}"]
        self.process = subprocess.Popen(
            args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            preexec_fn=place_pipes, pass_fds=(3, 4))
        os.close(child_in)
        os.close(child_out)
        self._buffer = b""
        self._next_id = 0
        self.session = None
        self.alive = True
        self._attach(url)

    def close(self):
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(5)
            except subprocess.TimeoutExpired:
                self.process.kill()
        for fd in (self._read, self._write):
            try:
                os.close(fd)
            except OSError:
                pass
        shutil.rmtree(self.profile, ignore_errors=True)
        self.alive = False

    def fileno(self):
        return self._read

    def drain(self):
        """Reads (and drops) pending events; notices a closed Chrome."""
        while select.select([self._read], [], [], 0)[0]:
            chunk = os.read(self._read, 1 << 20)
            if not chunk:
                self.alive = False
                return
            self._buffer += chunk
            while b"\0" in self._buffer:
                message, self._buffer = self._buffer.split(b"\0", 1)
                event = json.loads(message)
                if (event.get("method") == "Target.detachedFromTarget" and
                        event.get("params", {}).get("sessionId") ==
                        self.session):
                    self.alive = False

    def _message(self, deadline):
        while b"\0" not in self._buffer:
            ready, _, _ = select.select([self._read], [], [],
                                        max(0, deadline - time.time()))
            chunk = os.read(self._read, 1 << 20) if ready else b""
            if not chunk:
                self.alive = False
                raise RuntimeError("the figure window's Chrome stopped")
            self._buffer += chunk
        message, self._buffer = self._buffer.split(b"\0", 1)
        return json.loads(message)

    def call(self, method, timeout=30, session=True, **params):
        self._next_id += 1
        request = {"id": self._next_id, "method": method, "params": params}
        if session and self.session is not None:
            request["sessionId"] = self.session
        try:
            os.write(self._write, json.dumps(request).encode() + b"\0")
        except OSError:
            self.alive = False
            raise RuntimeError("the figure window's Chrome stopped")
        deadline = time.time() + timeout
        while True:
            reply = self._message(deadline)
            if reply.get("id") == self._next_id:
                if "error" in reply:
                    raise RuntimeError(f"{method}: {reply['error']}")
                return reply.get("result", {})

    def _attach(self, url, timeout=30):
        deadline = time.time() + timeout
        while True:
            targets = self.call("Target.getTargets", session=False)
            pages = [t for t in targets["targetInfos"] if t["type"] == "page"]
            meshcat = [t for t in pages
                       if t["url"].startswith(url.rstrip("/"))]
            if meshcat or (pages and time.time() > deadline - 20):
                pages = meshcat or pages
                break
            if time.time() > deadline:
                raise RuntimeError("Chrome opened no page")
            time.sleep(.1)
        self.session = self.call("Target.attachToTarget", session=False,
                                 targetId=pages[0]["targetId"],
                                 flatten=True)["sessionId"]
        self.call("Page.enable")
        self.call("Page.addScriptToEvaluateOnNewDocument",
                  source=USER_VISIBILITY_PATCH)
        while not self.ensure_patch() and time.time() < deadline:
            time.sleep(.1)

    def ensure_patch(self):
        """Installs the checkbox patch once the Meshcat viewer exists (after
        the first load and any reload); returns whether it is installed."""
        state = self.evaluate("typeof viewer === 'undefined' || "
                              "!viewer.scene_tree ? 'none' : "
                              "viewer.__figure_patched ? 'patched' : 'ready'")
        if state == "ready":
            self.evaluate(USER_VISIBILITY_PATCH)
            state = "patched"
        return state == "patched"

    def evaluate(self, expression, timeout=30):
        result = self.call("Runtime.evaluate", timeout=timeout,
                           expression=expression, returnByValue=True,
                           awaitPromise=True)
        if "exceptionDetails" in result:
            raise RuntimeError(
                f"javascript failed: {result['exceptionDetails']}")
        return result["result"].get("value")


def capture(window, request):
    window.ensure_patch()
    width, height = int(request["width"]), int(request["height"])
    supersample = max(1, int(request.get("supersample", 1)))
    if not window.evaluate("typeof viewer !== 'undefined' && "
                           "!!viewer.connection && "
                           "viewer.connection.readyState === 1"):
        raise RuntimeError("the figure window is not connected to Meshcat")
    settings = {"width": width * supersample, "height": height * supersample,
                "white": bool(request.get("white"))}
    data_url = window.evaluate(CAPTURE % json.dumps(settings), timeout=60)
    prefix = "data:image/png;base64,"
    if not data_url or not data_url.startswith(prefix):
        raise RuntimeError("Meshcat returned no image")
    image = Image.open(io.BytesIO(base64.b64decode(data_url[len(prefix):])))
    if image.size != (width, height):
        image = image.resize((width, height), Image.LANCZOS)
    output = request["output"]
    os.makedirs(os.path.dirname(os.path.abspath(output)), exist_ok=True)
    image.save(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("--url", required=True, help="Meshcat page URL")
    parser.add_argument("--headless", action="store_true",
                        help="no window (tests, machines without a display)")
    parser.add_argument("--chrome", default=None)
    args = parser.parse_args()
    chrome = args.chrome or next(
        (c for c in CHROMES if shutil.which(c)), None)
    if chrome is None:
        sys.exit("meshcat_figure_browser: no chrome/chromium found")

    def open_window():
        try:
            return DevTools(chrome, args.url, args.headless)
        except Exception as error:
            print(f"[figure mode] could not open the figure window: {error}",
                  flush=True)
            return None

    window = open_window()
    try:
        while True:
            fds = [sys.stdin] + ([window] if window and window.alive else [])
            ready, _, _ = select.select(fds, [], [], 1.0)
            if window and window in ready:
                window.drain()
                if not window.alive:
                    print("[figure mode] The figure window was closed; the "
                          "next capture reopens it.", flush=True)
            if window and window.alive:
                try:
                    window.ensure_patch()
                except RuntimeError:
                    pass  # Noticed by drain() or the next capture.
            if sys.stdin not in ready:
                continue
            line = sys.stdin.readline()
            if not line:
                return  # The visualizer exited.
            if not line.strip():
                continue
            request = json.loads(line)
            if window is None or not window.alive:
                if window:
                    window.close()
                window = open_window()
                print("[figure mode] Reopened the figure window: set up the "
                      "view and capture again.", flush=True)
                continue
            try:
                capture(window, request)
                print(f"[figure mode] saved {request['output']}", flush=True)
            except Exception as error:
                print(f"[figure mode] capture failed: {error}", flush=True)
    finally:
        if window:
            window.close()


if __name__ == "__main__":
    main()

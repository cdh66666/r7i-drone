"use strict";
// Execute the actual input handlers with a tiny virtual DOM and an inert fetch.
// No browser, timers, server, radio, or persistent storage are needed.
const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");
const TurnInput = require("../web/turn.js");

const elements = new Map();
const listeners = {};
function button(id) {
  if (!elements.has(id)) {
    elements.set(id, {
      dataset: { key: id },
      style: { removeProperty() {} },
      setPointerCapture() {},
      addEventListener(type, fn) {
        this["on" + type] = fn;
      },
    });
  }
  return elements.get(id);
}

let now = 1000;
let posts = [];
const scenarios = [];
const page = vm.createContext({
  TurnInput,
  document: {
    hidden: false,
    getElementById: button,
    querySelectorAll: (s) => (s === "[data-key]" ? ["q", "e"].map(button) : []),
    addEventListener(type, fn) {
      listeners[type] = fn;
    },
  },
  window: {
    addEventListener(type, fn) {
      listeners[type] = fn;
    },
  },
  crypto: { randomUUID: () => "fixture" },
  performance: { now: () => now },
  URLSearchParams,
  AbortSignal: { timeout() {} },
  setInterval() {},
  setTimeout() {},
  fetch(url, options) {
    // The production request function still builds the URL, method and header.
    if (options.method === "POST") {
      posts.push({ url, header: options.headers["X-R7i"] });
    }
    return new Promise(() => {});
  },
});
const script = fs.readFileSync(require.resolve("../web/app.js"), "utf8");
vm.runInContext(script, page, { filename: "web/app.js" });
const run = (s) => vm.runInContext(s, page);
run(
  "render = () => {}; session = 101; sessionBoot = 42; st = {boot:42,online:true, owner:true, arm:1, armSeq:101, hov:1, udpAgeMs:2, imuAge:1, yaw:0}; seen=clock()",
);
assert.ok(run("turn instanceof TurnInput"));

function sample(name, direction, mode = 1) {
  assert.ok(posts.length, name + " did not send a command");
  const last = new URL(posts.at(-1).url, "http://127.0.0.1:8090");
  if (mode === 0) {
    assert.equal(last.pathname, "/api/stop", name);
  } else {
    assert.equal(last.pathname, "/api/thr", name);
    assert.ok(last.searchParams.has("y"), name);
    assert.equal(Math.sign(Number(last.searchParams.get("y"))), direction, name);
    assert.equal(Number(last.searchParams.get("h")), mode, name);
  }
  scenarios.push({ name, direction, mode, posts });
  posts = [];
}

function feedback(ms, yaw, imuAge = 1) {
  now += ms;
  run("seen=clock(); st.imuAge=" + imuAge + "; st.yaw=" + yaw);
}
const pressKey = (code, key, down = true) =>
  listeners[down ? "keydown" : "keyup"]({ code, key, preventDefault() {} });
const pointer = { button: 0, pointerId: 1, preventDefault() {} };

for (const [k, direction] of [
  ["q", -1],
  ["e", 1],
]) {
  const el = button(k);
  const arrow = k === "q" ? "ArrowLeft" : "ArrowRight";
  const code = "Key" + k.toUpperCase();
  feedback(20, 177 * direction);
  el.onpointerdown(pointer);
  // Both edges precede the same 20 ms radio tick.
  feedback(4, 177 * direction);
  el.onpointerup(pointer);
  el.onlostpointercapture(pointer);
  sample(k + "-tap", direction);
  feedback(120, -178 * direction);
  run("command()");
  sample(k + "-wrap", direction);
  feedback(120, -173 * direction);
  run("command()");
  sample(k + "-target", 0);

  feedback(20, 0);
  pressKey(arrow, arrow);
  sample(k + "-arrow", direction);
  feedback(700, 15 * direction);
  run("command()");
  sample(k + "-hold", direction);
  pressKey(arrow, arrow, false);
  sample(k + "-release", 0);

  pressKey(code, "Process");
  sample(k + "-ime", direction);
  listeners.blur();
  sample(k + "-blur", 0);
  el.onpointerdown(pointer);
  el.onpointercancel(pointer);
  sample(k + "-cancel", 0);

  el.onclick({ detail: 0 });
  sample(k + "-click", direction);
  feedback(100, 10 * direction);
  run("command()");
  sample(k + "-reverse-feedback", 0);

  el.onpointerdown(pointer);
  feedback(600, 10 * direction);
  run("command()");
  sample(k + "-no-response", 0);
  el.onpointerup(pointer);
  el.onclick({ detail: 0 });
  feedback(1250, 12 * direction);
  run("command()");
  sample(k + "-timeout", 0);
}

pressKey("KeyE", "e");
pressKey("KeyQ", "q");
sample("opposed", 0);
listeners.blur();
feedback(10, 0);
pressKey("KeyE", "e");
feedback(10, 1, 20);
run("command()");
sample("stale-imu", 0);
listeners.blur();
feedback(10, 1);
pressKey("KeyE", "e");
page.document.hidden = true;
listeners.visibilitychange();
sample("hidden", 0);
page.document.hidden = false;
pressKey("KeyQ", "q");
button("land").onclick();
pressKey("KeyE", "e");
run("command()");
sample("landing", 0, 2);
pressKey("Space", " ");
sample("stop", 0, 0);
// Keep telemetry recovery separate from yaw_chain.py's healthy radio sequence.
async function checkGaps() {
  const beacons = [];
  page.navigator = {
    sendBeacon(url) {
      beacons.push(url);
    },
  };
  let state;
  page.fetch = async (url, { method }) => {
    if (method === "POST") posts.push(new URL(url, "http://localhost"));
    if (!state) throw new Error("No local connection");
    return { ok: true, json: async () => (method === "GET" ? state : { ok: 1 }) };
  };
  const healthy = {
    boot: 42,
    armSeq: 101,
    seq: 101,
    owner: true,
    arm: 1,
    hov: 1,
    cmdHover: 1,
    online: true,
    yaw: 0,
    udpAgeMs: 12,
    recoveryId: 0,
    imuAge: 1,
    cmdAltCm: 45,
    altEst: 138,
    ms: 1855924,
  };
  async function poll(d) {
    state = d;
    await run("poll()");
  }
  async function begin() {
    await poll(healthy);
    run("session=101; sessionBoot=42; goal=55; land=false;");
    pressKey("KeyQ", "q");
    pressKey("KeyW", "w");
    assert.ok(run("keys.size===2"));
    posts = [];
  }
  await begin();
  now += 349;
  await poll({ ...healthy, udpAgeMs: 424, controlPaused: true, requiresNeutral: true, recoveryId: 1 });
  pressKey("KeyA", "a");
  run("command()");
  assert.equal(beacons.length, 0);
  assert.equal(posts.length, 0);
  assert.ok(run("session===101 && keys.size===0 && turn.rate===0 && !flying()"));
  now += 73;
  const restored = { ...healthy, ms: 1856332, requiresNeutral: true, recoveryId: 1 };
  await poll(restored);
  assert.equal(posts.length, 1);
  const neutral = posts[0].searchParams;
  for (const key of ["v", "r", "p", "y"]) assert.equal(neutral.get(key), "0");
  assert.equal(neutral.get("recovery"), "1");
  assert.equal(neutral.get("a"), "45");
  assert.equal(neutral.get("h"), "1");
  pressKey("KeyD", "d");
  assert.equal(posts.length, 1);
  await poll({ ...restored, requiresNeutral: false });
  assert.ok(run("flying() && keys.size===0"));
  await poll({ ...restored, requiresNeutral: false, hov: 2, fault: 1 });
  run("command()");
  assert.equal(posts.at(-1).searchParams.get("h"), "2");
  await poll({ ...healthy, owner: false });
  assert.ok(run("session===null"));
  assert.equal(beacons.length, 0);
  await begin();
  await poll({ ...healthy, boot: 51 });
  assert.ok(run("session===null && keys.size===0"));
  await begin();
  await poll({ ...healthy, armSeq: 102 });
  assert.ok(run("session===null"));
  await begin();
  listeners.pagehide();
  assert.match(beacons.pop(), /reason=pagehide$/);
  assert.ok(run("session===null"));
  await begin();
  now += 385;
  await poll(null);
  assert.equal(beacons.length, 0);
  assert.ok(run("keys.size===0 && !mine()"));
  now += 120;
  await poll(null);
  assert.match(beacons.pop(), /reason=ui_timeout$/);
  assert.ok(run("session===null"));
}
checkGaps()
  .then(() => process.stdout.write(JSON.stringify(scenarios)))
  .catch((e) => {
    console.error(e);
    process.exitCode = 1;
  });

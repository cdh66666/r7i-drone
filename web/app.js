"use strict";
const $ = (id) => document.getElementById(id),
  all = (s) => [...document.querySelectorAll(s)];
const cid = crypto.randomUUID(),
  clock = () => performance.now(),
  fmt = (v, n = 1, u = "") => (Number.isFinite(v) ? v.toFixed(n) + u : "—");
const text = (id, value) => {
  const e = $(id);
  if (e.textContent !== value) e.textContent = value;
};
const setActive = (id, on) => $(id).classList.toggle("on", on);
let st = {},
  flow = {},
  tab = "flight",
  seen = 0,
  session = null,
  sessionBoot = null,
  arming = false,
  serial = 0,
  frame = 0,
  goal = 45,
  land = false;
let notice = "",
  until = 0,
  historyData = [],
  play = false,
  playAt = 0,
  live = [],
  hold = null,
  cam = false,
  camUserChoice = false,
  boost = false,
  busyRec = false;
const turn = new TurnInput();
let originYaw = null;
const keys = new Set(),
  stats = [
    "IMU · Hz",
    "测距 · Hz",
    "光流 · Hz",
    "光流 ΔX / ΔY",
    "位置帧龄 · ms",
    "光流权重",
    "指令 / 千分比",
    "无线信道",
    "往返 · ms",
    "控制耗时 · µs",
    "机端偏航指令 · °/s",
    "机端偏航角速度 · °/s",
    "测距状态码",
    "飞控故障码",
    "反馈落后 · 帧",
    "指令确认 · ms",
    "跳过旧包 · 个",
    "横滚目标 · °",
    "俯仰目标 · °",
    "惯导读取 · µs",
    "控制计算 · µs",
    "电机输出 · µs",
    "电量 · %",
    "电机均衡 · %",
    "地图覆盖 · %",
    "返航距 · m",
    "栈余量 C/V",
  ];
$("stats").innerHTML = stats
  .map((s, i) => "<div>" + s + '<strong id="v' + i + '">—</strong></div>')
  .join("");
const faultText = [
  "",
  "控制链路超时",
  "倾斜保护",
  "惯导超时",
  "测距或离地异常",
  "驱动异常",
  "估计状态异常",
  "光流超时",
];
const alive = () => st.online && Number.isFinite(st.udpAgeMs) && clock() - seen + st.udpAgeMs < 350;
// A missing telemetry update is not a page exit. The station owns both deadlines.
const owns = () =>
  session !== null && st.owner && sessionBoot === st.boot && session === st.armSeq && st.arm === 1;
const mine = () => owns() && alive() && !st.controlPaused;
const flying = () => mine() && st.hov === 1 && !land && !st.requiresNeutral && !st.fault;
// 定点模式的两个通道编码坐标，不能把手飞速度键当作绝对位置。
const planarKey = (k) => ["w", "a", "s", "d"].includes(k);
function release(reason) {
  resetLocal();
  navigator.sendBeacon("/api/stop?unload=1&cid=" + cid + "&reason=" + reason);
}
function clearMotion() {
  boost = false;
  keys.clear();
  turn.clear();
  cancelHold();
}
const mayLaunch = () =>
  !document.hidden &&
  tab === "flight" &&
  alive() &&
  st.canArm &&
  !flow.active &&
  !arming &&
  !session &&
  !busyRec;
function warn(s, ms = 4500) {
  notice = s;
  until = clock() + ms;
  render();
}
async function request(url, post = false, timeout = 1500) {
  const r = await fetch(url, {
    cache: "no-store",
    method: post ? "POST" : "GET",
    headers: post ? { "X-R7i": "1" } : {},
    signal: AbortSignal.timeout(timeout),
  });
  const d = await r.json();
  if (!r.ok || d.ok === 0) throw Error(d.err || "操作未确认");
  return d;
}
function resetLocal() {
  ++serial;
  session = sessionBoot = null;
  originYaw = null;
  arming = false;
  clearMotion();
  goal = 45;
  land = false;
}
async function emergency() {
  resetLocal();
  warn("已请求急停，等待机端回读", 3000);
  try {
    const r = await request("/api/stop", true, 1800);
    warn(r.confirmed ? "机端已回报锁定、四路指令归零" : "尚未确认停机");
  } catch (e) {
    warn("急停未确认 · " + e.message, 12000);
  }
}
$("stop").onclick = emergency;
function cancelHold() {
  hold = null;
  $("launch").style.removeProperty("--hold");
}
function startHold() {
  if (!mayLaunch() || hold !== null) return;
  hold = clock();
  const token = st.armToken;
  function tick() {
    if (hold === null) return;
    if (!mayLaunch() || st.armToken !== token || document.hidden) return cancelHold();
    const t = (clock() - hold) / 1200;
    $("launch").style.setProperty("--hold", Math.min(1, t));
    if (t < 1) requestAnimationFrame(tick);
    else {
      cancelHold();
      takeOff(token);
    }
  }
  requestAnimationFrame(tick);
}
async function takeOff(token) {
  if (!mayLaunch()) return;
  const id = ++serial;
  arming = true;
  goal = 45;
  land = false;
  render();
  try {
    const ack = await request("/api/arm?on=1&cid=" + cid + "&token=" + encodeURIComponent(token), true);
    if (serial !== id) return;
    const confirm = await request("/api/state?cid=" + cid, false, 300);
    if (serial !== id) return;
    if (
      document.hidden ||
      !confirm.canHover ||
      !confirm.owner ||
      confirm.arm !== 1 ||
      confirm.armSeq !== ack.armSeq ||
      confirm.boot !== st.boot
    )
      throw Error(confirm.hoverBlock || "未通过起飞复核");
    session = ack.armSeq;
    sessionBoot = confirm.boot;
    originYaw = confirm.yaw;
    st = confirm;
    seen = clock();
    arming = false;
    live = [];
    await command();
  } catch (e) {
    if (serial !== id) return;
    release("arm_cancelled");
    warn("本次起飞已取消 · " + e.message);
  }
}
const direction = (positive, negative) => Number(keys.has(positive)) - Number(keys.has(negative));
async function command() {
  if (!mine()) return;
  if (st.requiresNeutral && !land) {
    if (
      st.hov !== 1 ||
      st.fault ||
      !Number.isInteger(st.cmdAltCm) ||
      st.cmdAltCm < 15 ||
      st.cmdAltCm > 150
    )
      return;
    clearMotion();
    goal = st.cmdAltCm;
  }
  const id = serial,
    seq = session;
  const rx = st.visMode === 3 ? 0 : direction("d", "a"),
    py = st.visMode === 3 ? 0 : direction("s", "w");
  // 普通档 95（斜向 67），按住 Shift 加速档 148（斜向 105）
  const stickAmp = boost ? (rx && py ? 105 : 148) : (rx && py ? 67 : 95);
  const rawYaw = turn.tick(
    st.yaw,
    clock(),
    flying() && !document.hidden && st.imuAge <= 15 && clock() - seen < 210,
  );
  // 180ms 内点转沿用 TurnInput 的 400 mrad/s 上限。判为长按后再用
  // 200ms 平滑过渡至持续转速，避免点按时先给满速、松手又降速。
  let yawCmd = rawYaw;
  if (turn.target === null && rawYaw !== 0) {
    const t = Math.max(0, Math.min(1, (clock() - turn.downAt - 180) / 200));
    yawCmd = Math.round(rawYaw + (Math.sign(rawYaw) * (boost ? 800 : 680) - rawYaw) * t * t * (3 - 2 * t));
  }
  const q = new URLSearchParams({
    cid,
    seq,
    frame: ++frame,
    recovery: st.recoveryId || 0,
    v: 0,
    h: land ? 2 : 1,
    a: goal,
    r: !flying() ? 0 : stickAmp * rx,
    p: !flying() ? 0 : stickAmp * py,
    y: yawCmd,
  });
  try {
    await request("/api/thr?" + q, true, 300);
  } catch (e) {
    if (id === serial) warn("指令未确认 · " + e.message, 1800);
  }
}
function descend() {
  if (mine() && !land) {
    land = true;
    clearMotion();
    command();
    render();
  }
}
function adjust(d) {
  if (flying() && st.altEst >= 110) {
    goal = Math.max(15, Math.min(150, goal + d));
    command();
    render();
  }
}
function key(k, down) {
  if (down && (!flying() || (st.visMode === 3 && planarKey(k)))) return;
  if (down === keys.has(k)) return;
  if (k === "q" || k === "e") {
    const sign = k === "q" ? -1 : 1;
    if (down && keys.has(k === "q" ? "e" : "q")) turn.clear();
    else if (down) turn.press(sign, st.yaw, clock());
    else turn.release(sign, clock());
  }
  if (down) keys.add(k);
  else keys.delete(k);
  command();
  render();
}
$("land").onclick = descend;
$("up").onclick = () => adjust(5);
$("down").onclick = () => adjust(-5);
function bindPress(el, down, up) {
  el.onpointerdown = (e) => {
    if (e.button !== 0 || el.disabled) return;
    e.preventDefault();
    el.setPointerCapture(e.pointerId);
    down();
  };
  el.onpointerup = up;
  el.onlostpointercapture = el.onpointercancel = (e) => {
    if (el.dataset.key && keys.has(el.dataset.key)) {
      turn.clear();
      up();
    }
    if (el === $("launch")) cancelHold();
  };
  el.oncontextmenu = (e) => e.preventDefault();
}
bindPress($("launch"), startHold, cancelHold);
$("launch").onpointermove = (e) => {
  if (
    hold !== null &&
    document.elementFromPoint(e.clientX, e.clientY)?.closest("button") !== $("launch")
  )
    cancelHold();
};
for (const el of all("[data-key]"))
  bindPress(
    el,
    () => key(el.dataset.key, true),
    () => key(el.dataset.key, false),
  );
function keyName(e) {
  if (e.code === "ArrowLeft" || e.key === "ArrowLeft") return "q";
  if (e.code === "ArrowRight" || e.key === "ArrowRight") return "e";
  // Physical Q/E/WASD also work with a Chinese input method selected.
  return /^Key[QEWASDL]$/.test(e.code) ? e.code.slice(3).toLowerCase() : e.key.toLowerCase();
}
for (const btn of all("[data-key]")) {
  btn.addEventListener("click", (e) => {
    if (e.detail === 0 && (btn.dataset.key === "q" || btn.dataset.key === "e")) {
      key(btn.dataset.key, true);
      key(btn.dataset.key, false);
    }
  });
}
window.addEventListener("keydown", (e) => {
  if (e.code === "Space") {
    e.preventDefault();
    if (!e.repeat) emergency();
    return;
  }
  if (e.key === "Shift") {
    if (!boost) {
      boost = true;
      if (mine() && (keys.size || turn.dir)) command();
    }
    return;
  }
  if (e.repeat || e.ctrlKey || e.metaKey || e.altKey || tab !== "flight") return;
  const k = keyName(e);
  if ("wasdqe".split("").includes(k)) {
    e.preventDefault();
    key(k, true);
  }
  if (k === "l") descend();
  if (k === "arrowup" || k === "arrowdown") {
    e.preventDefault();
    adjust(k === "arrowup" ? 5 : -5);
  }
  if (k === "enter" && e.target === $("launch")) {
    e.preventDefault();
    startHold();
  }
});
window.addEventListener("keyup", (e) => {
  if (e.key === "Shift") {
    if (boost) {
      boost = false;
      if (mine() && (keys.size || turn.dir)) command();
    }
    return;
  }
  if (e.key === "Enter") cancelHold();
  key(keyName(e), false);
});
function neutral() {
  clearMotion();
  if (mine()) command();
}
window.addEventListener("blur", neutral);
document.addEventListener("visibilitychange", () => {
  if (document.hidden) neutral();
});
window.addEventListener("pagehide", () => {
  if (session || arming) {
    release("pagehide");
  }
});
function showCam(yes) {
  cam = yes;
  setActive("attitude", !yes);
  setActive("camera", yes);
  $("hud").hidden = yes;
  $("video").hidden = !yes;
  $("noVideo").hidden = true;
  if (yes && !st.simulated) $("video").src = "/mjpeg?t=" + Date.now();
  else $("video").removeAttribute("src");
}
$("camera").onclick = () => {
  camUserChoice = true;
  showCam(true);
};
$("attitude").onclick = () => {
  camUserChoice = true;
  showCam(false);
};
$("video").onerror = () => {
  if (cam)
    setTimeout(() => {
      if (cam && !st.simulated) $("video").src = "/mjpeg?t=" + Date.now();
    }, 800);
};
function select(next) {
  if (arming || session || (flow.active && next !== "test") || (st.arm && next === "history")) return;
  cancelHold();
  play = false;
  tab = next;
  for (const k of ["test", "flight", "history"]) $(k).hidden = k !== tab;
  for (const el of all("[data-tab]")) el.classList.toggle("selected", el.dataset.tab === tab);
  document.body.classList.toggle("replay", tab === "history");
  $("detail").hidden = tab === "history";
  $("camera").disabled = tab === "history";
  if (tab === "history") showCam(false);
  render();
}
for (const el of all("[data-tab]")) el.onclick = () => select(el.dataset.tab);
const player = [];
function addFlight(data) {
  if (!Array.isArray(data.frames) || !data.frames.length) return;
  player.push(data);
  $("source").add(new Option(data.source, String(player.length - 1)));
}
function loadFlight(i) {
  const record = player[i];
  if (!record) return;
  play = false;
  historyData = record.frames;
  $("source").value = String(i);
  $("seek").max = historyData.at(-1).ms;
  $("seek").value = 0;
  text("sourceNote", record.note);
  render();
}
$("source").onchange = (e) => loadFlight(Number(e.target.value));
Promise.all([request("/baseline.json", false, 5000), request("/evidence.json", false, 5000)])
  .then(([base, more]) => {
    addFlight({
      ...base,
      source: "RC10 · 连续松杆 16.081 秒",
      note: "历史实飞，平均高度 49.84 cm。轨迹采用旧版位置轴，未用外部定位标定。",
    });
    for (const d of more) addFlight(d);
    loadFlight(0);
  })
  .catch(() => warn("历史数据未加载"));
$("import").onchange = async (e) => {
  const file = e.target.files[0];
  if (!file) return;
  try {
    if (file.size > 12000000) throw Error("文件大于 12 MB，请先按架次拆分");
    const lines = (await file.text())
      .replace(/^\uFEFF/, "")
      .trim()
      .split(/\r?\n/);
    const names = lines.shift().split(",");
    const timeKey = ["elapsed_ms", "ms", "unix_ms"].find((k) => names.includes(k));
    if (!timeKey || !["altEst", "roll", "pitch"].every((k) => names.includes(k)))
      throw Error("请选择新版黑匣子、地面站或手持 CSV");
    let origin,
      prev = -1,
      boot,
      lastSample,
      simulated = false;
    const rows = [];
    for (const line of lines) {
      const values = line.split(","),
        get = (k) => values[names.indexOf(k)],
        num = (k) => (get(k)?.trim() ? Number(get(k)) : NaN);
      if (names.includes("event") && get("event") !== "TEL") continue;
      if (
        get("positionSource") === "simulated" ||
        num("simulated") === 1 ||
        get("simulated") === "True"
      )
        simulated = true;
      const ts = num(timeKey);
      if (!Number.isFinite(ts)) continue;
      if (boot !== undefined && boot !== get("boot")) throw Error("检测到多次开机，请按架次拆分文件");
      boot = get("boot");
      origin ??= ts;
      const ms = ts - origin;
      if (ms < prev) throw Error("时间戳倒退，无法连续回放");
      if (ms === prev) continue;
      const d = { ms, at: ms };
      for (const k of ["roll", "pitch", "yaw", "altEst", "fq", "fdx", "fdy", "vb", "altCm", "hov"]) {
        const n = num(k);
        if (Number.isFinite(n)) d[k] = n;
      }
      if (![d.roll, d.pitch, d.altEst].every(Number.isFinite)) continue;
      const sample = get("positionSampleNs");
      if ((!sample || sample !== lastSample) && !(num("positionAgeMs") > 350)) {
        d.px = names.includes("pxMm") ? num("pxMm") / 1000 : num("px");
        d.py = names.includes("pyMm") ? num("pyMm") / 1000 : num("py");
        lastSample = sample;
      }
      prev = ms;
      rows.push(d);
    }
    if (rows.length < 2 || !prev) throw Error("有效帧不足");
    const q = rows.filter((x) => Number.isFinite(x.fq));
    const qText = q.length
      ? "，光流质量归零 " + q.filter((x) => !x.fq).length + " / " + q.length + " 帧"
      : "";
    const top = rows.reduce((z, x) => Math.max(z, x.altEst), 0);
    addFlight({
      source: (simulated ? "模拟 · " : "本机 · ") + file.name,
      frames: rows,
      note:
        rows.length +
        " 帧，时长 " +
        (prev / 1000).toFixed(2) +
        " 秒，最高 " +
        (top / 10).toFixed(1) +
        " cm" +
        qText +
        "。文件仅在浏览器中读取。",
    });
    loadFlight(player.length - 1);
  } catch (err) {
    warn(err.message);
  }
  e.target.value = "";
};
$("play").onclick = () => {
  if (!historyData.length) return;
  if (+$("seek").value >= +$("seek").max) $("seek").value = 0;
  playAt = clock() - Number($("seek").value);
  play = !play;
};
$("seek").oninput = () => {
  play = false;
  render();
};
async function record(start) {
  if (busyRec) return;
  busyRec = true;
  render();
  try {
    await request("/flow/" + (start ? "start" : "end"), true, 5000);
    flow = await request("/flow");
  } catch (e) {
    warn("记录操作未确认 · " + e.message);
  } finally {
    busyRec = false;
    render();
  }
}
$("start").onclick = () => record(true);
$("end").onclick = () => record(false);
$("download").onclick = async () => {
  try {
    const r = await fetch("/api/bb");
    if (!r.ok) throw Error("没有可下载的已冻结记录");
    const url = URL.createObjectURL(await r.blob()),
      a = document.createElement("a");
    a.href = url;
    a.download = (st.simulated ? "sim_" : "r7i_") + Date.now() + ".csv";
    a.click();
    setTimeout(() => URL.revokeObjectURL(url), 10000);
  } catch (e) {
    warn(e.message);
  }
};
for (const id of ["reset", "scan"])
  $(id).onclick = async () => {
    if (id === "scan" && !confirm("扫描时将暂时中断图传，并可能切换无人机信道。继续吗？")) return;
    try {
      await request(id === "scan" ? "/api/scan" : "/api/resetstats", true, 6500);
      warn(st.simulated ? "模拟操作完成" : "机端已完成操作");
    } catch (e) {
      warn(e.message);
    }
  };
async function poll() {
  const ticket = serial,
    wasArming = arming;
  try {
    const d = await request("/api/state" + (session || arming ? "?cid=" + cid : ""), false, 320);
    if (ticket === serial && !(wasArming && !arming)) {
      if (st.boot !== d.boot || !d.online || d.ms < st.ms) live = [];
      if (d.arm === 1 && tab === "history") select("flight");
      const missed = !alive() || st.recoveryId !== d.recoveryId;
      const firstNeutral = !st.requiresNeutral || st.controlPaused || missed;
      st = d;
      seen = clock();
      if (session !== null) {
        if (!owns()) {
          // Revoked or from another boot. Never release a successor's lease.
          resetLocal();
        } else if (st.hov === 2 || st.cmdHover === 2) {
          land = true;
          clearMotion();
        } else if (missed || !alive() || st.controlPaused || st.requiresNeutral || st.fault) {
          clearMotion();
          if (mine() && st.requiresNeutral && firstNeutral) command();
        }
      }
      if (d.online && Number.isFinite(d.altEst)) {
        live.push({ ...d, at: seen });
        while (live.length && live[0].at < seen - 16000) live.shift();
      }
    }
  } catch {
    if (clock() - seen >= 350) clearMotion();
    if (clock() - seen >= 500) {
      if (session || arming) release("ui_timeout");
      st.online = false;
      live = [];
    }
  }
  // 仅在偏航期间加快本机遥测反馈；HTTP 状态请求不触发机端轮询。
  setTimeout(poll, turn.dir ? 35 : 70);
}
async function flowPoll() {
  try {
    flow = await request("/flow", false, 800);
    if (flow.active && tab !== "test" && !session) select("test");
  } catch {
    flow.ready = false;
    flow.block = "等待记录服务";
  }
  setTimeout(flowPoll, 300);
}
function render() {
  const replay = tab === "history",
    ok = alive(),
    on = mine();
  if (replay && play) {
    $("seek").value = Math.floor(clock() - playAt);
    if (+$("seek").value >= +$("seek").max) play = false;
  }
  const t = +$("seek").value;
  const rows = replay ? historyData.filter((d) => d.ms <= t) : ok ? live : [];
  const d = replay ? rows.at(-1) || {} : ok ? st : {};
  const sim = st.simulated === true;
  $("evidenceLinks").hidden = !!session || arming || !!flow.active || !!st.arm || !!st.busy;
  const driftRisk = ok && !sim && !replay && !st.arm && st.ver === "r7i-hover-v2.3-vbat";
  $("realBench").hidden = !ok || !!st.arm || !!session || arming || flow.active || replay;
  document.body.classList.toggle("sim", sim);
  text(
    "env",
    sim
      ? "模拟 · 不连实机"
      : ok
        ? st.protoOk
          ? st.ver === "r7i-hover-v8.1-dji-terrain-video"
            ? "实机 · V8.1"
            : st.ver === "r7i-hover-v4.8-zen"
            ? "实机 · V3.10-taiji"
            : st.ver === "r7i-hover-v2.13-silk"
            ? "实机 · V2.13-silk"
            : st.ver === "r7i-hover-v2.12-dji"
            ? "实机 · V2.12-dji"
            : st.ver === "r7i-hover-v2.11-dji"
            ? "实机 · V2.11-dji"
            : st.ver === "r7i-hover-v2.10-dji"
            ? "实机 · V2.10-dji"
            : st.ver === "r7i-hover-v2.9-dji"
            ? "实机 · V2.9-dji"
            : st.ver === "r7i-hover-v2.8-pro"
              ? "实机 · V2.8-pro"
            : st.ver === "r7i-hover-v2.7-takeoff"
              ? "实机 · V2.7-takeoff"
            : st.ver === "r7i-hover-v2.6-smooth"
              ? "实机 · V2.6-smooth"
            : st.ver === "r7i-hover-v2.5-link"
              ? "实机 · V2.5"
            : st.ver === "r7i-hover-v2.4-frame"
              ? "实机 · V2.4"
              : st.ver === "r7i-hover-v2.3-vbat"
                ? "实机 · V2.3"
                : st.ver === "r7i-hover-v2.2-yaw-tof"
                  ? "实机 · V2.2"
                  : "实机 · V2"
          : "实机 · 旧版"
        : "未连接",
  );
  const recording = !!st.videoRecording && clock() - seen < 500;
  const filmState = recording ? "录像中" : st.videoEncoding ? "保存中"
    : st.lastVideoErr ? "录像异常" : st.lastVideo ? "最近录像" : "";
  $("film").hidden = !filmState;
  $("film").classList.toggle("recording", recording);
  $("film").classList.toggle("error", !!st.lastVideoErr && !recording);
  $("film").title = [st.lastVideoErr, st.lastVideo].filter(Boolean).join(" · ");
  text("filmState", filmState);
  text("filmName", st.lastVideo || "");
  text(
    "link",
    replay
      ? "记录电压"
      : ok
        ? st.rttMs == null
          ? "帧龄 " + fmt(st.udpAgeMs, 0, " ms")
          : fmt(st.rttMs, 1, " ms")
        : "链路中断",
  );
  text("volts", replay ? fmt(d.vb / 1000, 2, " V") : ok ? fmt(st.vb / 1000, 3, " V") : "— V");
  const status = !ok
    ? "状态未知"
    : st.hov === 2
      ? "降落中"
      : st.hov === 1
        ? "悬停模式"
        : st.arm
          ? "已解锁"
          : st.arm === 0
            ? "已锁定"
            : "等待回读";
  text("state", replay ? "只读回放" : status);
  $("state").classList.toggle("good", ok && st.arm === 0);
  const msg =
    (clock() < until ? notice : "") ||
    st.logError ||
    (ok && st.fault ? faultText[st.fault] + (st.arm === 0 ? " · 已锁定，请先查看本次复盘" : "") : "") ||
    (session && (st.controlPaused || !ok) ? "遥测延迟，方向已清零，等待机端反馈" : "") ||
    (session && st.requiresNeutral ? "通信恢复，等待机端确认归中" : "") ||
    st.failsafe ||
    (st.stopConfirmed === false ? "急停尚未确认" : "") ||
    (driftRisk ? "V2.3 实飞曾出现横漂，请勿再次起飞。请先查看复盘和光流方向。" : "");
  $("notice").hidden = !msg;
  text("notice", msg || "");
  for (const el of all("[data-tab]"))
    el.disabled = !!(
      session ||
      arming ||
      (flow.active && el.dataset.tab !== "test") ||
      (st.arm && el.dataset.tab === "history")
    );
  text(
    "mode",
    on
      ? "本页控制"
      : st.busy
        ? "控制占用"
        : ok
          ? st.canArm
            ? "检查通过"
            : st.protoOk
              ? "待检查"
              : "只读"
          : "未连接",
  );
  text("goal", goal + " cm");
  text(
    "radioHealth",
    !ok
      ? "等待遥测"
      : sim
        ? "模拟台未接入实机无线链路"
        : !st.linkState
          ? "旧版地面站运行中 · V2.5 链路修复未生效"
          : (st.linkBlock || (st.linkReady ? "无线链路检查通过" : "正在检查链路")) +
            " · 连续 " +
            fmt(st.linkStableMs / 1000, 1, " s") +
            " · 合并或跳过 " +
            fmt(st.linkDropPct, 1, "%"),
  );
  $("launch").disabled = !mayLaunch();
  $("land").disabled = !on || land;
  text(
    "launchText",
    arming
      ? "正在复核解锁状态"
      : land
        ? "降落中"
        : on
          ? st.hov === 1
            ? "悬停控制中"
            : "等待机端确认"
          : "长按 1.2 秒悬停",
  );
  text(
    "check",
    !ok
      ? "等待新鲜遥测，已禁止起飞"
      : land
        ? "正在降落，仅保留急停"
        : on
          ? "目标 " + goal + " cm · 机端 " + fmt(st.altCm, 0, " cm")
          : st.armBlock
            ? "禁止起飞 · " + st.armBlock
            : "请确认已断开外接供电、场地净空。起飞目标 45 cm。",
  );
  $("down").disabled = !flying() || st.altEst < 110 || goal <= 15;
  $("up").disabled = !flying() || st.altEst < 110 || goal >= 150;
  for (const el of all("[data-key]")) {
    el.disabled = !flying() || (st.visMode === 3 && planarKey(el.dataset.key));
    const moving = turn.rate !== 0 && el.dataset.key === (turn.rate < 0 ? "q" : "e");
    el.classList.toggle("pressed", keys.has(el.dataset.key) || moving);
  }
  const angle = Number.isFinite(d.yaw) ? TurnInput.wrap(d.yaw - (originYaw ?? 0)) : NaN;
  $("needle").setAttribute("transform", "rotate(" + (Number.isFinite(angle) ? angle : 0) + " 32 32)");
  $("needle").style.opacity = Number.isFinite(angle) ? 1 : 0;
  const verb = turn.rate < 0 ? "左转" : turn.rate > 0 ? "右转" : "";
  text(
    "turnState",
    verb
      ? verb + (turn.target === null ? " · 连续" : " · 点转")
      : on
        ? "保持航向"
        : ok
          ? "等待悬停"
          : "等待回读",
  );
  text(
    "turnEcho",
    turn.message ||
      (on ? "相对航向 " : "航向 ") +
        fmt(angle, 1, "°") +
        (on ? "　指令 " + fmt((st.cmdYaw * 180) / Math.PI / 1000, 1, "°/s") : ""),
  );
  text("play", play ? "暂停" : "播放");
  text("elapsed", fmt(t / 1000, 1, " s"));
  text(
    "instrumentTitle",
    replay ? "历史姿态" : cam ? "前视图传 · " + fmt(d.vidFps, 0, " fps") : "姿态仪",
  );
  if (cam) {
    text("noVideo", sim ? "模拟台没有实机图传" : "等待相机画面");
    $("noVideo").hidden = !!(ok && st.vidFps > 0);
    $("video").hidden = !$("noVideo").hidden;
  }
  text("z", fmt(d.altEst / 10, 1, " cm"));
  text("zLabel", replay ? "回放高度" : sim ? "模拟高度" : "实测高度");
  text(
    "feedback",
    sim
      ? "模拟记录与实机分开保存。模拟器不会连接飞控。"
      : "实机飞行日志按架次保存。电机数值为指令，未测量实际转速。",
  );

  for (const k of ["roll", "pitch", "yaw"]) text(k, fmt(d[k], 1, "°"));
  for (const k of ["x", "y"])
    text(k, k.toUpperCase() + " " + (d["p" + k] == null ? "—" : fmt(d["p" + k] * 100, 1, " cm")));
  text(
    "src",
    replay
      ? "回放 · " + rows.length + " 帧"
      : ok && d.positionSource
        ? (sim ? "模拟" : d.positionSource.toUpperCase()) +
          " · 位置帧龄 " +
          fmt(d.positionAgeMs, 0, " ms")
        : "等待位置帧",
  );
  text("quality", "光流质量 " + fmt(d.fq, 0));
  text(
    "legend",
    (replay ? "回放" : sim ? "模拟" : "实测") + (!replay && d.hov === 1 ? " / 目标" : "") + " · cm",
  );
  $("start").disabled = !ok || !flow.ready || busyRec || flow.active;
  $("end").disabled = !flow.active || busyRec;
  text("recordStatus", flow.msg || "待记录");
  text("seconds", fmt(flow.seconds || 0, 1, " s"));
  text("count", (flow.n || 0) + " 条 · 零质量 " + (flow.zeroQuality || 0) + " 条");
  text(
    "guide",
    flow.active
      ? flow.guide + (flow.step < 10 ? " · " + flow.left + " 秒" : "")
      : flow.file
        ? "记录已结束"
        : "准备好后开始",
  );
  $("progress").value = flow.seconds || 0;
  text(
    "saveInfo",
    flow.active
      ? "按提示移动，最后点击结束并保存。"
      : (flow.block || "") + " " + (flow.file || "每步 3 秒。记录期间禁止解锁。"),
  );
  text("summary", ok ? "IMU " + fmt(st.imuHz, 0) + " Hz · 光流 " + fmt(st.flowHz, 0) + " Hz" : "");
  const items = [
    d.imuHz,
    d.tofHz,
    d.flowHz,
    fmt(d.fdx, 0) + " / " + fmt(d.fdy, 0),
    d.positionAgeMs,
    fmt(d.trust, 2),
    d.m?.join(" / "),
    d.apCh,
    d.rttMs,
    d.execUs,
    fmt((d.yawIn * 0.18) / Math.PI, 1),
    fmt((d.yawRate * 0.18) / Math.PI, 1),
    d.rangeStatus,
    d.fault,
    d.frameLag,
    d.ackDelayMs,
    d.droppedUdp,
    d.rollSp,
    d.pitchSp,
    d.imuReadUs,
    d.controllerUs,
    d.outputUs,
    fmt(d.socPct, 0, "%"),
    fmt(d.mImbal, 0, "%") + (d.thermal ? " · 过温降频" : ""),
    fmt(d.mapCovPct, 0, "%") + " (" + (d.mapObsCnt ?? 0) + "障)",
    fmt(d.rthDistM, 2, "m"),
    (d.ctrlStk ?? "—") + " / " + (d.visStk ?? "—"),
  ];
  items.forEach((v, i) => text("v" + i, String(v ?? "—")));
  // #095 + #096 更新 TinyJEPA 3 扇区净空雷达与 AI 模式按钮状态
  const fmtRadar = (id, v) => {
    const el = $(id);
    if (!el) return;
    el.textContent = Number.isFinite(v) ? v.toFixed(2) + "m" : "—";
    el.style.color = !Number.isFinite(v) ? "#93b4c7" : v < 0.35 ? "#ff6b6b" : v < 0.60 ? "#ffbd58" : "#78e4cf";
  };
  fmtRadar("radL", d.visDx);
  fmtRadar("radC", d.visDy);
  fmtRadar("radR", d.visConf);
  const mapStage = ["探索", "A*返航", "回原点"][d.mapMode] || "待机";
  text(
    "aiMeta",
    "电量 " + fmt(d.socPct, 0, "%") + " · " + mapStage + " · 覆盖 " + fmt(d.mapCovPct, 0, "%") +
      (d.rthDistM > 0.05 ? " · 返 " + fmt(d.rthDistM, 1, "m") : "") +
      (d.thermal ? " · 过温!" : ""),
  );
  for (const btn of all("#aiModes button")) {
    const m = Number(btn.dataset.mode);
    btn.classList.toggle("on", d.visMode === m);
    btn.disabled = !ok || st.arm !== 0 || !!st.busy || !st.protoOk;
  }
  $("download").disabled = !ok || st.arm !== 0 || !!st.busy;
  $("reset").disabled = $("scan").disabled = $("download").disabled || !st.protoOk || flow.active;
  if (!cam) drawHUD(d);
  drawPath(rows, d);
  drawHeight(rows);
}

function canvas(id) {
  const el = $(id),
    w = el.clientWidth,
    h = el.clientHeight,
    k = Math.min(devicePixelRatio, 2);
  if (el.width !== Math.round(w * k) || el.height !== Math.round(h * k)) {
    el.width = Math.round(w * k);
    el.height = Math.round(h * k);
  }
  const c = el.getContext("2d");
  c.setTransform(k, 0, 0, k, 0, 0);
  c.clearRect(0, 0, w, h);
  c.font = "12px Consolas,monospace";
  c.textBaseline = "middle";
  c.textAlign = "center";
  return [c, w, h];
}
function line(c, x, y, x2, y2, color, width = 1) {
  c.beginPath();
  c.moveTo(x, y);
  c.lineTo(x2, y2);
  c.strokeStyle = color;
  c.lineWidth = width;
  c.stroke();
}
function drawHUD(d) {
  const [c, w, h] = canvas("hud"),
    a = w / 2,
    b = h / 2;
  const valid = Number.isFinite(d.roll) && Number.isFinite(d.pitch);
  c.save();
  c.translate(a, b);
  c.rotate((-(d.roll || 0) * Math.PI) / 180);
  const dy = Math.max(-h, Math.min(h, ((d.pitch || 0) * h) / 45));
  c.translate(0, dy);
  const g = c.createLinearGradient(0, -b, 0, b);
  g.addColorStop(0, valid ? "#13395a" : "#192c40");
  g.addColorStop(0.499, valid ? "#3482a3" : "#2c4153");
  g.addColorStop(0.5, valid ? "#524536" : "#343539");
  g.addColorStop(1, "#211f20");
  c.fillStyle = g;
  c.fillRect(-w * 2, -h * 4, w * 4, h * 8);
  line(c, -w, 0, w, 0, "#c2dfea", 1.5);
  c.fillStyle = "#e5eff8";
  for (let j = -9; j <= 9; j++)
    if (j) {
      const y = (j * h) / 9,
        v = j % 2 ? 17 : 36;
      if (Math.abs(y + dy) > b - 35) continue;
      if (j > 0) c.setLineDash([5, 4]);
      line(c, -v, y, v, y, "#d6e5eea8");
      c.setLineDash([]);
      if (!(j % 2)) {
        c.fillText(-j * 5, -v - 20, y);
        c.fillText(-j * 5, v + 20, y);
      }
    }
  c.restore();
  const radius = Math.min(b * 0.87, w * 0.33);
  c.save();
  c.translate(a, b);
  for (let i = -60; i <= 60; i += 10) {
    c.save();
    c.rotate((i * Math.PI) / 180);
    line(c, 0, -radius, 0, -radius + (i % 30 === 0 ? 10 : 5), "#ffffffd0", 1.5);
    c.restore();
  }
  c.fillStyle = "#ffc469";
  c.beginPath();
  c.moveTo(0, -radius + 4);
  c.lineTo(-5, -radius - 5);
  c.lineTo(5, -radius - 5);
  c.fill();
  c.strokeStyle = "#ffc25d";
  c.lineWidth = 3;
  c.lineJoin = "round";
  c.beginPath();
  c.moveTo(-73, 0);
  c.lineTo(-24, 0);
  c.lineTo(-14, 9);
  c.lineTo(0, 0);
  c.lineTo(14, 9);
  c.lineTo(24, 0);
  c.lineTo(73, 0);
  c.stroke();
  c.restore();
  c.fillStyle = "#ffffffbc";
  c.textAlign = "left";
  c.fillText("横滚", 14, 18);
  c.textAlign = "right";
  c.fillText("俯仰", w - 14, 18);
  c.textAlign = "center";
  c.fillStyle = "#f5faff";
  c.fillText(valid ? "航向  " + fmt(((d.yaw % 360) + 360) % 360, 1, "°") : "等待姿态数据", a, h - 16);
}
function drawPath(rows, d) {
  const [c, w, h] = canvas("xy"),
    a = w / 2,
    b = h / 2;
  let ext = tab === "history" ? 0.1 : 0.3;
  const good = (p) => Number.isFinite(p.px) && Number.isFinite(p.py);
  for (const p of rows) if (good(p)) ext = Math.max(ext, Math.abs(p.px), Math.abs(p.py));
  ext = Math.ceil(ext * 10) / 10;
  text(
    "scale",
    rows.length && !rows.some(good) ? "位置无有效来源" : "半径 " + Math.round(ext * 100) + " cm",
  );
  const ratio = (b - 12) / ext;
  $("xy").dataset.pxPerM = String(ratio);
  for (let i = 1; i <= 3; i++) {
    c.beginPath();
    c.arc(a, b, (ext * ratio * i) / 3, 0, Math.PI * 2);
    c.strokeStyle = "#354656";
    c.stroke();
  }
  line(c, 12, b, w - 12, b, "#344654");
  line(c, a, 0, a, h, "#344654");
  c.fillStyle = "#93b4c7";
  c.fillText("+X", a + 16, 9);
  c.fillText("+Y", w - 24, b - 12);
  c.lineJoin = "round";
  c.beginPath();
  let prev = null;
  for (const p of rows) {
    if (!good(p)) {
      prev = null;
      continue;
    }
    const x = a + p.py * ratio,
      y = b - p.px * ratio;
    if (!prev || p.at - prev.at > 350) c.moveTo(x, y);
    else c.lineTo(x, y);
    prev = p;
  }
  c.strokeStyle = "#78e4cf";
  c.lineWidth = 2;
  c.stroke();
  if (good(d)) {
    const cx = a + d.py * ratio,
      cy = b - d.px * ratio;
    // #095 叠加绘制 TinyJEPA 3 扇区净空探测射线（左/中/右）
    if (Number.isFinite(d.visDx) && Number.isFinite(d.visDy) && Number.isFinite(d.visConf)) {
      const yawRad = ((d.yaw || 0) - (originYaw || 0)) * (Math.PI / 180);
      const rays = [
        [-0.45, d.visDx],
        [0.0, d.visDy],
        [0.45, d.visConf],
      ];
      for (const [off, dm] of rays) {
        const ang = yawRad + off;
        const lenPx = Math.min(ext, Math.max(0.1, dm)) * ratio;
        line(
          c,
          cx,
          cy,
          cx + Math.sin(ang) * lenPx,
          cy - Math.cos(ang) * lenPx,
          dm < 0.35 ? "#ff6b6b" : dm < 0.6 ? "#ffbd58" : "#78e4cf88",
          2,
        );
      }
    }
    // 绘制 AI 当前目标点（绿色十字）
    if (Number.isFinite(d.tx) && Number.isFinite(d.ty) && (Math.abs(d.tx) > 0.02 || Math.abs(d.ty) > 0.02)) {
      const txp = a + d.ty * ratio,
        typ = b - d.tx * ratio;
      line(c, txp - 6, typ, txp + 6, typ, "#50fa7b", 1.8);
      line(c, txp, typ - 6, txp, typ + 6, "#50fa7b", 1.8);
    }
    c.fillStyle = "#ffc369";
    c.beginPath();
    c.save();
    c.translate(cx, cy);
    if (tab !== "history" && Number.isFinite(d.yaw) && originYaw !== null) {
      c.rotate(((d.yaw - originYaw) * Math.PI) / 180);
      c.moveTo(0, -12);
      c.lineTo(7, 8);
      c.lineTo(0, 5);
      c.lineTo(-7, 8);
      c.closePath();
    } else c.arc(0, 0, 4, 0, Math.PI * 2);
    c.fill();
    c.restore();
  }
}
function drawHeight(rows) {
  const [c, w, h] = canvas("graph"),
    left = 41,
    right = w - 14,
    top = 10,
    bottom = h - 20;
  const replay = tab === "history",
    duration = replay ? Math.max(1, Number($("seek").max)) : 16000;
  const last = rows.at(-1)?.at || clock();
  let ymax = 60;
  for (const p of rows)
    ymax = Math.max(ymax, Math.ceil(Math.max(p.altEst / 10, p.altCm || 0) / 30) * 30);
  const y = (v) => bottom - (v / ymax) * (bottom - top),
    x = (p) => left + ((right - left) * (replay ? p.ms : duration - last + p.at)) / duration;
  c.fillStyle = "#92aabc";
  for (let j = 0; j <= 3; j++) {
    const v = (ymax * j) / 3;
    line(c, left, y(v), right, y(v), "#2a3947");
    c.fillText(Math.round(v), 20, y(v));
  }
  for (let i = 0; i <= 4; i++) {
    const u = left + ((right - left) * i) / 4;
    line(c, u, top, u, bottom, "#243542");
    c.fillText(
      (replay ? ((duration * i) / 4000).toFixed(duration < 8000 ? 1 : 0) : i * 4 - 16) + "s",
      u,
      h - 7,
    );
  }
  if (!rows.length) return;
  c.beginPath();
  let prev = null;
  for (const p of rows) {
    const a = x(p),
      b = y(p.altEst / 10);
    if (!prev || p.at - prev.at > 350) c.moveTo(a, b);
    else c.lineTo(a, b);
    prev = p;
  }
  c.strokeStyle = "#64ddca";
  c.lineWidth = 2;
  c.stroke();
  if (!replay && prev.hov === 1) {
    c.setLineDash([6, 5]);
    c.beginPath();
    let drawing = false;
    for (const p of rows) {
      if (p.hov !== 1 || !Number.isFinite(p.altCm)) {
        drawing = false;
        continue;
      }
      if (drawing) c.lineTo(x(p), y(p.altCm));
      else c.moveTo(x(p), y(p.altCm));
      drawing = true;
    }
    c.strokeStyle = "#ffbd58";
    c.lineWidth = 1.5;
    c.stroke();
    c.setLineDash([]);
  }
}
// #096 一键模式切换 + #099 网页一键无线 OTA + #101 地图 Click-to-Go
for (const btn of all("#aiModes button")) {
  btn.onclick = async () => {
    try {
      await request("/api/mode?m=" + btn.dataset.mode, true, 1500);
      warn("已切换飞行模式 m=" + btn.dataset.mode, 2500);
    } catch (e) {
      warn("模式切换失败 · " + e.message, 3500);
    }
  };
}
if ($("otaFile")) {
  $("otaFile").onchange = async (e) => {
    const f = e.target.files?.[0];
    e.target.value = "";
    if (!f) return;
    if (!confirm("确认无线 OTA 刷入固件 " + f.name + " (" + Math.round(f.size / 1024) + " KB)？")) return;
    warn("正在无线 OTA 写入，请勿断电...", 35000);
    try {
      const r = await fetch("/api/ota_upload", {
        method: "POST",
        headers: { "X-R7i": "1", "Content-Type": "application/octet-stream" },
        body: f,
        signal: AbortSignal.timeout(40000),
      });
      const d = await r.json();
      if (!r.ok || d.ok === 0) throw Error(d.err || "OTA 失败");
      warn("OTA 成功（" + Math.round((d.bytes || f.size) / 1024) + " KB），飞控正在重启...", 8000);
    } catch (err) {
      warn("OTA 失败 · " + err.message, 6000);
    }
  };
}
$("xy").addEventListener("click", (e) => {
  if (!flying() || st.visMode !== 3) return;
  const rect = $("xy").getBoundingClientRect();
  const scale = Number($("xy").dataset.pxPerM);
  if (!Number.isFinite(scale) || scale <= 0) return;
  // 与机端和 jepa_explorer 的 m=3 约定一致，r 为前方 X、p 为右方 Y。
  // 复用轨迹图实际比例，每格 5mm，保留原点击指令的 ±400 格上限。
  const toGrid = (px) => Math.max(-400, Math.min(400, Math.round(px / (scale * 0.005))));
  const cmdR = toGrid(rect.top + rect.height / 2 - e.clientY);
  const cmdP = toGrid(e.clientX - rect.left - rect.width / 2);
  const q = new URLSearchParams({
    cid, seq: session, frame: ++frame, recovery: st.recoveryId || 0,
    v: 0, h: 1, a: goal, r: cmdR, p: cmdP, y: 0,
  });
  request("/api/thr?" + q, true, 400)
    .then(() => warn("定点指令已提交 (" + (cmdR * 0.5).toFixed(1) + ", " + (cmdP * 0.5).toFixed(1) + ") cm", 2000))
    .catch((err) => warn("Click-to-Go 失败 · " + err.message, 2500));
});
poll();
flowPoll();
setInterval(render, 85);
// 按键、松手和急停仍立即发送；周期刷新只允许一个未完成的请求，
// 避免本地 HTTP 堵塞时堆积旧指令。无线发射节拍由 GCS 独立维护。
let refreshing = false;
setInterval(async () => {
  if (!mine() || refreshing) return;
  refreshing = true;
  try {
    await command();
  } finally {
    refreshing = false;
  }
}, 40);

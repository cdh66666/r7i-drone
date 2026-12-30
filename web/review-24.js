"use strict";

const el = (id) => document.getElementById(id);
const sea = "#69dece",
  amber = "#ffbd58",
  rose = "#ffa0a3",
  grey = "#acc1d4";
const seconds = (ms) => (ms / 1000).toFixed(3) + " s";
const collective = (r) => (r.m0 + r.m1 + r.m2 + r.m3) / 4;
const scrub = el("scrub"),
  curves = el("curves"),
  track = el("track");

function surface(canvas) {
  const w = canvas.clientWidth,
    h = canvas.clientHeight;
  const dpr = Math.min(3, window.devicePixelRatio || 1);
  const rw = Math.round(w * dpr),
    rh = Math.round(h * dpr);
  if (canvas.width !== rw || canvas.height !== rh) {
    canvas.width = rw;
    canvas.height = rh;
  }
  const c = canvas.getContext("2d");
  c.setTransform(dpr, 0, 0, dpr, 0, 0);
  c.clearRect(0, 0, w, h);
  c.lineJoin = c.lineCap = "round";
  c.font = '12px Consolas, "Microsoft YaHei", monospace';
  function line(points, color, width = 1, dash = []) {
    c.beginPath();
    for (let i = 0; i < points.length; i++) {
      const [x, y] = points[i];
      if (i) c.lineTo(x, y);
      else c.moveTo(x, y);
    }
    c.setLineDash(dash);
    c.strokeStyle = color;
    c.lineWidth = width;
    c.stroke();
    c.setLineDash([]);
  }
  function label(text, x, y, color = grey, align = "left") {
    c.fillStyle = color;
    c.textAlign = align;
    c.fillText(text, x, y);
  }
  function dot(x, y, color, radius = 4) {
    c.beginPath();
    c.arc(x, y, radius, 0, Math.PI * 2);
    c.fillStyle = color;
    c.fill();
    c.strokeStyle = "#0d131a";
    c.lineWidth = 1.5;
    c.stroke();
  }
  return { c, w, h, line, label, dot };
}

function review({ board, ground, camera, meta: m }) {
  if (board.length !== 215 || ground.length !== 99 || camera.length !== 2 || m.linkT !== 2940)
    throw new Error("Unexpected flight");
  const flying = board.filter((r) => r.arm === 1);
  const firstHit = board.find((r) => r.t > m.linkT && r.azMg > 2500);
  const secondHit = board.find((r) => r.t > m.disarmT && r.azMg > 2500);
  const marks = [
    [m.hoverT, "开始起转", "首个悬停样本，目标高度 45 cm。估高首次达到 8 cm 还需要 2.119 秒。"],
    [m.peakT, "高度峰值", "估高 13.9 cm，原始测距 14.3 cm。此时仍处于悬停模式。"],
    [
      m.linkT,
      "链路保护",
      "LINK 首次出现，飞控转入保护降落。与前一帧相比，四路指令均值从 627.25‰ 降到 550.75‰，下降 12.2%。",
    ],
    [
      firstHit.t,
      "第一次冲击",
      "原生 Z 轴读数 2.935 g，测距 7 mm。随后测距回升至 53 mm，可能发生了接触和弹起。",
    ],
    [
      m.disarmT,
      "输出归零",
      "飞控首次报告锁定和四路零输出。估高 4.3 cm，无法从电机指令确认桨叶实际停转时刻。",
    ],
    [
      secondHit.t,
      "第二次冲击",
      "输出归零 60 ms 后，原生 Z 轴读数达到 4.697 g。缺少同步视频，不能确定接触位置。",
    ],
  ];
  const series = [
    [(r) => r.altEst / 10, 0, 15, "15 cm", "0", sea],
    [collective, 0, 700, "700‰", "0", amber],
    [(r) => r.azMg / 1000, -1, 5, "5 g", "−1", rose],
  ];
  const left = 43,
    right = 14;
  let current = 0;
  let animation = 0;
  let untouched = true;

  function drawTraces(r) {
    const { c, w, h, line, label, dot } = surface(curves);
    const x = (t) => left + ((w - left - right) * t) / m.durationMs;
    const top = 24,
      bottom = h - 25,
      gap = 16,
      band = (bottom - top - 2 * gap) / 3;
    c.fillStyle = "#ffbd5811";
    c.fillRect(x(m.linkT), top, x(m.disarmT) - x(m.linkT), bottom - top);
    label("LINK", x(m.linkT) - 4, 14, amber, "right");
    label("归零", x(m.disarmT), 14, grey, "center");
    for (const ms of [0, 1000, 2000, 3000, 4000]) {
      line(
        [
          [x(ms), top],
          [x(ms), bottom],
        ],
        "#2c3a49",
      );
      label(ms / 1000 + " s", x(ms), h - 6, grey, "center");
    }
    for (const t of [m.linkT, m.disarmT])
      line(
        [
          [x(t), top - 6],
          [x(t), bottom],
        ],
        t === m.linkT ? amber : grey,
        1,
        [4, 4],
      );
    const selected = x(r.t);
    line(
      [
        [selected, top - 3],
        [selected, bottom + 2],
      ],
      "#e9f3ffb0",
      1.3,
    );
    series.forEach(([get, lo, hi, high, low, color], i) => {
      const y0 = top + i * (band + gap);
      const y = (v) => y0 + ((hi - v) / (hi - lo)) * band;
      for (const edge of [y0, y0 + band])
        line(
          [
            [left, edge],
            [w - right, edge],
          ],
          "#344557",
        );
      label(high, left - 6, y0 + 5, color, "right");
      label(low, left - 6, y0 + band + 3, grey, "right");
      if (i === 2) {
        line(
          [
            [left, y(1)],
            [w - right, y(1)],
          ],
          "#73879c",
          1,
          [2, 4],
        );
        for (const hit of [firstHit, secondHit]) dot(x(hit.t), y(get(hit)), rose, 4);
      }
      line(
        board.map((p) => [x(p.t), y(get(p))]),
        color,
        1.9,
      );
      dot(selected, y(get(r)), color, 5);
    });
  }

  function drawTrack(r) {
    const { w, h, line, label, dot } = surface(track);
    const step = Math.min(h - 42, w - 48) / 5;
    const ox = w / 2 + 1.5 * step,
      oy = h / 2 + 1.5 * step + 6;
    const pos = (p) => [ox + (p.pyMm * step) / 50, oy - (p.pxMm * step) / 50];
    for (let i = -4; i <= 1; i++) {
      const color = i === 0 ? "#5c7489" : "#2c3a49";
      const x = ox + i * step,
        y = oy + i * step;
      line(
        [
          [x, oy - 4 * step],
          [x, oy + step],
        ],
        color,
      );
      line(
        [
          [ox - 4 * step, y],
          [ox + step, y],
        ],
        color,
      );
    }
    label("前", ox, oy - 4 * step - 8, grey, "center");
    label("左", ox - 4 * step - 6, oy + 4, grey, "right");
    label("右", ox + step + 6, oy + 4);
    label("原点", ox, oy + 20, grey, "center");
    line(flying.map(pos), "#6e8194", 1.6);
    const elapsed = flying.filter((p) => p.t <= r.t);
    line(elapsed.filter((p) => p.t <= m.linkT).map(pos), sea, 2.5);
    line(elapsed.filter((p) => p.t >= m.linkT).map(pos), amber, 2.5);
    dot(ox, oy, grey, 4);
    const last = elapsed.at(-1);
    if (last) dot(...pos(last), last.t < m.linkT ? sea : amber, 5);
    const xy = r.arm
      ? [
          (r.pxMm >= 0 ? "前 " : "后 ") + (Math.abs(r.pxMm) / 10).toFixed(1),
          (r.pyMm <= 0 ? "左 " : "右 ") + (Math.abs(r.pyMm) / 10).toFixed(1),
        ].join("　") + " cm"
      : "已锁定 · 保留最后一帧轨迹";
    el("coordinates").textContent = xy;
  }

  function nearest(t) {
    let j = 0;
    for (let i = 1; i < board.length; i++)
      if (Math.abs(board[i].t - t) < Math.abs(board[j].t - t)) j = i;
    return j;
  }

  function select(index) {
    current = index;
    const r = board[index];
    scrub.value = index;
    el("at").textContent = seconds(r.t);
    scrub.setAttribute("aria-valuetext", seconds(r.t));
    el("height").textContent = (r.altEst / 10).toFixed(1) + " cm";
    el("motors").textContent = Number(collective(r).toFixed(2)) + "‰";
    el("impact").textContent = (r.azMg / 1000).toFixed(3) + " g";
    el("phase").textContent = !r.arm
      ? "已锁定"
      : r.hov === 2
        ? "LINK 保护降落"
        : r.hov === 1
          ? "悬停指令生效"
          : "解锁待机";
    const entry = marks.find(([t]) => t === r.t);
    const detail =
      entry?.[2] ||
      `机端 ${r.ms} ms　测距 ${r.rangeMm} mm　光流质量 ${r.fq}　横滚 ${r.roll}°　俯仰 ${r.pitch}°`;
    el("context").textContent = detail;
    for (const b of el("events").children)
      b.setAttribute("aria-pressed", String(Number(b.value) === r.t));
    drawTraces(r);
    drawTrack(r);
  }

  function pause() {
    untouched = false;
    cancelAnimationFrame(animation);
    animation = 0;
    el("replayButton").textContent = "播放";
    el("context").setAttribute("aria-live", "polite");
  }
  function seek(t) {
    pause();
    select(nearest(t));
  }
  for (const [t, title] of marks) {
    const b = document.createElement("button");
    b.value = t;
    b.textContent = title;
    const strong = document.createElement("strong");
    strong.textContent = seconds(t);
    b.append(strong);
    b.addEventListener("click", () => seek(t));
    el("events").append(b);
  }
  for (const snap of camera) {
    const pair = ground.find((g) => g.camFrames === snap.camFrames);
    const tr = el("observations").insertRow();
    const btn = document.createElement("button");
    btn.textContent = seconds(snap.t);
    btn.addEventListener("click", () => {
      seek(snap.t);
      el("context").textContent =
        `前摄计数 ${snap.camFrames}，快照时间 ${seconds(snap.t)}。图中选中与它时间最接近的机载帧。`;
      el("boardTitle").closest("section").scrollIntoView({ block: "start" });
    });
    tr.insertCell().append(btn);
    for (const val of [
      snap.camFrames,
      `${snap.visDx.toFixed(2)} / ${snap.visDy.toFixed(2)}`,
      snap.visConf,
      snap.visEdges,
      `${pair.t - snap.t} ms`,
    ])
      tr.insertCell().textContent = val;
  }
  scrub.max = board.length - 1;
  scrub.addEventListener("input", () => {
    pause();
    select(Number(scrub.value));
  });
  function trackPointer(e) {
    const box = curves.getBoundingClientRect();
    seek(((e.clientX - box.left - left) / (box.width - left - right)) * m.durationMs);
  }
  curves.addEventListener("pointerdown", (e) => {
    if (e.button !== 0) return;
    curves.setPointerCapture(e.pointerId);
    trackPointer(e);
  });
  curves.addEventListener("pointermove", (e) => {
    if (curves.hasPointerCapture(e.pointerId)) trackPointer(e);
  });
  el("replayButton").addEventListener("click", () => {
    if (animation) return pause();
    if (untouched || current === board.length - 1) select(0);
    untouched = false;
    el("context").setAttribute("aria-live", "off");
    const start = performance.now() - board[current].t;
    el("replayButton").textContent = "暂停";
    function step(now) {
      const t = now - start,
        index = nearest(t);
      if (index !== current) select(index);
      if (t >= m.durationMs) pause();
      else animation = requestAnimationFrame(step);
    }
    animation = requestAnimationFrame(step);
  });
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) pause();
  });
  el("report").hidden = false;
  el("loading").hidden = true;
  select(nearest(m.linkT));
  new ResizeObserver(() => drawTraces(board[current])).observe(curves);
  new ResizeObserver(() => drawTrack(board[current])).observe(track);
}

fetch("./flight-24.json", { credentials: "omit" })
  .then((response) => {
    if (!response.ok) throw new Error("Missing local archive");
    return response.json();
  })
  .then(review)
  .catch(() => {
    el("report").hidden = true;
    el("loading").hidden = false;
    el("loading").textContent =
      "未能读取本次实飞数据。请检查 flight-24.json 与页面在同一目录，再刷新。";
  });

// Draws the flight. The page only asks for data; it never sends commands.
"use strict";

const $ = (id) => document.getElementById(id);
const canvas = $("map");
const pen = canvas.getContext("2d");
const css = getComputedStyle(document.documentElement);
const colour = (name) => css.getPropertyValue(`--${name}`).trim();
const calm = matchMedia("(prefers-reduced-motion: reduce)").matches;

const ASK_EVERY_MS = 200;
const ASK_AFTER_LANDING_MS = 1000; // a demo may start another flight
const LOST_AFTER_MS = 3000;
const SHOW_DELAY_S = 0.6; // a little behind real time, so movement is smooth

let flight = null; // field, plan and settings
let samples = []; // every position so far
let events = [];
let finished = false;
let clock = 0; // the moment being shown, on the drone's clock
let replaying = false;
let playing = false;
let replaySpeed = 2;
let lastAnswer = performance.now();
let lastNewData = performance.now();
let arrivals = []; // [page time, drone clock], to measure how fast data comes

// --- Getting data ---

async function askForData() {
  try {
    const answer = await fetch(`/data?start=${samples.length}`);
    const data = await answer.json();
    if (flight && data.id !== flight.id) return location.reload(); // a new flight
    lastAnswer = performance.now();
    const first = !flight;
    flight = data;
    events = data.events;
    if (data.start === samples.length && data.samples.length) {
      samples.push(...data.samples);
      lastNewData = lastAnswer;
      arrivals.push([lastAnswer / 1000, samples.at(-1).t]);
      arrivals = arrivals.filter(([when]) => when > lastAnswer / 1000 - 2);
    }
    if (first) seen.start();
    finished = data.finished;
    if (finished) {
      $("player").hidden = !samples.some((s) => s.armed);
      if (first) startReplay(); // opened after the flight: play it at once
      setTimeout(askForData, ASK_AFTER_LANDING_MS);
      return;
    }
  } catch {
    // The program may be gone. The badge says so after a few seconds.
  }
  setTimeout(askForData, finished ? ASK_AFTER_LANDING_MS : ASK_EVERY_MS);
}

// --- Time: live or replay ---

function flightTimes() {
  const flying = samples.filter((s) => s.armed);
  if (!flying.length) return null;
  return { takeoff: flying[0].t, landing: flying.at(-1).t };
}

function replayRange() {
  const times = flightTimes();
  return [Math.max(samples[0].t, times.takeoff - 1), Math.min(samples.at(-1).t, times.landing + 1)];
}

function startReplay() {
  if (!flightTimes()) return;
  replaying = playing = true;
  clock = replayRange()[0];
}

function moveClock(seconds) {
  if (!samples.length) return;
  if (replaying) {
    const [, end] = replayRange();
    if (playing) clock += seconds * replaySpeed;
    if (clock >= end) {
      clock = end;
      playing = false;
    }
    return;
  }
  const newest = samples.at(-1).t;
  if (!clock || newest - clock > 20) clock = newest;
  // Follow the newest data at the speed at which it arrives.
  const [a, b] = [arrivals[0], arrivals.at(-1)];
  const rate = a && b[0] - a[0] > 0.5 ? (b[1] - a[1]) / (b[0] - a[0]) : 1;
  const behind = newest - SHOW_DELAY_S * (finished ? 0 : rate) - clock;
  clock = Math.min(newest, clock + Math.max(0, rate + 1.5 * behind) * seconds);
}

/** Number of samples up to this moment. */
function countUntil(time) {
  let low = 0;
  let high = samples.length;
  while (low < high) {
    const middle = (low + high) >> 1;
    if (samples[middle].t <= time) low = middle + 1;
    else high = middle;
  }
  return low;
}

/** The drone's state at this moment, between two samples if needed. */
function stateAt(time) {
  const count = countUntil(time);
  const a = samples[Math.max(0, count - 1)];
  const b = samples[Math.min(samples.length - 1, count)];
  return between(a, b, b.t > a.t ? Math.max(0, Math.min(1, (time - a.t) / (b.t - a.t))) : 0);
}

function between(a, b, part) {
  const mix = (name) => a[name] + (b[name] - a[name]) * part;
  const turn = turnBetween(a, b);
  const real = a.true && b.true ? [0, 1].map((i) => a.true[i] + (b.true[i] - a.true[i]) * part) : a.true;
  return { ...a, true: real, x: mix("x"), y: mix("y"), height: mix("height"), speed: mix("speed"), heading: a.heading + turn * part };
}

/** Change of direction in degrees, the short way round. */
const turnBetween = (a, b) => ((b.heading - a.heading + 540) % 360) - 180;

// --- Ground that the camera has seen ---

function isInside(x, y, area) {
  let inside = false;
  area.forEach(([x1, y1], i) => {
    const [x2, y2] = area[(i + 1) % area.length];
    if (y1 > y !== y2 > y && x < x1 + ((x2 - x1) * (y - y1)) / (y2 - y1)) inside = !inside;
  });
  return inside;
}

/** Corners of the ground rectangle under the camera. */
function footprint(s) {
  const angle = (s.heading * Math.PI) / 180; // clockwise from north
  const ahead = [Math.sin(angle), Math.cos(angle)];
  const right = [ahead[1], -ahead[0]];
  const along = (s.height * flight.view_along) / 2;
  const across = (s.height * flight.view_across) / 2;
  return [[1, 1], [1, -1], [-1, -1], [-1, 1]].map(([a, r]) => [
    s.x + ahead[0] * along * a + right[0] * across * r,
    s.y + ahead[1] * along * a + right[1] * across * r,
  ]);
}

/** Old recordings do not say it, then the position counts as good. */
const isTrusted = (s) => s.trusted !== false;

/** How far the drone is from where it thinks it is. */
const metresApart = (s) => (s.true ? Math.hypot(s.true[0] - s.x, s.true[1] - s.y) : 0);

/** The camera counts only near the planned height, not while taking off, and
 * only if we know where the drone is. */
const cameraCounts = (s) => s.armed && isTrusted(s) && s.height >= 0.8 * flight.height_m;

// The field is divided into small squares, each seen or not seen yet. A second,
// hidden picture collects the coloured ground.
const seen = {
  picture: document.createElement("canvas"),
  done: 0, // samples already used

  start() {
    const xs = flight.area.map((p) => p[0]);
    const ys = flight.area.map((p) => p[1]);
    this.left = Math.min(...xs);
    this.top = Math.max(...ys);
    this.width = Math.max(...xs) - this.left;
    this.height = this.top - Math.min(...ys);
    this.scale = 1400 / Math.max(this.width, this.height);
    this.cells = [];
    const size = flight.cell_m;
    for (let x = this.left + size / 2; x < this.left + this.width; x += size) {
      for (let y = this.top - size / 2; y > this.top - this.height; y -= size) {
        if (isInside(x, y, flight.area)) this.cells.push({ x, y, seen: false });
      }
    }
    this.clear();
  },

  clear() {
    this.picture.width = Math.ceil(this.width * this.scale); // also wipes it
    this.picture.height = Math.ceil(this.height * this.scale);
    const p = this.picture.getContext("2d");
    p.setTransform(this.scale, 0, 0, -this.scale, -this.left * this.scale, this.top * this.scale);
    trace(p, flight.area, true);
    p.clip(); // colour only the field itself
    p.fillStyle = p.strokeStyle = colour("seen");
    this.pen = p;
    this.cells.forEach((cell) => (cell.seen = false));
    this.seenCells = 0;
    this.done = 0;
  },

  update(count) {
    if (count < this.done) this.clear(); // the replay went back
    for (; this.done < count; this.done++) {
      const s = samples[this.done];
      if (!cameraCounts(s)) continue;
      // While turning, also use the directions between the two samples.
      const last = samples[Math.max(0, this.done - 1)];
      const steps = cameraCounts(last) ? Math.ceil(Math.abs(turnBetween(last, s)) / 3) || 1 : 1;
      for (let i = 1; i <= steps; i++) this.add(between(last, s, i / steps));
    }
  },

  add(state) {
    const corners = footprint(state);
    this.paint(corners);
    for (const cell of this.cells) {
      if (!cell.seen && isInside(cell.x, cell.y, corners)) {
        cell.seen = true;
        this.seenCells++;
      }
    }
  },

  paint(corners) {
    trace(this.pen, corners, true);
    this.pen.fill();
  },

  percent() {
    return this.cells.length ? (100 * this.seenCells) / this.cells.length : 0;
  },
};

// --- Drawing the map ---

function trace(p, points, closed = false) {
  p.beginPath();
  points.forEach(([x, y], i) => (i ? p.lineTo(x, y) : p.moveTo(x, y)));
  if (closed) p.closePath();
}

/** Fit everything on the screen. Returns a function from metres to pixels. */
function makeView(width, height) {
  const border = (flight.height_m * Math.max(flight.view_across, flight.view_along)) / 4;
  const points = [...flight.area, ...(flight.fence ?? []), ...flight.route, [0, 0]];
  for (let i = 0; i < samples.length; i += 4) {
    points.push([samples[i].x, samples[i].y]);
    if (samples[i].true && samples[i].armed) points.push(samples[i].true);
  }
  let [left, right, bottom, top] = [Infinity, -Infinity, Infinity, -Infinity];
  for (const [x, y] of points) {
    left = Math.min(left, x - border);
    right = Math.max(right, x + border);
    bottom = Math.min(bottom, y - border);
    top = Math.max(top, y + border);
  }
  const room = 56; // for the legend below the map
  const above = samples.every((s) => isTrusted(s) && !s.pilot && !s.motors_warning) ? 0 : 90; // for the notes
  const scale = Math.min(width / (right - left), (height - room - above) / (top - bottom));
  const [cx, cy] = [(left + right) / 2, (bottom + top) / 2];
  const middle = (height - room + above) / 2;
  const place = ([x, y]) => [width / 2 + (x - cx) * scale, middle - (y - cy) * scale];
  const back = (px, py) => [cx + (px - width / 2) / scale, cy - (py - middle) / scale];
  return { scale, place, back };
}

function draw(now) {
  const ratio = devicePixelRatio || 1;
  const [width, height] = [canvas.clientWidth, canvas.clientHeight];
  if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
    canvas.width = Math.round(width * ratio);
    canvas.height = Math.round(height * ratio);
  }
  pen.setTransform(ratio, 0, 0, ratio, 0, 0);
  pen.clearRect(0, 0, width, height);
  if (!flight || !width) return;
  const view = makeView(width, height);
  const place = (points) => points.map(view.place);
  pen.lineJoin = pen.lineCap = "round";

  // Quiet grid. One square is a round number of metres.
  const step = [1, 2, 5, 10, 20, 50, 100, 200, 500, 1000].find((s) => s * view.scale >= 56) || 1000;
  const [left, top] = view.back(0, 0);
  const [right, bottom] = view.back(width, height);
  pen.strokeStyle = "#232323";
  pen.lineWidth = 1;
  pen.beginPath();
  for (let x = Math.ceil(left / step) * step; x < right; x += step) {
    const [px] = view.place([x, 0]);
    pen.moveTo(px, 0);
    pen.lineTo(px, height);
  }
  for (let y = Math.ceil(bottom / step) * step; y < top; y += step) {
    const [, py] = view.place([0, y]);
    pen.moveTo(0, py);
    pen.lineTo(width, py);
  }
  pen.stroke();

  trace(pen, place(flight.area), true);
  pen.fillStyle = "#212121";
  pen.fill();
  pen.globalAlpha = 0.45;
  pen.drawImage(seen.picture, ...view.place([seen.left, seen.top]), seen.width * view.scale, seen.height * view.scale);
  pen.globalAlpha = 1;
  trace(pen, place(flight.area), true);
  pen.strokeStyle = colour("ink");
  pen.lineWidth = 2;
  pen.stroke();

  if (flight.fence) {
    trace(pen, place(flight.fence), true);
    pen.setLineDash([12, 6]);
    const on = !samples.length || stateAt(clock).fence_on !== false;
    pen.strokeStyle = colour(on ? "critical" : "line");
    pen.stroke();
  }

  trace(pen, place(flight.route));
  pen.setLineDash([5, 7]);
  pen.strokeStyle = colour("muted");
  pen.lineWidth = 1.5;
  pen.stroke();
  pen.setLineDash([]);

  if (!samples.length) drawTakeoff(view.place([0, 0]));
  else {
    const state = stateAt(clock);
    const count = countUntil(clock);
    const trail = samples.slice(0, count).filter((s) => s.armed).map((s) => [s.x, s.y]);
    if (trail.length) {
      trace(pen, place([...trail, [state.x, state.y]]));
      pen.strokeStyle = colour("trail");
      pen.lineWidth = 3;
      pen.stroke();
    }
    if (cameraCounts(state)) {
      trace(pen, place(footprint(state)), true);
      pen.strokeStyle = colour("seen");
      pen.lineWidth = 1.5;
      pen.stroke();
    }
    drawTakeoff(view.place([0, 0]));
    const here = view.place([state.x, state.y]);
    if (isTrusted(state)) drawDrone(here, state, now);
    else {
      // The drone's own idea is only a pale picture; the green ring is real.
      pen.globalAlpha = 0.45;
      drawDrone(here, state, now);
      pen.globalAlpha = 1;
      drawTruth(view, state, count);
      label("The drone thinks it is here", here, 40, colour("ink"));
    }
  }
  drawScale(width, height, step, view.scale);
}

/** The true path since the position went bad, and the true place now. */
function drawTruth(view, state, count) {
  if (!state.true) return;
  const first = samples.findIndex((s) => !isTrusted(s));
  const path = samples.slice(Math.max(0, first - 1), count).filter((s) => s.true).map((s) => view.place(s.true));
  const [x, y] = view.place(state.true);
  trace(pen, [...path, [x, y]]);
  pen.strokeStyle = pen.fillStyle = colour("good");
  pen.lineWidth = 3;
  pen.stroke();
  pen.beginPath();
  pen.arc(x, y, 5, 0, 7);
  pen.fill();
  pen.beginPath();
  pen.arc(x, y, 24, 0, 7);
  pen.stroke();
  label("True position (simulator)", [x, y], -36, colour("good"));
}

function label(text, [x, y], below, ink) {
  pen.font = "600 15px system-ui, sans-serif";
  pen.textAlign = "center";
  pen.textBaseline = "middle";
  const half = pen.measureText(text).width / 2 + 8;
  const middle = Math.max(half, Math.min(canvas.clientWidth - half, x));
  pen.lineWidth = 5;
  pen.strokeStyle = colour("page");
  pen.strokeText(text, middle, y + below);
  pen.fillStyle = ink;
  pen.fillText(text, middle, y + below);
}

function drawTakeoff([x, y]) {
  pen.beginPath();
  pen.arc(x, y, 13, 0, 7);
  pen.fillStyle = colour("surface");
  pen.fill();
  pen.strokeStyle = colour("ink");
  pen.lineWidth = 2;
  pen.stroke();
  pen.fillStyle = colour("ink");
  pen.font = "600 14px system-ui, sans-serif";
  pen.textAlign = "center";
  pen.textBaseline = "middle";
  pen.fillText("H", x, y + 1);
}

/** Seen from above. The shadow moves away as the drone climbs. */
function drawDrone([x, y], state, now) {
  const climbed = Math.min(1, Math.max(0, state.height / flight.height_m));
  const shape = (shadow) => {
    pen.save();
    pen.translate(x + (shadow ? 9 * climbed : 0), y + (shadow ? 13 * climbed : 0));
    pen.rotate((state.heading * Math.PI) / 180);
    const ink = shadow ? "rgba(0, 0, 0, 0.45)" : "#ffffff";
    pen.strokeStyle = pen.fillStyle = ink;
    pen.lineWidth = 4;
    const motors = [[-13, -13], [13, -13], [13, 13], [-13, 13]];
    for (const [mx, my] of motors) {
      trace(pen, [[0, 0], [mx, my]]);
      pen.stroke();
      pen.beginPath();
      pen.arc(mx, my, 9, 0, 7);
      if (shadow) {
        pen.fill();
        continue;
      }
      pen.fillStyle = "rgba(255, 255, 255, 0.18)";
      pen.fill();
      pen.lineWidth = 1.5;
      pen.stroke();
      const spin = state.armed && !calm && (playing || !replaying) ? now / 45 : 0.6;
      trace(pen, [[mx - 8 * Math.cos(spin), my - 8 * Math.sin(spin)], [mx + 8 * Math.cos(spin), my + 8 * Math.sin(spin)]]);
      pen.lineWidth = 2;
      pen.stroke();
      pen.lineWidth = 4;
    }
    pen.fillStyle = ink;
    pen.beginPath();
    pen.roundRect(-6, -9, 12, 18, 5);
    pen.fill();
    if (!shadow) {
      trace(pen, [[-5, -11], [0, -19], [5, -11]], true); // the front
      pen.fillStyle = colour("trail");
      pen.fill();
    }
    pen.restore();
  };
  shape(true);
  shape(false);
}

function drawScale(width, height, step, scale) {
  const y = height - 26;
  const x = width - 24 - step * scale;
  pen.strokeStyle = pen.fillStyle = colour("muted");
  pen.lineWidth = 2;
  trace(pen, [[x, y - 4], [x, y], [width - 24, y], [width - 24, y - 4]]);
  pen.stroke();
  pen.font = "13px system-ui, sans-serif";
  pen.textAlign = "center";
  pen.textBaseline = "alphabetic";
  pen.fillText(`${step} m`, x + (step * scale) / 2, y - 8);
  // North arrow
  trace(pen, [[width - 30, 42], [width - 24, 24], [width - 18, 42], [width - 24, 38]], true);
  pen.fill();
  pen.fillText("N", width - 24, 58);
}

// --- Numbers and words ---

function put(id, text) {
  if ($(id).textContent !== text) $(id).textContent = text;
}

function showNumbers() {
  const past = events.filter((e) => e.t <= clock || !samples.length || (finished && !replaying && clock >= samples.at(-1).t - 0.1));
  put("now", past.at(-1)?.text ?? "Waiting for the drone");
  const problem = past.filter((e) => e.problem).at(-1)?.problem;
  $("problem").hidden = !problem;
  put("problem", problem ? `What went wrong: ${problem}` : "");
  put("line", String(past.filter((e) => e.line).at(-1)?.line ?? "–"));
  put("lines", `of ${flight.line_count}`);
  put("seen", String(Math.floor(seen.percent() + 1e-6)));
  $("seen-bar").style.width = `${seen.percent()}%`;
  if (!samples.length) return;
  const s = stateAt(clock);
  $("motors").hidden = !s.motors_warning;
  $("motors").firstChild.textContent = s.motors_warning ?? "";
  $("warning").hidden = !s.pilot_warning;
  $("warning").firstChild.textContent = s.pilot_warning ?? "";
  $("pilot").hidden = !(s.pilot && s.armed);
  $("untrusted").hidden = isTrusted(s);
  put("apart", s.true ? `It is really ${metresApart(s).toFixed(0)} m from where it thinks it is.` : "Nobody knows where it really is.");
  put("ceiling", s.armed && s.fence_on === false ? "Fence off" : flight.ceiling_m ? `Ceiling ${flight.ceiling_m} m` : "");
  put("height", Math.max(0, s.height).toFixed(1));
  put("speed", s.speed.toFixed(1));
  if (s.battery !== null && s.battery >= 0) {
    put("battery", String(s.battery));
    const bar = $("battery-bar");
    bar.style.width = `${s.battery}%`;
    bar.className = s.battery <= 15 ? "critical" : s.battery <= 30 ? "warning" : "";
  }
  const times = flightTimes();
  const seconds = times ? Math.round(Math.max(0, Math.min(clock, times.landing) - times.takeoff)) : 0;
  put("time", `Flight time ${Math.floor(seconds / 60)}:${String(seconds % 60).padStart(2, "0")}`);
}

function showBadge(now) {
  let [text, kind] = ["Live", "live"];
  if (replaying) [text, kind] = ["Replay", "replay"];
  else if (finished) [text, kind] = ["Flight finished", ""];
  else if (now - lastAnswer > LOST_AFTER_MS) [text, kind] = ["No connection to the program", "lost"];
  else if (samples.length && now - lastNewData > LOST_AFTER_MS) [text, kind] = ["No new data from the drone", "lost"];
  else if (!flight) [text, kind] = ["Connecting", ""];
  put("badge", text);
  $("badge").className = `badge ${kind}`;
}

function showPlayer() {
  if ($("player").hidden) return;
  const [start, end] = replayRange();
  put("play", playing ? "Pause" : replaying && clock < end ? "Play" : "Replay");
  if (document.activeElement !== $("seek") || playing) {
    $("seek").value = replaying ? (1000 * (clock - start)) / (end - start) : 1000;
  }
}

// --- Replay controls ---

$("play").onclick = () => {
  if (playing) playing = false;
  else if (replaying && clock < replayRange()[1]) playing = true;
  else startReplay();
};
$("seek").oninput = () => {
  const [start, end] = replayRange();
  replaying = true;
  playing = false;
  clock = start + ((end - start) * $("seek").value) / 1000;
};
for (const button of document.querySelectorAll("[data-speed]")) {
  button.onclick = () => {
    replaySpeed = Number(button.dataset.speed);
    document.querySelectorAll("[data-speed]").forEach((b) => b.setAttribute("aria-pressed", String(b === button)));
  };
}

let before = performance.now();
function frame(now) {
  moveClock(Math.min(1, (now - before) / 1000));
  before = now;
  if (flight) {
    if (samples.length) {
      seen.update(countUntil(clock));
      const state = stateAt(clock);
      if (cameraCounts(state)) seen.paint(footprint(state)); // keeps the edge smooth
    }
    showNumbers();
  }
  draw(now);
  showBadge(now);
  showPlayer();
  requestAnimationFrame(frame);
}

askForData();
requestAnimationFrame(frame);

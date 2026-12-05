import {
  degrees, energyTerms, externalTorques, geometry, multiply, radians, rnea,
  simulateForward, trajectoryModel, trajectorySample, zeros
} from "./physics.js";
import { angleSeries, arm, cart, chart, rneaFlow, setupCanvas } from "./draw.js";

const $ = id => document.getElementById(id);
const numbers = ["₁", "₂", "₃", "₄", "₅", "₆"];
const format = (number, digits = 2) => (Math.abs(number) < 0.5 * 10 ** -digits ? 0 : number).toFixed(digits);
const angles = count => Array.from({ length: count }, (_, index) => "関節 " + (index + 1));

function sliders(id, definitions, update) {
  const group = $(id);
  const inputs = new Map();
  for (const [key, title, min, max, step, initial, unit] of definitions) {
    const row = document.createElement("div");
    row.className = "range-row";
    const control = id + "-" + key;
    row.innerHTML = `<label for="${control}">${title} <output for="${control}"></output></label><input id="${control}" type="range" min="${min}" max="${max}" step="${step}" value="${initial}">`;
    const input = row.querySelector("input");
    const output = row.querySelector("output");
    inputs.set(key, { input, output, unit });
    group.append(row);
  }
  const read = () => Object.fromEntries(Array.from(inputs, ([name, { input, output, unit }]) => {
    output.textContent = input.value + (unit === "°" ? "" : " ") + unit;
    return [name, input.valueAsNumber];
  }));
  group.addEventListener("input", () => update(read()));
  return {
    read,
    set(values) {
      for (const [key, value] of Object.entries(values)) inputs.get(key).input.value = value;
      return read();
    }
  };
}

function table(target, title, headers, labels, rows) {
  const header = headers.map(value => `<th scope="col">${value}</th>`).join("");
  const body = rows.map((row, index) => `<tr><th scope="row">${labels[index]}</th>${row.map(value => `<td>${value}</td>`).join("")}</tr>`).join("");
  $(target).innerHTML = `<div class="table-wrap"><table><caption>${title}</caption><thead><tr><th scope="col">関節</th>${header}</tr></thead><tbody>${body}</tbody></table></div>`;
}

function initializeLoad() {
  const ctx = setupCanvas($("load-plot"));
  function update({ mass, force, direction, q1, q2, q3 }) {
    const q = [q1, q2, q3].map(radians);
    const model = { lengths: [1, 1, 1], masses: [1, 1, 1], load: mass };
    const angle = radians(direction);
    const push = [force * Math.cos(angle), force * Math.sin(angle)];
    const joints = geometry(model.lengths, q).joints;
    const external = externalTorques(joints, push);
    const { matrix, gravity } = energyTerms(model, q, zeros(3));
    arm(ctx, model.lengths, q, { force: push, load: mass });
    table("load-values", "トルク（N·m）", ["重力 G", "外力 JᵀF", "保持 τ"], angles(3), gravity.map((value, i) => [value, external[i], value - external[i]].map(x => format(x))));
    table("load-matrix", "質量行列（kg·m²）", numbers.slice(0, 3).map(n => "q" + n), angles(3), matrix.map(row => row.map(x => format(x))));
  }
  const controls = sliders("load-controls", [
    ["mass", "荷重の質量", 0, 5, 0.25, 1, "kg"],
    ["force", "力の大きさ", 0, 100, 5, 20, "N"],
    ["direction", "力の向き（0° は右）", -180, 180, 5, 0, "°"],
    ["q1", "肩 q₁", -180, 180, 5, 45, "°"],
    ["q2", "ひじ q₂", -180, 180, 5, 20, "°"],
    ["q3", "手首 q₃", -180, 180, 5, -30, "°"]
  ], update);
  update(controls.read());
}

function initializeMethods() {
  const ctx = setupCanvas($("method-plot"));
  const countPicker = $("method-count");
  const motionPicker = $("method-motion");
  const timings = $("method-time");
  let phase = 0;
  function inputs() {
    const n = Number(countPicker.value);
    const model = { lengths: Array(n).fill(0.5), masses: Array(n).fill(1) };
    const q = Array.from({ length: n }, (_, i) => radians([30, -45, 65][i % 3]));
    const qd = motionPicker.value === "still" ? zeros(n) : q.map((_, i) => i % 2 ? -0.7 : 1.2);
    const qdd = motionPicker.value === "accel" ? q.map((_, i) => i % 2 ? 1 : -1.4) : zeros(n);
    return { n, model, q, qd, qdd };
  }
  function direct(model, q, qd, qdd) {
    const terms = energyTerms(model, q, qd);
    return multiply(terms.matrix, qdd).map((value, i) => value + terms.velocity[i] + terms.gravity[i]);
  }
  function update() {
    const { n, model, q, qd, qdd } = inputs();
    const lagrange = direct(model, q, qd, qdd);
    const recursive = rnea(model, q, qd, qdd);
    const maximum = Math.max(...lagrange.map((value, i) => Math.abs(value - recursive[i])));
    rneaFlow(ctx, n, phase);
    $("method-phase").textContent = ["準備。姿勢・速度・加速度をそろえる", "往路。土台 → 手先へ、速度と加速度", "復路。手先 → 土台へ、力とモーメント"][phase];
    table("method-values", `トルク（N·m）／最大差 ${maximum.toExponential(1)}`, ["M・C・G", "RNEA"], angles(n), lagrange.map((value, i) => [format(value, 4), format(recursive[i], 4)]));
  }
  $("method-next").addEventListener("click", () => {
    phase = (phase + 1) % 3;
    update();
  });
  [countPicker, motionPicker].forEach(select => select.addEventListener("change", () => {
    timings.textContent = "";
    update();
  }));
  $("method-bench").addEventListener("click", () => {
    const { n, model, q, qd, qdd } = inputs();
    const poses = Array.from({ length: 500 }, (_, i) => q.map(value => value + 0.3 * Math.sin(i / 28)));
    function measure(fn) {
      for (const pose of poses.slice(0, 100)) fn(model, pose, qd, qdd);
      const start = performance.now();
      for (const pose of poses) fn(model, pose, qd, qdd);
      return performance.now() - start;
    }
    timings.textContent = `${n} 関節・500 姿勢の評価時間。M・C・G ${format(measure(direct), 1)} ms ／ RNEA ${format(measure(rnea), 1)} ms`;
  });
  update();
}

function initializeGravity() {
  const ctx = setupCanvas($("gravity-plot"));
  const model = { lengths: [0.4, 0.3, 0.2], masses: [2, 1.5, 1] };
  function update({ q1, q2, q3 }) {
    const q = [q1, q2, q3].map(radians);
    const { gravity } = energyTerms(model, q, zeros(3));
    arm(ctx, model.lengths, q, { scale: 158, weights: model.masses, torques: gravity });
    table("gravity-values", "静止に必要なトルク", ["G（N·m）"], angles(3), gravity.map(x => [format(x)]));
  }
  const controls = sliders("gravity-controls", [
    ["q1", "肩 q₁", -180, 180, 5, 0, "°"],
    ["q2", "ひじ q₂", -180, 180, 5, 0, "°"],
    ["q3", "手首 q₃", -180, 180, 5, 0, "°"]
  ], update);
  $("gravity-presets").addEventListener("click", event => {
    const button = event.target.closest("button");
    if (!button) return;
    const [q1, q2, q3] = button.dataset.angles.split(",");
    update(controls.set({ q1, q2, q3 }));
  });
  update(controls.read());
}

function player(id, draw) {
  const button = $(id + "-play");
  let interval = 1;
  let count = 1;
  let frame = 0;
  let handle = 0;
  let start;

  function stop() {
    cancelAnimationFrame(handle);
    handle = 0;
    button.textContent = "▶ 再生";
  }
  function seek(index) {
    frame = index;
    draw(index, interval * index);
  }
  function animate(timestamp) {
    start ??= timestamp - frame * interval * 1000;
    const index = Math.min(count - 1, Math.floor((timestamp - start) / (interval * 1000)));
    if (index !== frame) seek(index);
    if (index === count - 1) stop();
    else handle = requestAnimationFrame(animate);
  }
  button.addEventListener("click", () => {
    if (handle) {
      stop();
      return;
    }
    if (frame === count - 1) seek(0);
    start = undefined;
    button.textContent = "一時停止";
    handle = requestAnimationFrame(animate);
  });
  $(id + "-reset").addEventListener("click", () => {
    stop();
    seek(0);
  });
  return {
    stop,
    redraw: () => seek(frame),
    set(frames, spacing) {
      stop();
      interval = spacing;
      count = frames;
      seek(0);
    }
  };
}

function initializeInverse() {
  const ctx = setupCanvas($("inverse-plot"));
  const picker = $("inverse-path");
  const termsPicker = $("inverse-terms");
  const samplesPerCycle = 160;
  let samples;
  let track;
  let series;
  let duration;
  $("inverse-values").innerHTML = '<p class="note">時刻 <output></output></p><div id="inverse-current"></div>';
  const timeOutput = $("inverse-values").querySelector("output");
  const playback = player("inverse", (index, time) => {
    const sample = samples[index];
    arm(ctx, trajectoryModel.lengths, sample.q, { origin: [172, 159], scale: 150, depth: 208, track });
    chart(ctx, series, index, duration, "N·m");
    timeOutput.value = format(time) + " s";
    table("inverse-current", "現在のトルク（N·m）", ["M q̈", "C", "G", "選択後"], angles(2),
      series.map((row, i) => [sample.inertia[i], sample.velocity[i], sample.gravity[i], row[index]].map(x => format(x))));
  });
  function updateTerms() {
    const selected = [...termsPicker.querySelectorAll("input:checked")].map(input => input.value);
    series = [0, 1].map(i => samples.map(sample => selected.reduce((sum, term) => sum + sample[term][i], 0)));
  }
  function update({ frequency }) {
    duration = 1 / frequency;
    const timeStep = duration / samplesPerCycle;
    samples = Array.from({ length: samplesPerCycle + 1 }, (_, i) => trajectorySample(picker.value, frequency, i * timeStep));
    track = samples.map(sample => geometry(trajectoryModel.lengths, sample.q).joints.at(-1));
    updateTerms();
    playback.set(samples.length, timeStep);
  }
  const controls = sliders("inverse-controls", [["frequency", "周期運動の周波数", 0.2, 2, 0.1, 0.5, "Hz"]], update);
  picker.addEventListener("change", () => update(controls.read()));
  termsPicker.addEventListener("change", () => {
    updateTerms();
    playback.redraw();
  });
  update(controls.read());
  return playback;
}

function initializeForward() {
  const ctx = setupCanvas($("forward-plot"));
  const picker = $("forward-system");
  const mode = $("forward-mode");
  const controlsGroup = $("forward-controls");
  const axes = $("forward-legend");
  let simulation;
  let series;
  let cartSelected;
  function update({ input }) {
    cartSelected = picker.value === "cart";
    controlsGroup.querySelector("label").firstChild.textContent = cartSelected ? "台車を押す力 " : "肩のトルク ";
    controlsGroup.querySelector("output").textContent = input + (cartSelected ? " N" : " N·m");
    simulation = simulateForward(picker.value, input, mode.value === "pulse");
    series = angleSeries(simulation.samples, cartSelected ? [2] : simulation.model.lengths.map((_, i) => i));
    axes.innerHTML = cartSelected ? "<span>━ ポールの傾き</span>" : `<span>━ 関節 1</span><span class="mint-ink">━ 関節 2</span>${series.length === 3 ? '<span style="color:#385384">━ 関節 3</span>' : ""}`;
    playback.set(simulation.samples.length, simulation.interval);
  }
  const playback = player("forward", (index, time) => {
    const state = simulation.samples[index];
    if (cartSelected) cart(ctx, state);
    else arm(ctx, simulation.model.lengths, state.slice(0, series.length), { origin: [240, 103], scale: 73, depth: 208 });
    chart(ctx, series, index, 4, "角度 °");
    const angle = series.map((values, i) => (cartSelected ? "傾き" : "q" + numbers[i]) + " " + format(values[index], 1) + "°");
    $("forward-values").textContent = [format(time) + " s", ...angle].join("  ／  ");
  });
  const controls = sliders("forward-controls", [["input", "肩のトルク", -15, 15, 0.5, 5, "N·m"]], update);
  [picker, mode].forEach(select => select.addEventListener("change", () => update(controls.read())));
  update(controls.read());
  return playback;
}

const slides = [...document.querySelectorAll(".slide")];
const tabs = [...document.querySelectorAll(".tabs a")];
const previous = $("previous");
const next = $("next");
const labs = {
  load: initializeLoad, methods: initializeMethods, gravity: initializeGravity,
  inverse: initializeInverse, forward: initializeForward
};
const initialized = new Map();
let current = -1;

function showSlide(scroll, focus = false) {
  const match = slides.findIndex(slide => "#" + slide.id === location.hash);
  if (match < 0 && location.hash && current >= 0) return;
  const index = Math.max(0, match);
  const id = slides[index].id;
  if (index !== current) {
    initialized.get(slides[current]?.id)?.stop();
    current = index;
    slides.forEach((slide, i) => {
      slide.hidden = i !== current;
      slide.classList.remove("is-entering");
      if (i === current) {
        slide.classList.add("is-entering");
        tabs[i].setAttribute("aria-current", "step");
      } else tabs[i].removeAttribute("aria-current");
    });
    if (labs[id] && !initialized.has(id)) initialized.set(id, labs[id]());
    previous.hidden = current === 0;
    previous.href = "#" + slides[Math.max(0, current - 1)].id;
    next.href = "#" + slides[(current + 1) % slides.length].id;
    next.textContent = current === slides.length - 1 ? "はじめに戻る ↺" : "次へ →";
    $("page-count").textContent = `${current + 1} / ${slides.length}`;
    document.querySelector(".progress div").style.width = (current + 1) / slides.length * 100 + "%";
  }
  const activeTab = tabs[index];
  const tabStrip = activeTab.parentElement;
  const tabBounds = activeTab.getBoundingClientRect();
  const stripBounds = tabStrip.getBoundingClientRect();
  if (tabBounds.left < stripBounds.left || tabBounds.right > stripBounds.right) {
    tabStrip.scrollLeft += tabBounds.left - stripBounds.left - 10;
  }
  if (scroll) {
    if (id === "start") window.scrollTo(0, 0);
    else slides[index].scrollIntoView({ block: "start" });
  }
  if (focus) {
    const heading = slides[index].querySelector("h2");
    heading.tabIndex = -1;
    heading.focus({ preventScroll: true });
  }
}

document.addEventListener("click", event => {
  const link = event.target.closest('a[href^="#"]');
  if (!link || !slides.some(slide => "#" + slide.id === link.hash) || event.metaKey || event.ctrlKey || event.shiftKey || event.altKey) return;
  event.preventDefault();
  if (location.hash !== link.hash) history.pushState(null, "", link.hash);
  showSlide(true, true);
});
window.addEventListener("hashchange", () => showSlide(true));
document.addEventListener("keydown", event => {
  if (event.altKey || event.ctrlKey || event.metaKey || event.shiftKey || event.target.closest("input, select, button, summary, textarea, a, [contenteditable]")) return;
  const step = event.key === "ArrowLeft" ? -1 : event.key === "ArrowRight" ? 1 : 0;
  if (!step || !slides[current + step]) return;
  event.preventDefault();
  history.pushState(null, "", "#" + slides[current + step].id);
  showSlide(true, true);
});
showSlide(Boolean(location.hash));

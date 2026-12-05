import { degrees, geometry } from "./physics.js";

export const ink = "#26302b";
export const orange = "#a24623";
export const green = "#21674d";
export const blue = "#385384";
export const width = 480;
export const height = 360;

export function setupCanvas(canvas) {
  const density = Math.min(2.5, Math.max(1.5, window.devicePixelRatio));
  canvas.width = Math.round(width * density);
  canvas.height = Math.round(height * density);
  const context = canvas.getContext("2d");
  context.scale(canvas.width / width, canvas.height / height);
  return context;
}

function line(ctx, [x1, y1], [x2, y2], color, weight = 1) {
  ctx.beginPath();
  ctx.strokeStyle = color;
  ctx.lineWidth = weight;
  ctx.lineCap = "round";
  ctx.moveTo(x1, y1);
  ctx.lineTo(x2, y2);
  ctx.stroke();
}

function dot(ctx, x, y, radius, color, border) {
  ctx.beginPath();
  ctx.arc(x, y, radius, 0, 2 * Math.PI);
  ctx.fillStyle = color;
  ctx.fill();
  if (border) {
    ctx.lineWidth = 2;
    ctx.strokeStyle = border;
    ctx.stroke();
  }
}

function text(ctx, label, x, y, color = ink, alignment = "left") {
  ctx.font = 'bold 16px "Yu Gothic", Meiryo, sans-serif';
  ctx.fillStyle = color;
  ctx.textAlign = alignment;
  ctx.fillText(label, x, y);
}

function arrow(ctx, start, end, color) {
  const angle = Math.atan2(end[1] - start[1], end[0] - start[0]);
  line(ctx, start, end, color, 3.5);
  arrowHead(ctx, end, angle, color);
}

function arrowHead(ctx, [x, y], angle, color) {
  for (const offset of [-0.56, 0.56]) {
    const back = [x - 10 * Math.cos(angle + offset), y - 10 * Math.sin(angle + offset)];
    line(ctx, [x, y], back, color, 3.5);
  }
}

function grid(ctx, w = width, h = height) {
  ctx.fillStyle = "#edf3e8";
  ctx.fillRect(0, 0, w, h);
  for (let x = 0; x <= w; x += 20) line(ctx, [x, 0], [x, h], "#dce7da");
  for (let y = 0; y <= h; y += 20) line(ctx, [0, y], [w, y], "#dce7da");
}

export function arm(ctx, lengths, q, options = {}) {
  const { origin = [240, 180], scale = 43, depth = height, track, force, load, torques, weights } = options;
  grid(ctx, width, depth);
  const point = ([x, y]) => [origin[0] + x * scale, origin[1] - y * scale];
  const { joints, centers } = geometry(lengths, q);
  const pixels = joints.map(point);
  const tip = pixels.at(-1);
  const base = pixels[0];
  line(ctx, [0, base[1]], [width, base[1]], "#b8cabc");
  line(ctx, [base[0], 0], [base[0], depth], "#b8cabc");
  if (track?.length) {
    ctx.beginPath();
    ctx.setLineDash([4, 5]);
    ctx.strokeStyle = green;
    ctx.lineWidth = 2;
    for (const location of track) ctx.lineTo(...point(location));
    ctx.stroke();
    ctx.setLineDash([]);
  }
  ctx.fillStyle = ink;
  ctx.fillRect(base[0] - 20, base[1] + 7, 40, 10);
  for (let i = 0; i < lengths.length; i += 1) {
    line(ctx, pixels[i], pixels[i + 1], ink, 13);
    line(ctx, pixels[i], pixels[i + 1], "#f3be55", 8);
  }
  pixels.forEach(([x, y], i) => {
    dot(ctx, x, y, i === lengths.length ? 6 : 9, "#fffdf6", ink);
    if (i < lengths.length) text(ctx, String(i + 1), x - 14, y + 26, ink, "center");
  });
  if (load > 0) {
    ctx.fillStyle = orange;
    ctx.fillRect(tip[0] - 9, tip[1] - 9, 18, 18);
  }
  if (force && Math.hypot(...force) > 0) {
    arrow(ctx, tip, [tip[0] + force[0] * 0.38, tip[1] - force[1] * 0.38], green);
  }
  if (weights) centers.forEach((center, i) => {
    const [x, y] = point(center);
    dot(ctx, x, y, 4.5, orange);
    arrow(ctx, [x, y], [x, y + 12 + weights[i] * 8], orange);
  });
  if (torques) torques.forEach((torque, i) => {
    if (Math.abs(torque) < 0.04) return;
    const [x, y] = pixels[i];
    const radius = 18 + Math.min(9, Math.abs(torque) * 0.4);
    const start = -Math.PI / 2;
    const end = start - Math.sign(torque) * (0.45 + Math.min(2.3, Math.abs(torque) / 4));
    ctx.beginPath();
    ctx.strokeStyle = green;
    ctx.lineWidth = 3;
    ctx.arc(x, y, radius, start, end, torque > 0);
    ctx.stroke();
    arrowHead(ctx, [x + radius * Math.cos(end), y + radius * Math.sin(end)], end - Math.sign(torque) * Math.PI / 2, green);
  });
}

export function rneaFlow(ctx, count, phase) {
  grid(ctx);
  const xs = Array.from({ length: count }, (_, i) => 52 + i * 376 / (count - 1));
  const ys = xs.map((_, i) => 177 + (i % 2 ? -15 : 15));
  text(ctx, "土台側", 26, 315);
  text(ctx, "手先側", 454, 315, ink, "right");
  arrow(ctx, [52, 95], [428, 95], phase === 1 ? green : "#9eb3a5");
  arrow(ctx, [428, 255], [52, 255], phase === 2 ? orange : "#b8a996");
  if (phase) text(ctx, phase === 1 ? "速度・加速度" : "力・モーメント", 240, phase === 1 ? 75 : 281, phase === 1 ? green : orange, "center");
  for (let i = 1; i < xs.length; i += 1) {
    line(ctx, [xs[i - 1], ys[i - 1]], [xs[i], ys[i]], ink, 8);
  }
  xs.forEach((x, i) => {
    dot(ctx, x, ys[i], 17, phase === 1 ? "#a7d9b9" : "#f6cf7a", ink);
    text(ctx, String(i + 1), x, ys[i] + 6, ink, "center");
  });
}

export function cart(ctx, state) {
  grid(ctx, width, 205);
  const [position, , angle] = state;
  const x = 240 + 80 * Math.tanh(position / 2.1);
  const y = 121;
  line(ctx, [0, y + 30], [width, y + 30], "#7a8b7c", 2);
  const offset = ((x - position * 90) % 40 + 40) % 40;
  for (let n = offset - 40; n < width; n += 40) line(ctx, [n, y + 30], [n - 8, y + 38], "#7a8b7c", 2);
  ctx.fillStyle = "#f3be55";
  ctx.fillRect(x - 40, y, 80, 20);
  ctx.strokeStyle = ink;
  ctx.lineWidth = 2;
  ctx.strokeRect(x - 40, y, 80, 20);
  dot(ctx, x - 25, y + 22, 7, ink);
  dot(ctx, x + 25, y + 22, 7, ink);
  const tip = [x + 79 * Math.sin(angle), y - 79 * Math.cos(angle)];
  line(ctx, [x, y], tip, green, 7);
  dot(ctx, ...tip, 8, "#f3be55", ink);
  dot(ctx, x, y, 4, "#fffdf6", ink);
  text(ctx, `台車 x = ${position.toFixed(2)} m`, 16, 26);
}

export function chart(ctx, series, cursor, endTime, unit, top = 208) {
  const colors = [orange, green, blue];
  const left = 60;
  const right = 462;
  const bottom = height - 32;
  const extent = Math.max(0.1, ...series.flat().map(Math.abs));
  const x = index => left + index / (series[0].length - 1) * (right - left);
  const y = value => (top + bottom) / 2 - value / extent * (bottom - top) * 0.39;
  ctx.fillStyle = "#f5faf3";
  ctx.fillRect(0, top, width, height - top);
  line(ctx, [left, top + 7], [left, bottom], "#b9c8b9");
  line(ctx, [left, bottom], [right, bottom], "#b9c8b9");
  line(ctx, [left, y(0)], [right, y(0)], "#b9c8b9");
  text(ctx, unit, width - 17, top + 19, ink, "right");
  text(ctx, (extent < 10 ? extent.toFixed(1) : extent.toFixed(0)), left - 8, y(extent) + 5, ink, "right");
  text(ctx, "0", left - 8, y(0) + 5, ink, "right");
  text(ctx, "0 s", left, bottom + 21);
  text(ctx, `${endTime.toFixed(2)} s`, right, bottom + 21, ink, "right");
  series.forEach((values, index) => {
    ctx.beginPath();
    ctx.lineWidth = 2.5;
    ctx.strokeStyle = colors[index];
    values.forEach((value, i) => ctx.lineTo(x(i), y(value)));
    ctx.stroke();
  });
  line(ctx, [x(cursor), top + 6], [x(cursor), bottom], ink, 1.4);
  series.forEach((values, i) => dot(ctx, x(cursor), y(values[cursor]), 4.5, colors[i], "#fffdf6"));
}

export const angleSeries = (samples, indices) => indices.map(i => samples.map(state => degrees(state[i])));

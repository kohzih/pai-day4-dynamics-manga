export const GRAVITY = 9.81;
export const radians = degrees => degrees * Math.PI / 180;
export const degrees = angle => angle * 180 / Math.PI;
export const zeros = count => Array(count).fill(0);
const add = ([x, y], [u, v]) => [x + u, y + v];
const scale = ([x, y], factor) => [x * factor, y * factor];
const vector = (length, angle) => [length * Math.cos(angle), length * Math.sin(angle)];
const rotate = ([x, y]) => [-y, x];
const dot = ([x, y], [u, v]) => x * u + y * v;
const cross = ([x, y], [u, v]) => x * v - y * u;

export function geometry(lengths, q) {
  const joints = [[0, 0]];
  const centers = [];
  const segments = [];
  let angle = 0;
  for (let i = 0; i < q.length; i += 1) {
    angle += q[i];
    const segment = vector(lengths[i], angle);
    segments.push(segment);
    centers.push(add(joints[i], scale(segment, 0.5)));
    joints.push(add(joints[i], segment));
  }
  return { joints, centers, segments };
}

export function externalTorques(joints, force) {
  const [tipX, tipY] = joints.at(-1);
  return joints.slice(0, -1).map(([x, y]) => cross([tipX - x, tipY - y], force));
}

// Numerical M, C, G from the energy-based model. J enters the kinetic
// energy as JᵀmJ and dV/dq gives G. The zero-q̈ COM acceleration yields C.
export function energyTerms(model, q, velocity) {
  const { lengths, masses, inertias = zeros(q.length), load = 0 } = model;
  const { joints, centers, segments } = geometry(lengths, q);
  const matrix = q.map(() => zeros(q.length));
  const gravity = zeros(q.length);
  const speed = zeros(q.length);
  let omega = 0;
  let baseAcceleration = [0, 0];

  function project(point, acceleration, mass, inertia, count) {
    const jacobian = joints.slice(0, count).map(([x, y]) => rotate([point[0] - x, point[1] - y]));
    for (let i = 0; i < count; i += 1) {
      gravity[i] += mass * GRAVITY * jacobian[i][1];
      speed[i] += mass * dot(jacobian[i], acceleration);
      for (let j = 0; j < count; j += 1) {
        matrix[i][j] += mass * dot(jacobian[i], jacobian[j]) + inertia;
      }
    }
  }

  for (let i = 0; i < q.length; i += 1) {
    omega += velocity[i];
    const radial = scale(segments[i], -(omega ** 2));
    project(centers[i], add(baseAcceleration, scale(radial, 0.5)), masses[i], inertias[i], i + 1);
    baseAcceleration = add(baseAcceleration, radial);
  }
  if (load) project(joints.at(-1), baseAcceleration, load, 0, q.length);
  return { matrix, velocity: speed, gravity };
}

export function multiply(matrix, values) {
  return matrix.map(row => row.reduce((sum, value, index) => sum + value * values[index], 0));
}

// Planar recursive Newton–Euler, with all forces in world coordinates.
export function rnea(model, q, velocity, acceleration) {
  const { lengths, masses, inertias = zeros(q.length) } = model;
  const links = [];
  let angle = 0;
  let omega = 0;
  let alpha = 0;
  let jointAcceleration = [0, GRAVITY];
  for (let i = 0; i < q.length; i += 1) {
    angle += q[i];
    omega += velocity[i];
    alpha += acceleration[i];
    const link = vector(lengths[i], angle);
    const linearChange = add(scale(rotate(link), alpha), scale(link, -(omega ** 2)));
    const centerAcceleration = add(jointAcceleration, scale(linearChange, 0.5));
    links.push({ link, force: scale(centerAcceleration, masses[i]), moment: inertias[i] * alpha });
    jointAcceleration = add(jointAcceleration, linearChange);
  }
  let force = scale(jointAcceleration, model.load ?? 0);
  let moment = 0;
  const torque = zeros(q.length);
  for (let i = q.length - 1; i >= 0; i -= 1) {
    const part = links[i];
    moment += cross(part.link, force) + cross(scale(part.link, 0.5), part.force) + part.moment;
    force = add(force, part.force);
    torque[i] = moment;
  }
  return torque;
}

// Small symmetric positive definite joint-space system. Solve via Cholesky.
function solveMassMatrix(matrix, rhs) {
  const n = rhs.length;
  const lower = rhs.map(() => zeros(n));
  for (let i = 0; i < n; i += 1) {
    for (let j = 0; j <= i; j += 1) {
      let sum = matrix[i][j];
      for (let k = 0; k < j; k += 1) sum -= lower[i][k] * lower[j][k];
      lower[i][j] = i === j ? Math.sqrt(sum) : sum / lower[j][j];
    }
  }
  const intermediate = zeros(n);
  for (let i = 0; i < n; i += 1) {
    let sum = rhs[i];
    for (let j = 0; j < i; j += 1) sum -= lower[i][j] * intermediate[j];
    intermediate[i] = sum / lower[i][i];
  }
  const result = zeros(n);
  for (let i = n - 1; i >= 0; i -= 1) {
    let sum = intermediate[i];
    for (let j = i + 1; j < n; j += 1) sum -= lower[j][i] * result[j];
    result[i] = sum / lower[i][i];
  }
  return result;
}

function armDerivative(model, input, state) {
  const count = model.lengths.length;
  const q = state.slice(0, count);
  const qd = state.slice(count);
  const terms = energyTerms(model, q, qd);
  const net = terms.gravity.map((gravity, i) => (i === 0 ? input : 0) - gravity - terms.velocity[i]);
  return [...qd, ...solveMassMatrix(terms.matrix, net)];
}

function cartDerivative(force, [, dx, angle, omega]) {
  const cartMass = 1;
  const poleMass = 0.2;
  const length = 0.5;
  const sine = Math.sin(angle);
  const cosine = Math.cos(angle);
  const acceleration = (force + poleMass * sine * (length * omega ** 2 - GRAVITY * cosine))
    / (cartMass + poleMass * sine ** 2);
  return [dx, acceleration, omega, (GRAVITY * sine - acceleration * cosine) / length];
}

function rk4(state, dt, derivative) {
  const offset = (slope, step) => state.map((value, i) => value + step * slope[i]);
  const k1 = derivative(state);
  const k2 = derivative(offset(k1, dt / 2));
  const k3 = derivative(offset(k2, dt / 2));
  const k4 = derivative(offset(k3, dt));
  return state.map((value, i) => value + dt * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]) / 6);
}

export function simulateForward(system, input, pulse) {
  const cart = system === "cart";
  const count = Number(system);
  const model = { lengths: [0.5, 0.4, 0.3].slice(0, count), masses: [10, 0.8, 0.6].slice(0, count) };
  const initial = cart ? [0, 0, radians(5), 0] : [[30, 30, 20].slice(0, count).map(radians), zeros(count)].flat();
  const samples = [initial];
  const dt = 0.0025;
  const substeps = 8;
  let state = initial;
  for (let i = 0; i < 4 / dt; i += 1) {
    const activeInput = pulse && i >= 0.1 / dt ? 0 : input;
    state = rk4(state, dt, vector => cart ? cartDerivative(activeInput, vector) : armDerivative(model, activeInput, vector));
    if ((i + 1) % substeps === 0) samples.push(state);
  }
  return { model, samples, interval: dt * substeps };
}

export const trajectoryModel = {
  lengths: [0.5, 0.4],
  masses: [1, 0.8],
  inertias: [0.5 ** 2 / 12, 0.8 * 0.4 ** 2 / 12]
};

export function trajectoryPose(path, phase) {
  if (path === "sine") return [Math.PI / 4 + 0.45 * Math.sin(phase), -1.15 + 0.4 * Math.sin(phase)];
  const rounded = value => path === "square" ? Math.tanh(value * 2.5) / Math.tanh(2.5) : value;
  const x = 0.49 + 0.14 * rounded(Math.cos(phase));
  const y = 0.33 + 0.14 * rounded(Math.sin(phase));
  const [a, b] = trajectoryModel.lengths;
  const cosine = (x * x + y * y - a * a - b * b) / (2 * a * b);
  const elbow = -Math.acos(Math.min(1, Math.max(-1, cosine)));
  const shoulder = Math.atan2(y, x) - Math.atan2(b * Math.sin(elbow), a + b * Math.cos(elbow));
  return [shoulder, elbow];
}

export function trajectorySample(path, frequency, time) {
  const phaseSpeed = 2 * Math.PI * frequency;
  const phase = phaseSpeed * time;
  const epsilon = 0.001;
  const q = trajectoryPose(path, phase);
  const before = trajectoryPose(path, phase - epsilon);
  const after = trajectoryPose(path, phase + epsilon);
  const qd = q.map((_, i) => (after[i] - before[i]) * phaseSpeed / (2 * epsilon));
  const qdd = q.map((value, i) => (after[i] - 2 * value + before[i]) * (phaseSpeed / epsilon) ** 2);
  const terms = energyTerms(trajectoryModel, q, qd);
  return { q, inertia: multiply(terms.matrix, qdd), velocity: terms.velocity, gravity: terms.gravity };
}

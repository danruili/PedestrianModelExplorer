export function vec(x = 0, y = 0) { return { x, y }; }
export function add(a, b) { return { x: a.x + b.x, y: a.y + b.y }; }
export function sub(a, b) { return { x: a.x - b.x, y: a.y - b.y }; }
export function mul(v, scalar) { return { x: v.x * scalar, y: v.y * scalar }; }
export function dot(a, b) { return a.x * b.x + a.y * b.y; }
export function mag(v) { return Math.hypot(v.x, v.y); }
export function tangent(normal) { return { x: -normal.y, y: normal.x }; }
export function rand(min, max) { return min + Math.random() * (max - min); }

export function normalize(v) {
  const m = mag(v);
  return m > 1e-8 ? mul(v, 1 / m) : vec(0, 0);
}

export function clampMagnitude(v, maxValue) {
  const m = mag(v);
  return m <= maxValue ? v : mul(v, maxValue / m);
}

export function rotate(v, angle) {
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  return { x: v.x * c - v.y * s, y: v.x * s + v.y * c };
}

export function gaussian() {
  let u = 0;
  let v = 0;
  while (u === 0) u = Math.random();
  while (v === 0) v = Math.random();
  return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
}

export function angleBetween(a, b) {
  const ma = mag(a);
  const mb = mag(b);
  if (ma < 1e-8 || mb < 1e-8) return Math.PI;
  const c = Math.max(-1, Math.min(1, dot(a, b) / (ma * mb)));
  return Math.acos(c);
}

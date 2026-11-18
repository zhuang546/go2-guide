/* Grid planning only. No robot connection. Unknown cells are always blocked. */
(function (root) {
  'use strict';
  class Heap {
    constructor() { this.a = []; }
    push(item) {
      const a = this.a; let i = a.length; a.push(item);
      while (i > 0) { const p = (i - 1) >> 1; if (a[p].f <= item.f) break; a[i] = a[p]; i = p; }
      a[i] = item;
    }
    pop() {
      const a = this.a, first = a[0], last = a.pop();
      if (a.length) {
        let i = 0;
        while (i * 2 + 1 < a.length) {
          let c = i * 2 + 1;
          if (c + 1 < a.length && a[c + 1].f < a[c].f) c++;
          if (last.f <= a[c].f) break;
          a[i] = a[c]; i = c;
        }
        a[i] = last;
      }
      return first;
    }
  }
  // Exact squared Euclidean distance transform, with padded blocked map borders.
  function edt1(f) {
    const n = f.length, d = new Float64Array(n), v = new Int32Array(n), z = new Float64Array(n + 1);
    let k = 0; v[0] = 0; z[0] = -Infinity; z[1] = Infinity;
    for (let q = 1; q < n; q++) {
      let s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * (q - v[k]));
      while (s <= z[k]) {
        k--; s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * (q - v[k]));
      }
      k++; v[k] = q; z[k] = s; z[k + 1] = Infinity;
    }
    k = 0;
    for (let q = 0; q < n; q++) {
      while (z[k + 1] < q) k++;
      d[q] = (q - v[k]) ** 2 + f[v[k]];
    }
    return d;
  }
  function classify(map) {
    const { width: w, height: h, pixels, freeThreshold = .196, occupiedThreshold = .65 } = map;
    if (!Number.isInteger(w) || !Number.isInteger(h) || w < 1 || h < 1 || pixels.length !== w * h) throw Error('地図のサイズが不正です');
    if (!(freeThreshold >= 0 && freeThreshold < occupiedThreshold && occupiedThreshold <= 1)) throw Error('障害物判定の設定が不正です');
    return Uint8Array.from(pixels, p => {
      if (!Number.isFinite(p) || p < 0 || p > 255) throw Error('画素が不正です');
      const occupancy = map.negate ? p / 255 : 1 - p / 255;
      return occupancy < freeThreshold ? 0 : occupancy > occupiedThreshold ? 1 : 2;
    });
  }
  function clearanceField(map, classes = classify(map)) {
    const w = map.width + 2, h = map.height + 2, temp = new Float64Array(w * h);
    const line = new Float64Array(Math.max(w, h));
    for (let y = 0; y < h; y++) {
      for (let x = 0; x < w; x++) line[x] = x === 0 || y === 0 || x === w - 1 || y === h - 1 || classes[(y - 1) * map.width + x - 1] !== 0 ? 0 : 1e12;
      temp.set(edt1(line.subarray(0, w)), y * w);
    }
    const field = new Float64Array(map.width * map.height);
    for (let x = 1; x < w - 1; x++) {
      for (let y = 0; y < h; y++) line[y] = temp[y * w + x];
      const d = edt1(line.subarray(0, h));
      for (let y = 1; y < h - 1; y++) field[(y - 1) * map.width + x - 1] = Math.sqrt(d[y]);
    }
    return field;
  }
  function validConfig(config) {
    if (!Number.isFinite(config.resolution) || config.resolution <= 0 || !Array.isArray(config.origin) || config.origin.length !== 3 || config.origin.some(v => !Number.isFinite(v))) throw Error('地図の解像度・原点が不正です');
  }
  function maskFor(map, field, config, radius) {
    validConfig(config);
    if (!Number.isFinite(radius) || radius < 0) throw Error('機体半径は0以上にしてください');
    // Two half-cell diagonals cover both obstacle squares and all points of traversed cells.
    const limit = radius / config.resolution + Math.SQRT2;
    return Uint8Array.from(field, value => value > limit + 1e-10 ? 1 : 0);
  }
  function gridToWorld(map, config, cell) {
    validConfig(config);
    const lx = (cell.x + .5) * config.resolution, ly = (map.height - cell.y - .5) * config.resolution;
    const [ox, oy, yaw] = config.origin, c = Math.cos(yaw), s = Math.sin(yaw);
    return { x: ox + c * lx - s * ly, y: oy + s * lx + c * ly };
  }
  function worldToGrid(map, config, point) {
    validConfig(config);
    if (!Number.isFinite(point.x) || !Number.isFinite(point.y)) throw Error('座標を数値で入力してください');
    const [ox, oy, yaw] = config.origin, dx = point.x - ox, dy = point.y - oy;
    const lx = Math.cos(yaw) * dx + Math.sin(yaw) * dy, ly = -Math.sin(yaw) * dx + Math.cos(yaw) * dy;
    const cell = { x: Math.floor(lx / config.resolution), y: map.height - 1 - Math.floor(ly / config.resolution) };
    if (lx < 0 || ly < 0 || lx >= map.width * config.resolution || ly >= map.height * config.resolution) throw Error('地図の範囲外です');
    return cell;
  }
  function findPath(map, mask, start, goal) {
    const w = map.width, h = map.height, n = w * h;
    const inside = p => p && Number.isInteger(p.x) && Number.isInteger(p.y) && p.x >= 0 && p.y >= 0 && p.x < w && p.y < h;
    if (!inside(start) || !inside(goal)) throw Error('スタートとゴールを地図内に設定してください');
    const si = start.y * w + start.x, gi = goal.y * w + goal.x;
    if (!mask[si]) throw Error('スタートが走行可能領域にありません。障害物・未知領域から離してください');
    if (!mask[gi]) throw Error('ゴールが走行可能領域にありません。障害物・未知領域から離してください');
    const costs = new Float64Array(n).fill(Infinity), parents = new Int32Array(n).fill(-1), closed = new Uint8Array(n);
    const heap = new Heap(); costs[si] = 0;
    const heuristic = (x, y) => { const dx = Math.abs(x - goal.x), dy = Math.abs(y - goal.y); return Math.max(dx, dy) + (Math.SQRT2 - 1) * Math.min(dx, dy); };
    heap.push({ i: si, f: heuristic(start.x, start.y), g: 0 });
    while (heap.a.length) {
      const current = heap.pop(), i = current.i;
      if (closed[i] || current.g !== costs[i]) continue;
      if (i === gi) {
        const path = [];
        for (let k = gi; k !== -1; k = parents[k]) path.push({ x: k % w, y: Math.floor(k / w) });
        return path.reverse();
      }
      closed[i] = 1;
      const x = i % w, y = Math.floor(i / w);
      for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
        if ((!dx && !dy) || x + dx < 0 || x + dx >= w || y + dy < 0 || y + dy >= h) continue;
        const ni = (y + dy) * w + x + dx;
        if (!mask[ni] || closed[ni]) continue;
        if (dx && dy && (!mask[y * w + x + dx] || !mask[(y + dy) * w + x])) continue;
        const candidate = costs[i] + (dx && dy ? Math.SQRT2 : 1);
        if (candidate < costs[ni]) { costs[ni] = candidate; parents[ni] = i; heap.push({ i: ni, g: candidate, f: candidate + heuristic(x + dx, y + dy) }); }
      }
    }
    throw Error('条件を満たす経路が見つかりません。地点の接続や機体半径を確認してください');
  }
  function worldPath(map, config, path, goalYaw = 0) {
    const points = path.map(cell => gridToWorld(map, config, cell));
    return points.map((p, i) => ({ ...p, yaw: i + 1 < points.length ? Math.atan2(points[i + 1].y - p.y, points[i + 1].x - p.x) : goalYaw }));
  }
  function pathLength(points) {
    let value = 0;
    for (let i = 1; i < points.length; i++) value += Math.hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y);
    return value;
  }
  const api = { classify, clearanceField, maskFor, gridToWorld, worldToGrid, findPath, worldPath, pathLength };
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  root.Go2Planner = api;
})(typeof globalThis !== 'undefined' ? globalThis : window);

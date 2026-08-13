// Shared viewer core for the IoT lab.
//
// Both the live (Web Serial) and replay (file) viewers use this, deliberately:
// if the two rendered differently you could never validate new code against old
// data. Everything here is dependency-free and runs from a static host.

'use strict';

// ---------------------------------------------------------------- data store

/** Holds parsed records grouped by "device.field" series. */
export class Store {
  constructor(limit = 20000) {
    this.limit = limit;      // hard cap so a long live run cannot exhaust memory
    this.series = new Map(); // key -> {points: [{t, v}], dev, field}
    this.count = 0;
    this.bad = 0;            // lines we could not parse -- surfaced, never hidden
    this.firstT = null;
    this.lastT = null;
  }

  /** Parse one JSON Lines record. Returns true if it produced any numeric series. */
  addLine(line) {
    line = line.trim();
    if (!line) return false;
    let obj;
    try {
      obj = JSON.parse(line);
    } catch {
      this.bad++;
      return false;
    }
    if (obj === null || typeof obj !== 'object' || Array.isArray(obj)) {
      this.bad++;
      return false;
    }

    // `t` is optional: a device with no clock leaves it out and the receiver
    // stamps arrival time. That difference matters, so we do not hide it --
    // see the RTC unit on where timestamps actually come from.
    const t = typeof obj.t === 'number' ? obj.t : Date.now() / 1000;
    const dev = typeof obj.dev === 'string' ? obj.dev : 'unknown';

    let added = false;
    for (const [field, value] of Object.entries(obj)) {
      if (field === 't' || field === 'dev') continue;
      if (typeof value !== 'number' || !Number.isFinite(value)) continue;
      const key = `${dev}.${field}`;
      let s = this.series.get(key);
      if (!s) {
        s = { points: [], dev, field };
        this.series.set(key, s);
      }
      s.points.push({ t, v: value });
      if (s.points.length > this.limit) s.points.shift();
      added = true;
    }

    if (added) {
      this.count++;
      if (this.firstT === null || t < this.firstT) this.firstT = t;
      if (this.lastT === null || t > this.lastT) this.lastT = t;
    } else {
      this.bad++;
    }
    return added;
  }

  keys() {
    return [...this.series.keys()].sort();
  }

  latest(key) {
    const s = this.series.get(key);
    if (!s || !s.points.length) return null;
    return s.points[s.points.length - 1];
  }

  clear() {
    this.series.clear();
    this.count = 0;
    this.bad = 0;
    this.firstT = null;
    this.lastT = null;
  }
}

// ------------------------------------------------------------------- palette

// Chosen to stay distinguishable on both light and dark backgrounds.
const COLORS = [
  '#2f7ed8', '#e0703a', '#3f9b52', '#b8478e',
  '#8a6fd0', '#c49a1e', '#3aa8a8', '#c4504b',
];

export function colorFor(index) {
  return COLORS[index % COLORS.length];
}

// --------------------------------------------------------------------- chart

/**
 * Minimal time-series chart on a canvas. No library, no build step.
 * Autoscales Y across the selected series so unrelated units stay comparable
 * in shape even when their magnitudes differ.
 */
export class Chart {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.pad = { l: 56, r: 14, t: 12, b: 26 };
    this.window = 0; // seconds; 0 = show everything
  }

  /** Read the CSS custom properties so the chart follows the page theme. */
  theme() {
    const cs = getComputedStyle(document.documentElement);
    return {
      fg: cs.getPropertyValue('--fg').trim() || '#222',
      muted: cs.getPropertyValue('--muted').trim() || '#888',
      grid: cs.getPropertyValue('--grid').trim() || '#ddd',
    };
  }

  resize() {
    const dpr = window.devicePixelRatio || 1;
    const rect = this.canvas.getBoundingClientRect();
    this.canvas.width = Math.max(1, Math.round(rect.width * dpr));
    this.canvas.height = Math.max(1, Math.round(rect.height * dpr));
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    this.w = rect.width;
    this.h = rect.height;
  }

  draw(store, selectedKeys) {
    this.resize();
    const { ctx, pad, w, h } = this;
    const th = this.theme();
    ctx.clearRect(0, 0, w, h);

    const plotW = w - pad.l - pad.r;
    const plotH = h - pad.t - pad.b;
    if (plotW <= 0 || plotH <= 0) return;

    // Collect the visible points for every selected series.
    const sets = [];
    let tMin = Infinity, tMax = -Infinity, vMin = Infinity, vMax = -Infinity;
    selectedKeys.forEach((key, i) => {
      const s = store.series.get(key);
      if (!s || !s.points.length) return;
      let pts = s.points;
      if (this.window > 0) {
        const cutoff = s.points[s.points.length - 1].t - this.window;
        pts = pts.filter(p => p.t >= cutoff);
      }
      if (!pts.length) return;
      for (const p of pts) {
        if (p.t < tMin) tMin = p.t;
        if (p.t > tMax) tMax = p.t;
        if (p.v < vMin) vMin = p.v;
        if (p.v > vMax) vMax = p.v;
      }
      sets.push({ key, pts, color: colorFor(i) });
    });

    if (!sets.length) {
      ctx.fillStyle = th.muted;
      ctx.font = '13px system-ui, sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText('沒有資料 — 載入 .jsonl 檔或連接裝置', w / 2, h / 2);
      return;
    }

    // Degenerate ranges would divide by zero; pad them into something drawable.
    if (tMax - tMin < 1e-9) { tMin -= 0.5; tMax += 0.5; }
    if (vMax - vMin < 1e-9) { vMin -= 1; vMax += 1; }
    const margin = (vMax - vMin) * 0.08;
    vMin -= margin; vMax += margin;

    const X = t => pad.l + ((t - tMin) / (tMax - tMin)) * plotW;
    const Y = v => pad.t + plotH - ((v - vMin) / (vMax - vMin)) * plotH;

    // Grid and Y labels.
    ctx.strokeStyle = th.grid;
    ctx.fillStyle = th.muted;
    ctx.lineWidth = 1;
    ctx.font = '11px system-ui, sans-serif';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (let i = 0; i <= 4; i++) {
      const v = vMin + ((vMax - vMin) * i) / 4;
      const y = Math.round(Y(v)) + 0.5;
      ctx.beginPath();
      ctx.moveTo(pad.l, y);
      ctx.lineTo(w - pad.r, y);
      ctx.stroke();
      ctx.fillText(formatNum(v), pad.l - 8, y);
    }

    // X labels: elapsed seconds, which is what matters when comparing runs.
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    for (let i = 0; i <= 4; i++) {
      const t = tMin + ((tMax - tMin) * i) / 4;
      ctx.fillText(`${(t - tMin).toFixed(1)}s`, X(t), pad.t + plotH + 6);
    }

    // Series.
    ctx.lineWidth = 1.6;
    ctx.lineJoin = 'round';
    for (const set of sets) {
      ctx.strokeStyle = set.color;
      ctx.beginPath();
      set.pts.forEach((p, i) => {
        const x = X(p.t), y = Y(p.v);
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      });
      ctx.stroke();
    }
  }
}

function formatNum(v) {
  const a = Math.abs(v);
  if (a >= 1000) return v.toFixed(0);
  if (a >= 10) return v.toFixed(1);
  return v.toFixed(2);
}

// ------------------------------------------------------------------ line I/O

/**
 * Splits an incoming byte stream into complete lines.
 * A serial read can end mid-line, so the tail is carried to the next chunk --
 * forgetting this produces "randomly corrupted" records that look like a
 * hardware fault but are purely a framing bug.
 */
export class LineSplitter {
  constructor() {
    this.buf = '';
  }

  push(text) {
    this.buf += text;
    const lines = this.buf.split(/\r?\n/);
    this.buf = lines.pop(); // incomplete tail stays buffered
    return lines;
  }
}

// --------------------------------------------------------------- serial port

/** Thin wrapper over Web Serial. Returns null-ish state when unsupported. */
export const serialSupported = () =>
  typeof navigator !== 'undefined' && 'serial' in navigator;

export async function openPort(baudRate) {
  const port = await navigator.serial.requestPort();
  await port.open({ baudRate });
  return port;
}

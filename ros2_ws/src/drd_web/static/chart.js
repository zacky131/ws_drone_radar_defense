// Small time-series chart on a canvas, log y axis (radar r95 ~50 m next to a ~2 m fix).
export class TimeChart {
  constructor(canvas, series, { window = 180, ymin = 0.1, ymax = 300 } = {}) {
    this.canvas = canvas;
    this.series = series;   // [{key, color, dots?}]
    this.window = window;
    this.ymin = ymin;
    this.ymax = ymax;
    this.data = [];          // [t, {key: value}]
    new ResizeObserver(() => this.draw()).observe(canvas);
  }

  clear() { this.data = []; this.draw(); }

  push(t, values) {
    const last = this.data[this.data.length - 1];
    if (last && t < last[0]) this.data = [];   // sim restarted
    if (last && t - last[0] < 0.5) return;
    this.data.push([t, values]);
    while (this.data.length && this.data[0][0] < t - this.window) this.data.shift();
    this.draw();
  }

  draw() {
    const c = this.canvas;
    const dpr = window.devicePixelRatio || 1;
    const w = c.clientWidth, h = c.clientHeight;
    if (!w) return;
    c.width = w * dpr;
    c.height = h * dpr;
    const g = c.getContext('2d');
    g.scale(dpr, dpr);
    g.clearRect(0, 0, w, h);
    const css = getComputedStyle(document.documentElement);
    const L = 34, R = 6, T = 6, B = 18;
    const lo = Math.log10(this.ymin), hi = Math.log10(this.ymax);
    const y = (v) => T + (h - T - B) * (1 - (Math.log10(Math.min(Math.max(v, this.ymin), this.ymax)) - lo) / (hi - lo));
    const tEnd = this.data.length ? this.data[this.data.length - 1][0] : 0;
    const x = (t) => L + (w - L - R) * (1 - (tEnd - t) / this.window);

    g.font = '11px system-ui, sans-serif';
    g.fillStyle = css.getPropertyValue('--muted');
    g.strokeStyle = css.getPropertyValue('--line');
    g.lineWidth = 1;
    for (let e = Math.ceil(lo); e <= hi; e++) {
      const v = 10 ** e;
      g.beginPath();
      g.moveTo(L, y(v));
      g.lineTo(w - R, y(v));
      g.stroke();
      g.fillText(v >= 1 ? `${v} m` : `${v}`, 2, y(v) + 4);
    }
    for (let s = 0; s <= this.window; s += 30) {
      g.fillText(s === 0 ? 'now' : `-${s}s`, x(tEnd - s) - (s === 0 ? 20 : 12), h - 4);
    }
    for (const s of this.series) {
      g.strokeStyle = g.fillStyle = css.getPropertyValue(s.color) || s.color;
      g.lineWidth = 1.8;
      if (s.dots) {
        for (const [t, v] of this.data) {
          if (v[s.key] == null) continue;
          g.beginPath();
          g.arc(x(t), y(v[s.key]), 1.6, 0, 2 * Math.PI);
          g.fill();
        }
        continue;
      }
      g.beginPath();
      let pen = false;
      for (const [t, v] of this.data) {
        if (v[s.key] == null) { pen = false; continue; }
        if (pen) g.lineTo(x(t), y(v[s.key])); else g.moveTo(x(t), y(v[s.key]));
        pen = true;
      }
      g.stroke();
    }
  }
}

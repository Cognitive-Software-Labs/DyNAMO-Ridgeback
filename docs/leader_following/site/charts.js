{
// Per-run dot charts: one dot per run, one median line per situation and simulator.
// Data: data/runs.js (tools/leader_follow_site_data).
// Usage: <figure class="runchart" data-group="campaign" data-metric="distance_error_median_m"></figure>
const RAW = window.LF_RUNS;
const RUNS = RAW ? RAW.rows.map(r => Object.fromEntries(RAW.cols.map((c, i) => [c, r[i]]))) : [];
// Names match lines.js and results.js, so a situation or a test set reads the same everywhere.
const CASES = [['leader_alone', 'Leader alone'], ['crossing', 'Someone in between'], ['lookalike_parallel', 'Double beside'],
  ['lookalike_crossing', 'Double crosses'], ['leader_stop', 'Leader stops'], ['crowd-2', 'Crowd of 2'], ['crowd-4', 'Crowd of 4'], ['crowd-8', 'Crowd of 8']];
const SIMS = [['isaac', 'Isaac Sim', '--isaac'], ['gz', 'Gazebo', '--gazebo']];
const GROUPS = {
  all: ['All 291 runs', 'Every scored run from all three test sets'],
  campaign: ['160-run test', '10 Dec · every situation 10 times in each simulator · the leader walks 4–9 m'],
  hold: ['Repeat test', '11 Dec · the crossing and crowd situations 10 more times in each simulator'],
  routes: ['Office loop', 'From 13 Dec · the leader walks a 35 m loop through the office · includes the latest runs']};
const METRICS = {
  distance_error_median_m: {label: 'Gap error', unit: 'm', def: 'How far the robot–leader distance was from the 1.2 m target: the median over each run. Lower is better.', refs: []},
  final_distance_m: {label: 'Final distance', unit: 'm', def: 'Distance from robot to leader when the run ended. A run passes only within 3 m.', refs: [[1.2, '1.2 m target'], [3, '3 m pass limit']]},
  leader_distance_min_m: {label: 'Closest to the leader', unit: 'm', def: 'The closest the robot came to the leader in each run (centre to centre).', refs: [[.95, '0.95 m stop distance']]},
  bystander_clearance_min_m: {label: 'Closest other person', unit: 'm', def: 'The closest any other person came to the robot in each run. Scripted walkers do not avoid the robot.', refs: [[.5, '0.5 m']]},
  correct_lock_fraction: {label: 'Time on the leader', unit: '%', scale: 100, def: 'Share of each run the lock was on the true leader. The rest is mostly time while the lock was uncertain; time on a wrong person was 0 in every run.', refs: []},
  recovery_max_s: {label: 'Longest recovery', unit: 's', def: 'The longest time from losing the leader to locking on them again, in runs that lost them at least once.', refs: []}};
const esc = s => String(s).replace(/[&<>"']/g, c => ({'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'}[c]));
const median = a => { const s = [...a].sort((x, y) => x - y), m = s.length >> 1; return s.length % 2 ? s[m] : (s[m - 1] + s[m]) / 2; };

function nice(lo, hi) {
  const span = hi - lo || 1, step0 = span / 5, mag = 10 ** Math.floor(Math.log10(step0));
  const step = [1, 2, 2.5, 5, 10].map(x => x * mag).find(x => x >= step0);
  const a = Math.floor(lo / step) * step, b = Math.ceil(hi / step) * step, ticks = [];
  for (let v = a; v <= b + step / 2; v += step) ticks.push(+v.toFixed(6));
  return {a, b, ticks, step};
}

function build(fig) {
  const groups = (fig.dataset.groups || 'all,campaign,hold,routes').split(',');
  const metrics = (fig.dataset.metrics || Object.keys(METRICS).join(',')).split(',');
  let group = fig.dataset.group || groups[0], metric = fig.dataset.metric || metrics[0], sims = 'both';
  fig.innerHTML = `<div class="rc-ctl">
    <fieldset><legend>Measure</legend>${metrics.map(m => `<button data-m="${m}">${METRICS[m].label}</button>`).join('')}</fieldset>
    ${groups.length > 1 ? `<fieldset><legend>Runs</legend>${groups.map(g => `<button data-g="${g}">${GROUPS[g][0]}</button>`).join('')}</fieldset>` : ''}
    <fieldset><legend>Simulator</legend><button data-s="both">Both</button><button data-s="isaac">Isaac Sim</button><button data-s="gz">Gazebo</button></fieldset></div>
    <p class="rc-def"></p><div class="rc-plot"><svg role="img"></svg><div class="rc-tip"></div></div>
    <div class="rc-legend"></div><figcaption></figcaption><details class="rc-table"><summary>Show the numbers as a table</summary><div class="scroll"></div></details>`;
  const svg = fig.querySelector('svg'), tip = fig.querySelector('.rc-tip'), plot = fig.querySelector('.rc-plot');

  fig.querySelector('.rc-ctl').addEventListener('click', e => {
    const b = e.target.closest('button'); if (!b) return;
    if (b.dataset.m) metric = b.dataset.m; if (b.dataset.g) group = b.dataset.g; if (b.dataset.s) sims = b.dataset.s;
    render();
  });

  function render() {
    fig.querySelectorAll('.rc-ctl button').forEach(b => b.setAttribute('aria-pressed',
      b.dataset.m === metric || b.dataset.g === group || b.dataset.s === sims));
    const M = METRICS[metric], sc = M.scale || 1;
    const rows = RUNS.filter(r => (group === 'all' || r.group === group) && (sims === 'both' || r.backend === sims) && r[metric] != null);
    const lanes = [];
    for (const [c, cl] of CASES) for (const [s, sl, col] of SIMS) {
      const rs = rows.filter(r => r.case === c && r.backend === s);
      if (rs.length) lanes.push({c, cl, s, sl, col, rs, vals: rs.map(r => r[metric] * sc)});
    }
    const W = plot.getBoundingClientRect().width || 700, narrow = W < 560;
    const left = narrow ? 8 : 214, right = narrow ? 8 : 132, laneH = 24, caseGap = narrow ? 14 : 12, top = M.refs.length ? (M.refs.length > 1 ? 40 : 26) : 8;
    const RAD = narrow ? 3.2 : 3.6, STEP = 2 * RAD + 1, CAP = narrow ? 20 : 24;

    // Axis: zoom to where the runs are. A few runs far beyond all the others (the failures) would squeeze
    // everyone else into a sliver, so they sit in a separate strip at the right edge, with their value written.
    const vals = lanes.flatMap(l => l.vals).sort((p, q) => p - q), refs = M.refs.map(r => r[0] * sc);
    // The scale starts near the lowest run, not at 0: what matters is how runs differ from each other.
    // "Far off" uses the usual outer fence: more than three times the middle half's width above it.
    const qt = f => vals[Math.min(vals.length - 1, Math.floor(f * (vals.length - 1)))];
    const fence = qt(0.75) + 3 * Math.max(qt(0.75) - qt(0.25), 0.05 * Math.abs(qt(0.5)) || 0.01);
    const far = v => v > fence;
    const nFar = vals.filter(far).length;
    // A limit far beyond every run (the 3 m pass limit, when all runs ended under 2 m) would stretch the scale
    // too; it is drawn at the scale's right edge instead, marked as off the scale.
    const axis = st => {
      const inner = vals.filter(v => !st || !far(v)), top_ = inner[inner.length - 1];
      const lo2 = Math.min(vals[0], ...refs.filter(v => v <= top_));
      const onScale = v => v <= top_ + 0.35 * (top_ - lo2);
      const hiIn = Math.max(top_, ...refs.filter(onScale)), pad = (hiIn - lo2) * 0.04 || 0.1;
      return {onScale, ...nice(lo2 >= 0 ? Math.max(0, lo2 - pad) : lo2 - pad, M.unit === '%' ? Math.min(100, hiIn + pad) : hiIn + pad)};
    };
    // The strip is only worth it for a few runs well past the end of the zoomed scale.
    let strip = nFar > 0 && nFar <= Math.max(3, vals.length * 0.03), ax = axis(strip);
    if (strip && Math.min(...vals.filter(far)) < ax.b + 0.25 * (ax.b - ax.a)) { strip = false; ax = axis(false); }
    const {a, b, ticks, onScale} = ax;
    const SZ = strip ? (narrow ? 58 : 76) : 0, x1 = W - right - (strip ? SZ + 16 : 0);
    const X = v => left + (v - a) / (b - a || 1) * (x1 - left);
    const P = v => strip && far(v) ? W - right - SZ + 14 : X(v);

    // Each dot takes the free spot nearest its row's centre line, so runs with the same result pile up
    // instead of hiding each other. A row grows to at most CAP above and below; past that, the dot goes
    // where it overlaps least.
    for (const l of lanes) {
      const order = l.vals.map((v, q) => [P(v), q]).sort((p, q) => p[0] - q[0]), placed = [];
      l.dy = [];
      for (const [px, q] of order) {
        // Dots in the far-off strip carry a value label, so they keep a full line apart.
        const need = strip && far(l.vals[q]) ? 15 * 15 : STEP * STEP;
        let best = 0, bestGap = -1;
        for (let k = 0; ; k++) {
          const dy = (k % 2 ? 1 : -1) * Math.ceil(k / 2) * 1.2;
          if (Math.abs(dy) > CAP) break;
          const gap = Math.min(Infinity, ...placed.map(([qx, qy]) => (qx - px) ** 2 + (qy - dy) ** 2));
          if (gap >= need) { best = dy; bestGap = gap; break; }
          if (gap > bestGap) { best = dy; bestGap = gap; }
        }
        placed.push([px, best]); l.dy[q] = best;
      }
      const spread = Math.max(0, ...l.dy.map(Math.abs));
      l.h = 2 * Math.max(spread + RAD + 17, laneH / 2); l.spread = spread;   // room for the median bar and its pointer
    }
    let y = top; const ys = [];
    let prev = null;
    for (const l of lanes) {
      // On a phone the situation's name and each row's numbers get lines of their own above the dots.
      if (l.c !== prev) { y += (prev === null ? 0 : caseGap) + (narrow ? 18 : 0); prev = l.c; } else y += 4;
      if (narrow) y += 14;
      ys.push(y + l.h / 2); y += l.h;
    }
    const H = y + 40;
    let out = `<g font-size="12" class="m">`;
    for (const t of ticks) out += `<line x1="${X(t)}" x2="${X(t)}" y1="${top - 4}" y2="${H - 30}" stroke="var(--line)"/><text x="${X(t)}" y="${H - 14}" text-anchor="middle">${t}${t === ticks[ticks.length - 1] ? ' ' + M.unit : ''}</text>`;
    if (strip) {
      const sx = W - right - SZ;
      out += `<rect x="${sx}" y="${top - 4}" width="${SZ}" height="${H - 26 - top}" rx="6" fill="var(--panel2)" stroke="var(--line)"/>` +
        `<path d="M${x1 + 4} ${H - 34}l4 -8M${x1 + 9} ${H - 34}l4 -8" stroke="var(--mute)" stroke-width="1.5"/>` +
        `<text x="${sx + SZ / 2}" y="${H - 14}" text-anchor="middle">far off</text>`;
    }
    out += '</g>';
    // Reference labels sit above the plot; with two, the first reads leftwards so they never overlap.
    // On a phone there is no room to the left, so the two labels stack instead.
    M.refs.forEach(([v, lab], i) => {
      const off = !onScale(v * sc), rx = off ? (strip ? x1 + 8 : x1) : X(v * sc);
      // Two labels take a line each: on a phone the first one goes higher, on a wide screen the second one does.
      const two = M.refs.length > 1, end = (two && i === 0 && !narrow) || off;
      const ty = two && (narrow ? i === 0 : i === 1) ? top - 24 : top - 10;
      out += `<line x1="${rx}" x2="${rx}" y1="${ty + 4}" y2="${H - 30}" stroke="var(--red)" stroke-dasharray="4 4" stroke-width="1.5"/><text x="${rx + (end ? -4 : 4)}" y="${ty}" text-anchor="${end ? 'end' : 'start'}" font-size="12" fill="var(--red)">${esc(lab)}${off ? ' (off the scale) →' : ''}</text>`;
    });
    prev = null;
    lanes.forEach((l, i) => {
      const cy = ys[i];
      if (l.c !== prev) {
        prev = l.c;
        out += narrow ? `<text x="${left}" y="${cy - l.h / 2 - 20}" font-weight="600" font-size="13.5" stroke="var(--panel)" stroke-width="4" paint-order="stroke">${esc(l.cl)}</text>`
          : `<text x="8" y="${cy + 4.5}" font-weight="600" font-size="13.5">${esc(l.cl)}</text>`;
      }
      const both = lanes.filter(o => o.c === l.c).length > 1;
      if (!narrow && both) out += `<text x="${left - 10}" y="${cy + 4}" text-anchor="end" font-size="12" class="m">${l.sl}</text>`;
      out += `<line x1="${left}" x2="${x1}" y1="${cy}" y2="${cy}" stroke="var(--line)"/>`;
      const md = median(l.vals), mh = l.spread + RAD + 1;
      // The median bar sits behind the dots, so no dot is hidden, and sticks out above and below the pile
      // with a pointer on top, so it is easy to find even inside a tall pile.
      if (!(strip && far(md))) {
        const mx = X(md), y0 = cy - mh - 5, y1 = cy + mh + 5;
        out += `<g pointer-events="none" class="rc-med"><rect x="${mx - 8}" y="${y0 - 2}" width="16" height="${y1 - y0 + 4}" rx="8" fill="var(--ink)" opacity=".13"/>` +
          `<line x1="${mx}" x2="${mx}" y1="${y0}" y2="${y1}" stroke="var(--ink)" stroke-width="4" stroke-linecap="round"/>` +
          `<path d="M${mx - 6.5} ${y0 - 9}h13l-6.5 7.5z" fill="var(--ink)"/></g>`;
      }
      l.rs.forEach((r, q) => {
        const v = l.vals[q], cx = P(v), jy = cy + l.dy[q], noisy = r.noise === 'realistic', d = RAD + 1;
        const fill = r.success ? `var(${l.col})` : 'var(--panel)', stroke = r.success ? 'var(--panel)' : 'var(--red)';
        const shape = noisy ? `<path d="M${cx} ${jy - d}L${cx + d} ${jy}L${cx} ${jy + d}L${cx - d} ${jy}Z" fill="${fill}" stroke="${stroke}" stroke-width="${r.success ? 1.2 : 2.5}"/>`
          : `<circle cx="${cx}" cy="${jy}" r="${RAD}" fill="${fill}" stroke="${stroke}" stroke-width="${r.success ? 1.2 : 2.5}"/>`;
        const fail = r.success ? '' : `<path d="M${cx - 3} ${jy - 3}L${cx + 3} ${jy + 3}M${cx + 3} ${jy - 3}L${cx - 3} ${jy + 3}" stroke="var(--red)" stroke-width="1.8"/>`;
        const val = strip && far(v) ? `<text x="${cx + RAD + 4}" y="${jy + 4}" font-size="11.5" fill="var(--red)">${fmt(v, M).replace(' ', ' ')}</text>` : '';
        out += `<g class="rc-dot" tabindex="0" data-i="${RUNS.indexOf(r)}">${shape}${fail}${val}</g>`;
      });
      const lab = `${narrow && both ? l.sl + ' · ' : ''}median ${fmt(md, M)} · ${l.vals.length} run${l.vals.length > 1 ? 's' : ''}`;
      out += narrow ? `<text x="${left}" y="${cy - l.h / 2 - 3}" font-size="11.5" class="m" stroke="var(--panel)" stroke-width="4" paint-order="stroke">${lab}</text>`
        : `<text x="${W - right + 10}" y="${cy + 4}" font-size="12"><tspan class="m">median </tspan><tspan font-weight="700">${fmt(md, M)}</tspan><tspan class="m" font-size="11"> · ${l.vals.length} run${l.vals.length > 1 ? 's' : ''}</tspan></text>`;
    });
    svg.setAttribute('viewBox', `0 0 ${W} ${H}`); svg.setAttribute('height', H);
    svg.setAttribute('aria-label', `${M.label} for every run in ${GROUPS[group][0]}, one dot per run with a median line per situation and simulator`);
    svg.innerHTML = lanes.length ? out : `<text x="10" y="24">No runs with this measure in this set.</text>`;
    fig.querySelector('.rc-def').textContent = M.def;
    const hasNoisy = rows.some(r => r.noise === 'realistic'), hasFail = rows.some(r => !r.success);
    fig.querySelector('.rc-legend').innerHTML = SIMS.filter(([s]) => lanes.some(l => l.s === s)).map(([, sl, col]) =>
      `<span><svg width="12" height="12"><circle cx="6" cy="6" r="5" fill="var(${col})"/></svg>${sl} run</span>`).join('') +
      (hasNoisy ? `<span><svg width="14" height="14"><path d="M7 1L13 7L7 13L1 7Z" fill="var(--mute)"/></svg>noisy sensors</span>` : '') +
      (hasFail ? `<span><svg width="14" height="14"><circle cx="7" cy="7" r="5" fill="none" stroke="var(--red)" stroke-width="2.5"/><path d="M4 4L10 10M10 4L4 10" stroke="var(--red)" stroke-width="1.8"/></svg>failed run</span>` : '') +
      `<span><svg width="16" height="22"><rect x="1" y="4" width="14" height="17" rx="7" fill="var(--ink)" opacity=".13"/><line x1="8" x2="8" y1="6" y2="19" stroke="var(--ink)" stroke-width="3.5" stroke-linecap="round"/><path d="M3 0h10l-5 5z" fill="var(--ink)"/></svg>median (the middle run)</span>`;
    const n = rows.length, failed = rows.filter(r => !r.success).length;
    fig.querySelector('figcaption').innerHTML = `<b>${esc(GROUPS[group][0])}.</b> ${esc(GROUPS[group][1])}. ${n} runs shown${failed ? `, ${failed} failed` : ', all passed'}. Each dot is one run; the highlighted bar with a ▼ pointer is the median of that row. Hover or focus a dot for the run.`;
    fig.querySelector('.rc-table .scroll').innerHTML = `<table><thead><tr><th>Situation</th><th>Simulator</th><th>Runs</th><th>Median</th><th>Lowest</th><th>Highest</th></tr></thead><tbody>` +
      lanes.map(l => `<tr><td>${esc(l.cl)}</td><td>${l.sl}</td><td>${l.vals.length}</td><td>${fmt(median(l.vals), M)}</td><td>${fmt(Math.min(...l.vals), M)}</td><td>${fmt(Math.max(...l.vals), M)}</td></tr>`).join('') + '</tbody></table>';
  }

  function fmt(v, M) { return M.unit === '%' ? v.toFixed(1) + '%' : v.toFixed(2) + ' ' + M.unit; }
  function show(g) {
    const r = RUNS[+g.dataset.i], M = METRICS[metric];
    const cl = (CASES.find(([c]) => c === r.case) || [, r.case])[1];
    tip.innerHTML = `<b>${fmt(r[metric] * (M.scale || 1), M)}</b> · ${r.success ? 'passed' : '<span style="color:var(--red)">failed</span>'}<br>${esc(cl)} · ${esc(GROUPS[r.group][0])}<br>${r.date} · ${r.backend === 'isaac' ? 'Isaac Sim' : 'Gazebo'} · ${r.noise === 'realistic' ? 'noisy' : 'ideal'} sensors<br><span class="m">${esc(r.run)}</span>`;
    tip.style.display = 'block';
    const pb = plot.getBoundingClientRect(), gb = g.getBoundingClientRect();
    let x = gb.left - pb.left + 12, yy = gb.top - pb.top - tip.offsetHeight - 6;
    if (x + tip.offsetWidth > pb.width) x = pb.width - tip.offsetWidth;
    if (yy < 0) yy = gb.bottom - pb.top + 6;
    tip.style.left = Math.max(0, x) + 'px'; tip.style.top = yy + 'px';
  }
  svg.addEventListener('pointerover', e => { const g = e.target.closest('.rc-dot'); if (g) show(g); });
  svg.addEventListener('pointerout', e => { if (e.target.closest('.rc-dot')) tip.style.display = 'none'; });
  svg.addEventListener('focusin', e => { const g = e.target.closest('.rc-dot'); if (g) show(g); });
  svg.addEventListener('focusout', () => tip.style.display = 'none');
  let wNow = 0;
  new ResizeObserver(() => { const wv = plot.getBoundingClientRect().width; if (Math.abs(wv - wNow) > 2) { wNow = wv; render(); } }).observe(plot);
  render();
}

document.querySelectorAll('figure.runchart').forEach(build);
}

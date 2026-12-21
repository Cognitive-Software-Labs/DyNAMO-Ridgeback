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
const hash = s => [...s].reduce((h, c) => (h * 31 + c.charCodeAt(0)) >>> 0, 7);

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
    const left = narrow ? 8 : 214, right = narrow ? 8 : 132, laneH = 24, caseGap = narrow ? 30 : 12, top = M.refs.length ? (narrow && M.refs.length > 1 ? 40 : 26) : 8;
    let y = top; const ys = [];
    let prev = null;
    // A row with many runs gets more height, so its dots spread out instead of piling up.
    for (const l of lanes) {
      l.h = laneH + Math.min(18, Math.max(0, l.vals.length - 10) * 0.6);
      if (l.c !== prev) { y += prev === null ? (narrow ? 18 : 0) : caseGap; prev = l.c; } else if (!narrow) y += 4;
      ys.push(y + l.h / 2); y += l.h;
    }
    const H = y + 40;
    const all = lanes.flatMap(l => l.vals).concat(M.refs.map(r => r[0] * sc));
    const {a, b, ticks} = nice(Math.min(...all, metric === 'correct_lock_fraction' ? 95 : 0), Math.max(...all));
    const X = v => left + (v - a) / (b - a || 1) * (W - left - right);
    let out = `<g font-size="12" class="m">`;
    for (const t of ticks) out += `<line x1="${X(t)}" x2="${X(t)}" y1="${top - 4}" y2="${H - 30}" stroke="var(--line)"/><text x="${X(t)}" y="${H - 14}" text-anchor="middle">${t}${t === ticks[ticks.length - 1] ? ' ' + M.unit : ''}</text>`;
    out += '</g>';
    // Reference labels sit above the plot; with two, the first reads leftwards so they never overlap.
    // On a phone there is no room to the left, so the two labels stack instead.
    M.refs.forEach(([v, lab], i) => {
      const two = M.refs.length > 1, end = two && i === 0 && !narrow, ty = narrow && two && i === 0 ? top - 24 : top - 10;
      out += `<line x1="${X(v * sc)}" x2="${X(v * sc)}" y1="${ty + 4}" y2="${H - 30}" stroke="var(--red)" stroke-dasharray="4 4" stroke-width="1.5"/><text x="${X(v * sc) + (end ? -4 : 4)}" y="${ty}" text-anchor="${end ? 'end' : 'start'}" font-size="12" fill="var(--red)">${esc(lab)}</text>`;
    });
    prev = null;
    lanes.forEach((l, i) => {
      const cy = ys[i];
      if (l.c !== prev) {
        prev = l.c;
        out += narrow ? `<text x="${left}" y="${cy - l.h / 2 - 5}" font-weight="600" font-size="13.5">${esc(l.cl)}</text>`
          : `<text x="8" y="${cy + 4.5}" font-weight="600" font-size="13.5">${esc(l.cl)}</text>`;
      }
      const both = lanes.filter(o => o.c === l.c).length > 1;
      if (!narrow && both) out += `<text x="${left - 10}" y="${cy + 4}" text-anchor="end" font-size="12" class="m">${l.sl}</text>`;
      out += `<line x1="${left}" x2="${W - right}" y1="${cy}" y2="${cy}" stroke="var(--line)"/>`;
      const md = median(l.vals);
      l.rs.forEach((r, q) => {
        const v = l.vals[q], cx = X(v), jy = cy + ((hash(r.run) % 9) - 4) * (l.h - 11) / 8, noisy = r.noise === 'realistic';
        const fill = r.success ? `var(${l.col})` : 'var(--panel)', stroke = r.success ? 'var(--panel)' : 'var(--red)';
        const shape = noisy ? `<path d="M${cx} ${jy - 6}L${cx + 6} ${jy}L${cx} ${jy + 6}L${cx - 6} ${jy}Z" fill="${fill}" stroke="${stroke}" stroke-width="${r.success ? 1.5 : 2.5}"/>`
          : `<circle cx="${cx}" cy="${jy}" r="5" fill="${fill}" stroke="${stroke}" stroke-width="${r.success ? 1.5 : 2.5}"/>`;
        const fail = r.success ? '' : `<path d="M${cx - 3} ${jy - 3}L${cx + 3} ${jy + 3}M${cx + 3} ${jy - 3}L${cx - 3} ${jy + 3}" stroke="var(--red)" stroke-width="1.8"/>`;
        out += `<g class="rc-dot" tabindex="0" data-i="${RUNS.indexOf(r)}">${shape}${fail}</g>`;
      });
      out += `<line x1="${X(md)}" x2="${X(md)}" y1="${cy - 10}" y2="${cy + 10}" stroke="var(--ink)" stroke-width="3" stroke-linecap="round"/>`;
      const lab = `${narrow && both ? l.sl + ' · ' : ''}median ${fmt(md, M)} · ${l.vals.length} run${l.vals.length > 1 ? 's' : ''}`;
      out += narrow ? `<text x="${W - right}" y="${cy - 8}" text-anchor="end" font-size="11.5" class="m">${lab}</text>`
        : `<text x="${W - right + 10}" y="${cy + 4}" font-size="12" class="m">median ${fmt(md, M)}<tspan class="m" font-size="11"> · ${l.vals.length} run${l.vals.length > 1 ? 's' : ''}</tspan></text>`;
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
      `<span><svg width="6" height="18"><line x1="3" x2="3" y1="2" y2="16" stroke="var(--ink)" stroke-width="3" stroke-linecap="round"/></svg>median</span>`;
    const n = rows.length, failed = rows.filter(r => !r.success).length;
    fig.querySelector('figcaption').innerHTML = `<b>${esc(GROUPS[group][0])}.</b> ${esc(GROUPS[group][1])}. ${n} runs shown${failed ? `, ${failed} failed` : ', all passed'}. Each dot is one run; the dark line is the median of that row. Hover or focus a dot for the run.`;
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

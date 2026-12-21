{
// Small multiples: how every run went second by second, one panel per situation.
// <figure class="linechart" data-group="campaign" data-measure="d"></figure>
// Reads data/runs.js (which run is which) and data/series.js (distances every 0.5 s, simulator truth).
const RAW = window.LF_RUNS, SER = window.LF_SERIES;
const esc = s => String(s).replace(/[&<>"']/g, c => ({'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'}[c]));
const CASES = [['leader_alone', 'Leader alone'], ['crossing', 'Someone in between'], ['lookalike_parallel', 'Double beside'],
  ['lookalike_crossing', 'Double crosses'], ['leader_stop', 'Leader stops'], ['crowd-2', 'Crowd of 2'], ['crowd-4', 'Crowd of 4'], ['crowd-8', 'Crowd of 8']];
const SIMS = [['isaac', 'Isaac Sim', 'var(--isaac)'], ['gz', 'Gazebo', 'var(--gazebo)']];
const GROUPS = [['campaign', '160-run test'], ['hold', 'Repeat test'], ['routes', 'Office loop']];
const MEASURES = {
  d: {label: 'Distance to the leader', short: 'to leader', cap: 8,
      refs: [[1.2, '1.2 m target', 'var(--teal)'], [3, '3 m pass limit', 'var(--red)']],
      def: 'How far the robot was from the leader, every half second. The robot aims for 1.2 m; a run passes if it ends within 3 m.'},
  n: {label: 'Nearest other person', short: 'nearest other', cap: 6,
      refs: [[.5, '0.5 m', 'var(--red)']],
      def: 'How far the closest person other than the leader was from the robot, every half second. Lower means someone came close.'}};
const DEF = {group: 'campaign', sim: 'both', m: 'd'};
const median = a => { const s = a.slice().sort((x, y) => x - y), k = s.length >> 1; return s.length % 2 ? s[k] : (s[k - 1] + s[k]) / 2; };
const nice = top => { const step = top > 6 ? 2 : 1; return {b: Math.ceil(top / step) * step, step}; };

function build(fig) {
  if (!RAW || !SER) { fig.innerHTML = '<p>Data missing: run <code>tools/leader_follow_site_data</code>.</p>'; return; }
  const RUNS = RAW.rows.map(r => Object.fromEntries(RAW.cols.map((c, i) => [c, r[i]]))).filter(r => SER.runs[r.run]);
  const st = {group: fig.dataset.group || DEF.group, sim: DEF.sim, m: fig.dataset.measure || DEF.m};
  const def = {...st};
  const big = new Set();
  fig.innerHTML = `<div class="lc-ctl">
      <fieldset><legend>Measure</legend>${Object.entries(MEASURES).map(([k, M]) => `<button data-k="m" data-v="${k}">${M.label}</button>`).join('')}</fieldset>
      <fieldset><legend>Runs</legend>${GROUPS.map(([k, l]) => `<button data-k="group" data-v="${k}">${l}</button>`).join('')}</fieldset>
      <fieldset><legend>Simulator</legend><button data-k="sim" data-v="both">Both</button>${SIMS.map(([k, l]) => `<button data-k="sim" data-v="${k}">${l}</button>`).join('')}</fieldset>
      <span class="lc-changed" hidden>● changed from the default view</span></div>
    <div class="lc-main"><div class="lc-grid"></div>
      <div class="lc-side" role="note">
        <h4>How it is drawn</h4>
        <ul>
          <li><svg width="26" height="10" aria-hidden="true"><path d="M1 7 8 3 15 6 25 2" fill="none" stroke="var(--isaac)" stroke-width="1" opacity=".55"/></svg><span>Thin line: one test run (blue Isaac Sim, orange Gazebo)</span></li>
          <li><svg width="26" height="10" aria-hidden="true"><path d="M1 7 8 3 15 6 25 2" fill="none" stroke="var(--isaac)" stroke-width="3"/></svg><span>Thick line: the middle run at each moment (the median)</span></li>
          <li><svg width="26" height="10" aria-hidden="true"><path d="M1 7 8 3 15 6 25 2" fill="none" stroke="var(--red)" stroke-width="1.6"/></svg><span>Red line: a run that failed</span></li>
          <li><svg width="26" height="10" aria-hidden="true"><path d="M1 5h24" stroke="var(--mute)" stroke-width="1.4" stroke-dasharray="4 3"/></svg><span>Dashed: the target or a limit</span></li>
        </ul>
        <h4>In this view</h4><dl class="lc-view"></dl>
        <p class="lc-tipnote">Point at a panel to read the time and the values; the nearest run is picked out. Click a panel's title to enlarge it.</p>
      </div></div>
    <figcaption class="lc-cap"></figcaption>`;
  const grid = fig.querySelector('.lc-grid'), tip = document.createElement('div');
  tip.className = 'rc-tip'; tip.hidden = true; fig.append(tip);

  fig.querySelector('.lc-ctl').addEventListener('click', e => {
    const b = e.target.closest('button[data-k]'); if (!b) return;
    st[b.dataset.k] = b.dataset.v; draw();
  });
  grid.addEventListener('click', e => {
    const h = e.target.closest('button.lc-title'); if (!h) return;
    big.has(h.dataset.c) ? big.delete(h.dataset.c) : big.add(h.dataset.c); draw();
  });

  function draw() {
    fig.querySelectorAll('.lc-ctl button').forEach(b => b.setAttribute('aria-pressed', st[b.dataset.k] === b.dataset.v));
    fig.querySelector('.lc-changed').hidden = st.group === def.group && st.sim === def.sim && st.m === def.m;
    const M = MEASURES[st.m];
    const rows = RUNS.filter(r => r.group === st.group && (st.sim === 'both' || r.backend === st.sim));
    const cases = CASES.filter(([c]) => rows.some(r => r.case === c));
    const dt = SER.dt;
    // One shared scale for every panel, so they can be compared at a glance.
    let tmax = 0, ymax = 0;
    for (const r of rows) {
      const v = SER.runs[r.run][st.m]; tmax = Math.max(tmax, v.length * dt);
      for (const y of v) if (y != null) ymax = Math.max(ymax, Math.min(y, M.cap));
    }
    const n0 = nice(Math.max(ymax, ...M.refs.map(r => r[0])) * 1.04), Y1 = Math.min(n0.b, M.cap), step = n0.step;
    const W = Math.max(220, Math.min(grid.getBoundingClientRect().width || 700, 900));
    const cols = W < 520 ? 1 : W < 760 ? 2 : 4;
    grid.style.setProperty('--cols', cols);
    let fail = 0, ends = [];
    grid.innerHTML = cases.map(([c, cl]) => {
      const rs = rows.filter(r => r.case === c);
      const wide = big.has(c);
      const pw = (wide ? W : (W - (cols - 1) * 12) / cols), ph = wide ? 300 : 170;
      const L = 30, R = 16, T = 8, B = 22;
      const X = t => L + t / tmax * (pw - L - R), Yp = y => T + (1 - Math.min(y, M.cap) / Y1) * (ph - T - B);
      let svg = '';
      for (let y = 0; y <= Y1 + 1e-9; y += step) svg += `<line x1="${L}" x2="${pw - R}" y1="${Yp(y)}" y2="${Yp(y)}" stroke="var(--line)"/><text x="${L - 5}" y="${Yp(y) + 4}" text-anchor="end" class="m" font-size="10.5">${y}</text>`;
      const tstep = tmax > 30 ? 10 : 5;
      for (let t = 0; t <= tmax + 1e-9; t += tstep) svg += `<text x="${X(t)}" y="${ph - 6}" text-anchor="middle" class="m" font-size="10.5">${t}${t + tstep > tmax ? ' s' : ''}</text>`;
      for (const [v, lab, col] of M.refs) if (v <= Y1) svg += `<line x1="${L}" x2="${pw - R}" y1="${Yp(v)}" y2="${Yp(v)}" stroke="${col}" stroke-dasharray="4 3" stroke-width="1.2"/>`;
      const empty = rs.every(r => SER.runs[r.run][st.m].every(y => y == null));
      const path = v => { let d = '', pen = false; v.forEach((y, i) => { if (y == null) { pen = false; return; } d += (pen ? 'L' : 'M') + X((i + 1) * dt).toFixed(1) + ' ' + Yp(y).toFixed(1); pen = true; }); return d; };
      // Passing runs first, failures on top, medians on top of all.
      const order = rs.slice().sort((a, b) => a.success - b.success).reverse();
      for (const r of order) {
        const v = SER.runs[r.run][st.m];
        const col = r.success ? (r.backend === 'gz' ? 'var(--gazebo)' : 'var(--isaac)') : 'var(--red)';
        svg += `<path d="${path(v)}" fill="none" stroke="${col}" stroke-width="${r.success ? 1 : 1.6}" opacity="${r.success ? .38 : .95}" stroke-linejoin="round"/>`;
        if (!r.success) fail++;
        const last = [...v].reverse().find(y => y != null); if (last != null && st.m === 'd') ends.push(last);
      }
      const meds = [];
      for (const [s, , col] of SIMS) {
        const ss = rs.filter(r => r.backend === s); if (ss.length < 2) continue;
        const n = Math.max(...ss.map(r => SER.runs[r.run][st.m].length)), med = [];
        for (let i = 0; i < n; i++) {
          const vals = ss.map(r => SER.runs[r.run][st.m][i]).filter(y => y != null);
          med.push(vals.length >= Math.max(2, ss.length / 2) ? median(vals) : null);
        }
        svg += `<path d="${path(med)}" fill="none" stroke="var(--panel)" stroke-width="5" opacity=".8"/><path d="${path(med)}" fill="none" stroke="${col}" stroke-width="2.6"/>`;
        const lastI = med.map((y, i) => y == null ? -1 : i).reduce((a, b) => Math.max(a, b), -1);
        if (lastI >= 0) meds.push({s, col, y: med[lastI], i: lastI, med});
      }
      svg += `<line class="lc-x" x1="0" x2="0" y1="${T}" y2="${ph - B}" stroke="var(--ink)" stroke-width="1" opacity="0"/><path class="lc-hl" fill="none" stroke="var(--ink)" stroke-width="2" opacity="0"/>`;
      const endTxt = meds.map(m => `<span style="color:${m.col}">${SIMS.find(x => x[0] === m.s)[1]} ends ${m.y.toFixed(1)} m</span>`).join(' · ');
      return `<div class="lc-p${wide ? ' big' : ''}" data-c="${c}" data-pw="${pw}" data-ph="${ph}" data-l="${L}" data-r="${R}" data-t="${T}" data-b="${B}">
        <button class="lc-title" data-c="${c}" aria-expanded="${wide}"><b>${esc(cl)}</b><span>${rs.length} runs${rs.some(r => !r.success) ? ` · <em>${rs.filter(r => !r.success).length} failed</em>` : ''}</span></button>
        ${empty ? `<div class="lc-empty" style="height:${ph}px">Nobody else is in this situation.</div>` :
        `<svg viewBox="0 0 ${pw} ${ph}" width="${pw}" height="${ph}" role="img" aria-label="${esc(cl)}: ${M.label.toLowerCase()} over time for ${rs.length} runs">${svg}</svg>`}
        <div class="lc-end">${empty ? '&nbsp;' : endTxt || '&nbsp;'}</div></div>`;
    }).join('');
    // Hover: a crosshair, the time, each median, and the run nearest the pointer.
    grid.querySelectorAll('.lc-p').forEach(p => {
      const svg = p.querySelector('svg'); if (!svg) return;
      const c = p.dataset.c, rs = rows.filter(r => r.case === c);
      const pw = +p.dataset.pw, ph = +p.dataset.ph, L = +p.dataset.l, R = +p.dataset.r, T = +p.dataset.t, B = +p.dataset.b;
      const X = t => L + t / tmax * (pw - L - R), Yp = y => T + (1 - Math.min(y, M.cap) / Y1) * (ph - T - B);
      const xl = svg.querySelector('.lc-x'), hl = svg.querySelector('.lc-hl');
      const move = e => {
        const bb = svg.getBoundingClientRect(), sx = (e.clientX - bb.left) / bb.width * pw, sy = (e.clientY - bb.top) / bb.height * ph;
        const i = Math.round(((sx - L) / (pw - L - R) * tmax) / dt) - 1;
        if (i < 0) { xl.setAttribute('opacity', 0); hl.setAttribute('opacity', 0); tip.hidden = true; return; }
        let best = null;
        for (const r of rs) { const y = SER.runs[r.run][st.m][i]; if (y == null) continue; const dd = Math.abs(Yp(y) - sy); if (!best || dd < best.dd) best = {r, y, dd}; }
        if (!best) { tip.hidden = true; return; }
        const t = (i + 1) * dt;
        xl.setAttribute('x1', X(t)); xl.setAttribute('x2', X(t)); xl.setAttribute('opacity', .35);
        const v = SER.runs[best.r.run][st.m];
        hl.setAttribute('d', v.map((y, k) => y == null ? '' : `${k && v[k - 1] != null ? 'L' : 'M'}${X((k + 1) * dt).toFixed(1)} ${Yp(y).toFixed(1)}`).join(''));
        hl.setAttribute('opacity', .9);
        const vals = SIMS.map(([s, sl]) => {
          const ys = rs.filter(r => r.backend === s).map(r => SER.runs[r.run][st.m][i]).filter(y => y != null);
          return ys.length >= 2 ? `<div>${sl} median: <b>${median(ys).toFixed(2)} m</b></div>` : '';
        }).join('');
        tip.innerHTML = `<b>${t.toFixed(1)} s</b>${vals}<div class="m">Nearest run: ${esc(best.r.run)} · ${best.y.toFixed(2)} m · ${best.r.success ? 'passed' : 'failed'}</div>`;
        tip.hidden = false;
        const fb = fig.getBoundingClientRect();
        tip.style.left = Math.min(e.clientX - fb.left + 14, fb.width - 270) + 'px';
        tip.style.top = (e.clientY - fb.top + 14) + 'px';
      };
      svg.addEventListener('pointermove', move);
      svg.addEventListener('pointerleave', () => { xl.setAttribute('opacity', 0); hl.setAttribute('opacity', 0); tip.hidden = true; });
    });
    const medEnd = ends.length ? median(ends) : null;
    fig.querySelector('.lc-view').innerHTML =
      `<div><dt>Runs</dt><dd>${rows.length} (${rows.length - fail} passed${fail ? `, ${fail} failed` : ''})</dd></div>` +
      `<div><dt>Situations</dt><dd>${cases.length}, one per panel</dd></div>` +
      `<div><dt>Time</dt><dd>0 to ${tmax.toFixed(0)} s of each run</dd></div>` +
      (medEnd != null ? `<div><dt>Typical end</dt><dd>${medEnd.toFixed(2)} m from the leader</dd></div>` : '') +
      // The false positive rate: runs that spent any time following someone else, among runs with other people.
      (() => {
        const others = rows.filter(r => r.case !== 'leader_alone'), wrong = others.filter(r => r.wrong_follow_s > 0).length;
        return others.length ? `<div><dt>Wrong person</dt><dd><b>${wrong} of ${others.length}</b> runs with others around` +
          (wrong ? '' : `; rate below about 1 in ${Math.floor(others.length / 3)}`) + `</dd></div>` : '';
      })() +
      `<div><dt>Scale</dt><dd>same for every panel${ymax >= M.cap ? `, cut at ${M.cap} m` : ''}</dd></div>`;
    fig.querySelector('.lc-cap').innerHTML = `<b>${M.label}.</b> ${M.def} Positions are the simulator's truth, which the robot never sees.`;
  }
  draw();
  let lastW = 0;
  new ResizeObserver(() => { const w = Math.round(grid.getBoundingClientRect().width); if (Math.abs(w - lastW) > 30) { lastW = w; draw(); } }).observe(grid);
}
document.querySelectorAll('figure.linechart').forEach(build);
}

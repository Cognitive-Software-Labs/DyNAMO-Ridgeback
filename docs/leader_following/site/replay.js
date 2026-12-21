{
// Top-down replays of recorded runs. Data: data/replays.js (tools/leader_follow_site_data).
// Usage: <figure class="replay" data-replay="crossing"></figure>
const DATA = window.LF_REPLAYS;
const STATES = [['Searching', 's-srch', '--blue'], ['Locked', 's-lock', '--green'], ['Uncertain', 's-unc', '--amber'], ['Lost', 's-lost', '--red']];
const STATUS = {
  'following:leader_locked': 'Following the locked leader',
  'holding:within_follow_distance': 'Holding: already within the follow distance',
  'following:coasting_through_lock_gap': 'Coasting through a short lock gap',
  'stopped:leader_not_locked': 'Stopped: leader not locked',
  'starting': 'Starting'};
const REASON = {
  identity_verified: 'Appearance and motion both match',
  identity_held_by_track_continuity: 'Held by track continuity',
  appearance_mismatch_held_by_track_continuity: 'Appearance disagrees; held by track continuity',
  identity_recovered: 'Recovered after a short gap',
  confirming_stable_identity: 'Confirming the leader (needs 3 frames)',
  nobody_in_front: 'Nobody in front to choose',
  target_missing: 'Leader not seen this frame',
  verifying_recovery: 'Checking a recovery candidate',
  'recovery_unconfirmed:ambiguous_or_missing_motion_recovery': 'Recovery not confirmed: motion ambiguous',
  starting: 'Starting'};
const ROBOT = {half: [.48, .4]};          // Ridgeback hull, metres (docs/robot/geometry.md)
const BODY = .25;                          // drawn person radius, metres
const reduce = matchMedia('(prefers-reduced-motion: reduce)').matches;
const esc = s => String(s).replace(/[&<>"']/g, c => ({'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'}[c]));
const f2 = v => v == null ? '–' : v.toFixed(2);

function colours(el) {
  // Resolve each variable through a probe: canvas cannot parse light-dark().
  const probe = document.createElement('span'); probe.style.display = 'none'; el.append(probe);
  const v = n => { probe.style.color = `var(${n})`; return getComputedStyle(probe).color; };
  const out = {ink: v('--ink'), mute: v('--mute'), line: v('--line'), panel: v('--panel'), panel2: v('--panel2'), bg: v('--bg'),
    blue: v('--blue'), amber: v('--amber'), green: v('--green'), red: v('--red'), teal: v('--teal'), violet: v('--violet')};
  probe.remove();
  return out;
}

function build(fig) {
  const run = DATA && DATA.runs.find(r => r.key === fig.dataset.replay);
  if (!run) { fig.innerHTML = '<p>Replay data missing: run <code>tools/leader_follow_site_data</code>.</p>'; return; }
  const F = run.frames, n = F.t.length, people = run.people;
  const lead = people.findIndex(p => p.role === 'leader'), dbl = people.findIndex(p => p.role === 'lookalike');
  // View bounds: everywhere anyone went, plus a margin.
  let x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
  const grow = (x, y) => { if (x == null) return; x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y); };
  F.robot.forEach(r => grow(r[0], r[1]));
  F.truth.forEach(t => { for (let i = 0; i < t.length; i += 2) grow(t[i], t[i + 1]); });
  x0 -= 1.6; x1 += 1.6; y0 -= 1.6; y1 += 1.6;
  if ((y1 - y0) / (x1 - x0) < .42) { const c = (y0 + y1) / 2, h = (x1 - x0) * .21; y0 = c - h; y1 = c + h; }

  const sim = run.backend === 'isaac' ? 'Isaac Sim' : 'Gazebo';
  const m = run.metrics;
  fig.innerHTML = `
  <div class="rp-head"><b>${esc(run.title)}</b><span>${sim} · ${run.noise === 'realistic' ? 'noisy sensors' : 'ideal sensors'} · ${run.duration} s · run <code>${esc(run.folder)}</code></span></div>
  <div class="rp-body">
    <div class="rp-stage"><canvas role="img" aria-label="Top-down replay of ${esc(run.title)}: the robot, the leader and everyone else, seen from above"></canvas>
      <div class="rp-hud" aria-live="off"><span class="rp-t"></span><span class="state rp-state"></span><span class="rp-status"></span></div></div>
    <div class="rp-side">
      <div class="rp-cam"><img alt="" loading="lazy"><span class="rp-camlabel"></span></div>
      <dl class="rp-read">
        <div><dt>Robot to leader</dt><dd class="rp-gap"></dd></div>
        <div><dt>Nearest other person</dt><dd class="rp-near"></dd></div>
        <div><dt>Speed limit</dt><dd class="rp-limit"></dd></div>
        <div><dt>Lock is on</dt><dd class="rp-on"></dd></div>
        <div class="rp-wide"><dt>Why the lock is in this state</dt><dd class="rp-why"></dd></div>
      </dl>
    </div>
  </div>
  <div class="rp-ctl">
    <button class="rp-play" aria-label="Play">▶</button>
    <input class="rp-seek" type="range" min="0" max="${n - 1}" step="1" value="0" aria-label="Time in the run">
    <select class="rp-speed" aria-label="Playback speed"><option value=".5">0.5×</option><option value="1" selected>1×</option><option value="2">2×</option><option value="4">4×</option></select>
  </div>
  <div class="rp-strip">${run.camera.map(c => `<button data-t="${c.t}" aria-label="Jump to ${c.t} s"><img src="${c.src}" alt="Robot camera at ${c.t} s" loading="lazy"><span>${c.t} s</span></button>`).join('')}</div>
  <ul class="rp-key">
    <li><i class="k-dot" style="--k:var(--blue)"></i>Leader</li>
    ${dbl >= 0 ? '<li><i class="k-dot" style="--k:var(--amber)"></i>Double (same clothes)</li>' : ''}
    ${people.length > 1 + (dbl >= 0) ? '<li><i class="k-dot" style="--k:var(--mute)"></i>Other people</li>' : ''}
    <li><i class="k-robot"></i>Robot, camera view</li>
    <li><i class="k-ring"></i>Person the robot tracks</li>
    <li><i class="k-ring k-lock"></i>Locked leader (colour = lock state)</li>
    <li><i class="k-x">×</i>Walker seen by lidar only</li>
    <li><i class="k-pts"></i>Lidar points at a camera frame</li>
  </ul>
  <figcaption>${esc(run.note)} Positions are the simulator's truth; rings are what the robot itself tracked. Result: ${m.success ? 'passed' : '<b>failed</b>'}, ${(m.correct_lock_fraction * 100).toFixed(1)}% of the time on the leader, ${m.wrong_follow_s} s on the wrong person, final distance ${f2(m.final_distance_m)} m.</figcaption>`;

  const cv = fig.querySelector('canvas'), ctx = cv.getContext('2d');
  const $ = s => fig.querySelector(s);
  const seek = $('.rp-seek'), play = $('.rp-play'), speed = $('.rp-speed');
  const cam = $('.rp-cam img'), camLabel = $('.rp-camlabel');
  let C = colours(fig), w = 0, h = 0, k = 1, t = 0, playing = false, last = 0, wait = 0;
  let follow = false, vx = (x0 + x1) / 2, vy = (y0 + y1) / 2;   // view centre; follows the robot on narrow screens

  function size() {
    const box = cv.parentElement.getBoundingClientRect();
    w = box.width;
    follow = w < 640;
    if (follow) { h = Math.round(w * .78); k = w / 11; }          // an 11 m wide window
    else { h = Math.max(180, Math.min(w * (y1 - y0) / (x1 - x0), 520)); k = Math.min(w / (x1 - x0), h / (y1 - y0)); }
    const dpr = devicePixelRatio || 1;
    cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr);
    cv.style.height = h + 'px';
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    draw();
  }
  const X = x => (x - vx) * k + w / 2, Y = y => h / 2 - (y - vy) * k;
  const lerp = (a, b, f) => a == null || b == null ? a : a + (b - a) * f;

  function at(time) {
    const i = Math.min(Math.floor(time / run.dt), n - 1), j = Math.min(i + 1, n - 1), f = Math.min(time / run.dt - i, 1);
    const ra = F.robot[i], rb = F.robot[j];
    const dyaw = Math.atan2(Math.sin(rb[2] - ra[2]), Math.cos(rb[2] - ra[2]));
    const truth = F.truth[i].map((v, q) => lerp(v, F.truth[j][q], f));
    return {i, robot: [lerp(ra[0], rb[0], f), lerp(ra[1], rb[1], f), ra[2] + dyaw * f], truth};
  }

  function rect(cx, cy, sx, sy, yaw) {
    ctx.save(); ctx.translate(X(cx), Y(cy)); ctx.rotate(-yaw);
    ctx.beginPath(); ctx.rect(-sx / 2 * k, -sy / 2 * k, sx * k, sy * k); ctx.restore();
  }

  function draw() {
    if (!w) return;
    const s = at(t), i = s.i;
    if (follow) {   // centre between robot and leader, kept inside the run's bounds
      const lx = lead >= 0 && s.truth[2 * lead] != null ? s.truth[2 * lead] : s.robot[0];
      const ly = lead >= 0 && s.truth[2 * lead + 1] != null ? s.truth[2 * lead + 1] : s.robot[1];
      const hx = w / k / 2, hy = h / k / 2;
      vx = Math.min(Math.max((s.robot[0] + lx) / 2, x0 + hx), x1 - hx);
      vy = Math.min(Math.max((s.robot[1] + ly) / 2, y0 + hy), y1 - hy);
      if (x1 - x0 < 2 * hx) vx = (x0 + x1) / 2;
      if (y1 - y0 < 2 * hy) vy = (y0 + y1) / 2;
    } else { vx = (x0 + x1) / 2; vy = (y0 + y1) / 2; }
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = C.panel2; ctx.fillRect(0, 0, w, h);
    // 1 m grid
    ctx.strokeStyle = C.line; ctx.lineWidth = 1; ctx.globalAlpha = .55; ctx.beginPath();
    const gx0 = vx - w / k / 2, gy0 = vy - h / k / 2;
    for (let gx = Math.ceil(gx0); gx <= gx0 + w / k; gx++) { ctx.moveTo(X(gx), 0); ctx.lineTo(X(gx), h); }
    for (let gy = Math.ceil(gy0); gy <= gy0 + h / k; gy++) { ctx.moveTo(0, Y(gy)); ctx.lineTo(w, Y(gy)); }
    ctx.stroke(); ctx.globalAlpha = 1;
    // office
    ctx.strokeStyle = C.blue; ctx.globalAlpha = .45; ctx.lineWidth = 2;
    for (const [bx, by, sx, sy, yaw] of DATA.office.glass) { rect(bx, by, sx, sy, yaw); ctx.stroke(); }
    ctx.globalAlpha = 1; ctx.fillStyle = C.panel; ctx.strokeStyle = C.mute; ctx.lineWidth = 1;
    for (const [bx, by, sx, sy, yaw] of DATA.office.solid) { rect(bx, by, Math.max(sx, .08), Math.max(sy, .08), yaw); ctx.fill(); ctx.stroke(); }
    // lidar snapshot: shown for 1.5 s after each camera frame
    const shot = run.camera.filter(c => c.t <= t + 1e-6).pop();
    if (shot && t - shot.t < 1.5) {
      ctx.fillStyle = C.red; ctx.globalAlpha = .75;
      for (let q = 0; q < shot.scan.length; q += 2) ctx.fillRect(X(shot.scan[q]) - 1.2, Y(shot.scan[q + 1]) - 1.2, 2.4, 2.4);
      ctx.globalAlpha = 1;
    }
    // trails: last 4 s of robot and leader
    const from = Math.max(0, i - Math.round(4 / run.dt));
    const trail = (pts, col) => { ctx.strokeStyle = col; ctx.lineWidth = 2; ctx.globalAlpha = .45; ctx.setLineDash([4, 4]); ctx.beginPath();
      pts.forEach(([px, py], q) => q ? ctx.lineTo(X(px), Y(py)) : ctx.moveTo(X(px), Y(py))); ctx.stroke(); ctx.setLineDash([]); ctx.globalAlpha = 1; };
    trail(F.robot.slice(from, i + 1).map(r => [r[0], r[1]]).concat([[s.robot[0], s.robot[1]]]), C.ink);
    if (lead >= 0) trail(F.truth.slice(from, i + 1).map(tp => [tp[2 * lead], tp[2 * lead + 1]]).filter(p => p[0] != null), C.blue);
    // robot: hull and camera view
    const [rx, ry, ryaw] = s.robot;
    ctx.save(); ctx.translate(X(rx), Y(ry)); ctx.rotate(-ryaw);
    ctx.fillStyle = C.teal; ctx.globalAlpha = .10; ctx.beginPath(); ctx.moveTo(.27 * k, 0);
    const hf = (run.camera_hfov || 1.5) / 2, reach = 7 * k;
    ctx.lineTo(reach * Math.cos(hf), -reach * Math.sin(hf)); ctx.lineTo(reach * Math.cos(hf), reach * Math.sin(hf)); ctx.closePath(); ctx.fill();
    ctx.globalAlpha = 1; ctx.fillStyle = C.panel; ctx.strokeStyle = C.ink; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.roundRect(-ROBOT.half[0] * k, -ROBOT.half[1] * k, 2 * ROBOT.half[0] * k, 2 * ROBOT.half[1] * k, 3); ctx.fill(); ctx.stroke();
    ctx.fillStyle = C.ink; ctx.beginPath(); ctx.moveTo(.36 * k, 0); ctx.lineTo(.1 * k, -.17 * k); ctx.lineTo(.1 * k, .17 * k); ctx.closePath(); ctx.fill();
    ctx.restore();
    // what the robot tracks
    const L = F.lead[i], tracks = F.tracks[i];
    ctx.lineWidth = 1.5; ctx.strokeStyle = C.ink; ctx.globalAlpha = .55;
    for (let q = 0; q < tracks.length; q += 3) { ctx.beginPath(); ctx.arc(X(tracks[q + 1]), Y(tracks[q + 2]), .42 * k, 0, 7); ctx.stroke(); }
    ctx.globalAlpha = 1;
    const mv = F.movers[i]; ctx.strokeStyle = C.ink; ctx.lineWidth = 2;
    for (let q = 0; q < mv.length; q += 2) { const mx = X(mv[q]), my = Y(mv[q + 1]), d = .2 * k;
      ctx.beginPath(); ctx.moveTo(mx - d, my - d); ctx.lineTo(mx + d, my + d); ctx.moveTo(mx + d, my - d); ctx.lineTo(mx - d, my + d); ctx.stroke(); }
    // true people
    people.forEach((p, q) => {
      const px = s.truth[2 * q], py = s.truth[2 * q + 1]; if (px == null) return;
      ctx.fillStyle = p.role === 'leader' ? C.blue : p.role === 'lookalike' ? C.amber : C.mute;
      ctx.strokeStyle = C.panel2; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(X(px), Y(py), BODY * k, 0, 7); ctx.fill(); ctx.stroke();
      if (p.role !== 'bystander') {
        ctx.font = '600 12px "IBM Plex Sans", sans-serif'; ctx.fillStyle = C.ink; ctx.textAlign = 'left';
        ctx.fillText(p.role === 'leader' ? 'leader' : 'double', X(px) + BODY * k + 5, Y(py) - BODY * k - 2);
      }
    });
    // locked leader ring and line from the robot
    if (L[2] != null) {
      const col = C[STATES[L[0]][2].slice(2)];
      ctx.strokeStyle = col; ctx.lineWidth = 3;
      ctx.beginPath(); ctx.arc(X(L[2]), Y(L[3]), .5 * k, 0, 7); ctx.stroke();
      ctx.lineWidth = 1.5; ctx.setLineDash([2, 4]); ctx.beginPath(); ctx.moveTo(X(rx), Y(ry)); ctx.lineTo(X(L[2]), Y(L[3])); ctx.stroke(); ctx.setLineDash([]);
    }
    // scale bar
    ctx.fillStyle = C.ink; ctx.strokeStyle = C.ink; ctx.lineWidth = 2; ctx.beginPath();
    ctx.moveTo(12, h - 14); ctx.lineTo(12 + 2 * k, h - 14); ctx.moveTo(12, h - 18); ctx.lineTo(12, h - 10); ctx.moveTo(12 + 2 * k, h - 18); ctx.lineTo(12 + 2 * k, h - 10); ctx.stroke();
    ctx.font = '12px "IBM Plex Sans", sans-serif'; ctx.textAlign = 'left'; ctx.fillText('2 m', 18 + 2 * k, h - 10);
    readouts(s, L);
  }

  function readouts(s, L) {
    $('.rp-t').textContent = `${t.toFixed(1)} s / ${run.duration} s`;
    const st = STATES[L[0]];
    const why = run.reasons[L[4]] || '';
    $('.rp-why').textContent = REASON[why] || why.replace(/[_:]/g, ' ');
    const stEl = $('.rp-state'); stEl.textContent = st[0]; stEl.className = 'state rp-state ' + st[1];
    $('.rp-status').textContent = STATUS[run.statuses[F.status[s.i]]] || run.statuses[F.status[s.i]];
    const [rx, ry] = s.robot;
    const d = q => s.truth[2 * q] == null ? Infinity : Math.hypot(s.truth[2 * q] - rx, s.truth[2 * q + 1] - ry);
    $('.rp-gap').textContent = lead >= 0 ? d(lead).toFixed(2) + ' m' : '–';
    const others = people.map((p, q) => q === lead ? Infinity : d(q));
    const near = Math.min(...others);
    $('.rp-near').textContent = isFinite(near) ? near.toFixed(2) + ' m' : 'nobody else';
    const lim = F.limit[s.i];
    $('.rp-limit').textContent = lim == null ? '–' : lim >= 1.29 ? 'none (1.3 m/s)' : lim.toFixed(2) + ' m/s' + (F.escape[s.i] ? ' · stepping aside' : '');
    $('.rp-limit').classList.toggle('warn', lim != null && lim < .3);
    const on = $('.rp-on');
    if (L[2] == null) { on.textContent = 'nobody'; on.className = 'rp-on'; }
    else {
      const dl = q => s.truth[2 * q] == null ? Infinity : Math.hypot(s.truth[2 * q] - L[2], s.truth[2 * q + 1] - L[3]);
      const best = people.map((p, q) => dl(q)).reduce((a, v, q, arr) => v < arr[a] ? q : a, 0);
      const right = best === lead;
      on.textContent = right ? '✓ the leader' : '✗ ' + (people[best].role === 'lookalike' ? 'the double' : 'another person');
      on.className = 'rp-on ' + (right ? 'ok' : 'bad');
    }
    const c = run.camera.filter(c => c.t <= t + 1e-6).pop() || run.camera[0];
    if (c) {
      if (!cam.src.endsWith(c.src)) cam.src = c.src;
      cam.alt = `Robot camera at ${c.t} s`;
      camLabel.textContent = `Robot camera at ${c.t} s` + (Math.abs(t - c.t) > .25 ? ` (now ${t.toFixed(1)} s)` : '');
    }
    seek.value = Math.min(Math.round(t / run.dt), n - 1);
  }

  function tick(now) {
    if (!playing || !fig.isConnected) return;
    const dt = Math.min((now - last) / 1000, .1); last = now;
    if (wait > 0) { wait -= dt; if (wait <= 0) t = 0; }
    else { t += dt * +speed.value; if (t >= run.duration) { t = run.duration; wait = 1.5; } }
    draw(); requestAnimationFrame(tick);
  }
  function setPlaying(v) {
    playing = v; play.textContent = v ? '❚❚' : '▶'; play.setAttribute('aria-label', v ? 'Pause' : 'Play');
    if (v) { last = performance.now(); requestAnimationFrame(tick); }
  }
  play.addEventListener('click', () => { fig.dataset.user = '1'; setPlaying(!playing); });
  seek.addEventListener('input', () => { fig.dataset.user = '1'; setPlaying(false); t = +seek.value * run.dt; wait = 0; draw(); });
  fig.querySelector('.rp-strip').addEventListener('click', e => {
    const b = e.target.closest('button[data-t]'); if (!b) return;
    fig.dataset.user = '1'; setPlaying(false); t = +b.dataset.t; wait = 0; draw();
  });
  new ResizeObserver(size).observe(cv.parentElement);
  matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => { C = colours(fig); draw(); });
  new MutationObserver(() => { C = colours(fig); draw(); }).observe(document.documentElement, {attributes: true, attributeFilter: ['data-theme']});
  // Play while on screen, unless the reader asked for less motion or took control.
  new IntersectionObserver(es => es.forEach(e => {
    if (reduce || fig.dataset.user) return;
    if (e.isIntersecting && !playing) setPlaying(true);
    if (!e.isIntersecting && playing) setPlaying(false);
  }), {threshold: .35}).observe(fig);
  // data-t="6" opens this replay paused at 6 s; ?t=12 does it for every replay on the page.
  const start = parseFloat(new URLSearchParams(location.search).get('t') ?? fig.dataset.t);
  if (start >= 0) { t = Math.min(start, run.duration); fig.dataset.user = '1'; }
  size();
}

window.LF_replay = build;   // results.js swaps runs with it
document.querySelectorAll('figure.replay[data-replay]').forEach(build);
}

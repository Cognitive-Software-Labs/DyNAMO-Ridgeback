{
// identity.html: what the robot's camera saw of the leader in each recorded run, how the lock was held
// moment by moment, and how it was held across every scored run. Data: data/replays.js, data/lockreasons.js.
const DATA = window.LF_REPLAYS, SHARE = window.LF_LOCK_REASONS;
const esc = s => String(s).replace(/[&<>"']/g, c => ({'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'}[c]));
// Every reason the lock reports, grouped into what it means for a reader.
const KINDS = [
  ['both', 'Looks and movement both match', 'var(--green)'],
  ['move', 'Movement only: the camera had no clear view', 'var(--teal)'],
  ['clash', 'Looks disagree, movement holds the lock', 'var(--violet)'],
  ['start', 'Choosing the leader at the start', 'var(--blue)'],
  ['unsure', 'Unsure: the robot slows and stops', 'var(--amber)'],
  ['lost', 'Lost: the robot stops and searches', 'var(--red)']];
const kindOf = (state, reason) => {
  if (state === 1) return reason === 'identity_held_by_track_continuity' ? 'move'
    : reason === 'appearance_mismatch_held_by_track_continuity' ? 'clash' : 'both';
  return state === 0 ? 'start' : state === 2 ? 'unsure' : 'lost';
};
const colour = Object.fromEntries(KINDS.map(k => [k[0], k[2]]));
const label = Object.fromEntries(KINDS.map(k => [k[0], k[1]]));
const NAMES = {alone: 'Leader alone', crossing: 'Someone walks in between', beside: 'A double walks beside', swap: 'A double crosses over',
               stop: 'Leader stops in a group', crowd: 'Crowd of 8', freeze: 'The failure (before the fix)'};

// 1. One row per recorded run: the leader as the camera saw them at five moments, and the lock over the whole run.
const strip = document.getElementById('lead-strip');
if (strip && DATA) {
  const kinds = new Set();
  strip.innerHTML = DATA.runs.map(r => {
    const F = r.frames, n = F.t.length;
    const at = t => Math.min(n - 1, Math.max(0, Math.round(t / r.dt)));
    // Timeline: runs of the same kind merged into blocks.
    let blocks = '', from = 0;
    const k = i => { const L = F.lead[i]; return L ? kindOf(L[0], r.reasons[L[4]]) : 'start'; };
    for (let i = 1; i <= n; i++) {
      if (i < n && k(i) === k(from)) continue;
      const kk = k(from); kinds.add(kk);
      blocks += `<i style="left:${(from / n * 100).toFixed(2)}%;width:${((i - from) / n * 100).toFixed(2)}%;background:${colour[kk]}" title="${(from * r.dt).toFixed(1)}–${(i * r.dt).toFixed(1)} s: ${esc(label[kk])}"></i>`;
      from = i;
    }
    const shots = r.crops.map(c => {
      const L = F.lead[at(c.t)], kk = L ? kindOf(L[0], r.reasons[L[4]]) : 'start';
      const img = c.leader
        ? `<img src="${c.leader.src}" alt="The leader as the robot's camera saw them at ${c.t} s" loading="lazy">`
        : '<span class="ls-none">Leader not in the camera picture</span>';
      return `<figure class="ls-shot"><div class="ls-img">${img}</div><figcaption><b>${c.t} s</b>${c.leader ? ` · ${c.leader.m} m${c.leader.cut ? ' · cut by the edge' : ''}` : ''}<span style="--k:${colour[kk]}">${esc(label[kk].split(':')[0])}</span></figcaption></figure>`;
    }).join('');
    const m = r.metrics;
    return `<div class="ls-row${m.success ? '' : ' bad'}"><div class="ls-head"><b>${esc(NAMES[r.key] || r.title)}</b>
      <span>${(m.correct_lock_fraction * 100).toFixed(1)}% of the run locked on the leader · ${m.wrong_follow_s} s on anyone else · ${m.success ? 'passed' : 'failed'}</span>
      <a href="results.html#watch" data-replay="${r.key}">Watch this run ▶</a></div>
      <div class="ls-shots">${shots}</div>
      <div class="ls-time" role="img" aria-label="How the lock was held over the ${r.duration} s run">${blocks}<span class="ls-t0">0 s</span><span class="ls-t1">${r.duration} s</span></div></div>`;
  }).join('') + `<ul class="ls-key">${KINDS.filter(k => kinds.has(k[0])).map(k => `<li><i style="background:${k[2]}"></i>${esc(k[1])}</li>`).join('')}</ul>`;
}

// 2. Leader or double? From behind they look the same; the reveal says which is which.
const quiz = document.getElementById('lead-quiz');
if (quiz && DATA) {
  const pairs = [];
  for (const r of DATA.runs) for (const c of r.crops) if (c.leader && c.double && !c.leader.cut && !c.double.cut) pairs.push({r, c});
  const pick = pairs.slice(0, 2);
  quiz.innerHTML = pick.map(({r, c}, n) => {
    const swap = n % 2 === 1;   // vary which side the leader is on
    const a = swap ? ['double', c.double] : ['leader', c.leader], b = swap ? ['leader', c.leader] : ['double', c.double];
    return `<div class="lq-pair"><div class="lq-imgs">${[a, b].map(([who, x], i) => `<figure data-who="${who}"><img src="${x.src}" alt="Person ${i ? 'B' : 'A'}" loading="lazy"><figcaption>Person ${i ? 'B' : 'A'}<span class="lq-ans">${who === 'leader' ? 'The leader' : 'The double'}</span></figcaption></figure>`).join('')}</div>
      <p class="lq-src">${esc(NAMES[r.key])}, ${c.t} s into the run</p></div>`;
  }).join('') + '<button class="btn lq-btn" type="button" aria-expanded="false">Show which is the leader</button>';
  quiz.querySelector('.lq-btn').addEventListener('click', e => {
    const on = quiz.classList.toggle('show');
    e.target.textContent = on ? 'Hide the answer' : 'Show which is the leader';
    e.target.setAttribute('aria-expanded', on);
  });
}

// 3. Across every scored run: the share of time in each way of holding the lock.
const share = document.getElementById('lead-share');
if (share && SHARE) {
  const sum = Object.fromEntries(KINDS.map(k => [k[0], 0]));
  for (const [key, v] of Object.entries(SHARE.count)) {
    const i = key.indexOf(':'), state = +key.slice(0, i), reason = key.slice(i + 1);
    sum[kindOf(state, reason)] += v;
  }
  const total = SHARE.messages, pct = v => v / total * 100;
  share.innerHTML = `<div class="lsh-bar" role="img" aria-label="How the lock was held across ${SHARE.runs} runs">${KINDS.map(([k, , c]) => sum[k] ? `<i style="width:${pct(sum[k])}%;background:${c}" title="${esc(label[k])}: ${pct(sum[k]).toFixed(1)}%"></i>` : '').join('')}</div>
    <div class="lsh-rows">${KINDS.map(([k, l, c]) => `<div><i style="background:${c}"></i><span>${esc(l)}</span><b>${pct(sum[k]) < .1 && sum[k] ? '<0.1' : pct(sum[k]).toFixed(1)}%</b></div>`).join('')}
    <div class="lsh-zero"><i></i><span>Following the wrong person</span><b>0%</b></div></div>`;
}

// Links into the results page open the chosen replay there.
document.addEventListener('click', e => {
  const a = e.target.closest('a[data-replay][href^="results.html"]'); if (!a) return;
  a.href = `results.html?run=${a.dataset.replay}#watch`;
});
}

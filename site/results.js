{
// The results page: the scorecard of the six situations and the run picker, from data/runs.js.
const RAW = window.LF_RUNS;
const RUNS = RAW ? RAW.rows.map(r => Object.fromEntries(RAW.cols.map((c, i) => [c, r[i]]))) : [];
const esc = s => String(s).replace(/[&<>"']/g, c => ({'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'}[c]));
const CASES = [
  {keys: ['leader_alone'], title: 'The leader walks alone', img: 'alone-10s', replay: 'alone',
   text: 'Straight lines and three turns with nobody else around. The robot must keep its distance through every turn.'},
  {keys: ['crossing'], title: 'Someone walks in between', img: 'crossing-06s', replay: 'crossing',
   text: 'A passer-by crosses between the robot and the leader and hides the leader for a moment.'},
  {keys: ['lookalike_parallel'], title: 'A double walks beside', img: 'beside-10s', replay: 'beside',
   text: 'Someone in exactly the same clothes walks right next to the leader.'},
  {keys: ['lookalike_crossing'], title: 'A double crosses over', img: 'swap-10s', replay: 'swap',
   text: 'The person in the same clothes crosses the leader\'s path, so the two swap sides.'},
  {keys: ['leader_stop'], title: 'The leader stops in a group', img: 'stop-14s', replay: 'stop',
   text: 'The leader stops among people standing around. The robot must stop at a polite distance and wait.'},
  {keys: ['crowd-2', 'crowd-4', 'crowd-8'], title: 'Through a crowd', img: 'crowd-10s', replay: 'crowd',
   text: 'Two, four or eight other people walk around the leader and the robot at the same time.'}];
const GROUPS = {campaign: '160-run test', hold: 'Repeat test', routes: 'Office loop'};

const score = document.getElementById('score');
if (score) score.innerHTML = CASES.map(c => {
  const rs = RUNS.filter(r => c.keys.includes(r.case));
  const ok = rs.filter(r => r.success).length;
  const tally = Object.entries(GROUPS).map(([g, name]) => {
    const gs = rs.filter(r => r.group === g); if (!gs.length) return '';
    const p = gs.filter(r => r.success).length;
    return `<span class="${p === gs.length ? 'all' : 'some'}">${name} ${p}/${gs.length}</span>`;
  }).join('');
  const pips = rs.map(r => `<i class="${r.success ? '' : 'f'}" title="${esc(r.run)}: ${r.success ? 'passed' : 'failed'}"></i>`).join('');
  return `<article class="sc"><img src="img/runs/${c.img}.jpg" alt="The robot's camera during &quot;${esc(c.title)}&quot;" loading="lazy">
  <div class="in"><h3>${esc(c.title)}</h3><p>${esc(c.text)}</p>
  <div class="pips" role="img" aria-label="${ok} of ${rs.length} runs passed">${pips}</div>
  <div class="tally"><span class="${ok === rs.length ? 'all' : 'some'}"><b>${ok} of ${rs.length} passed</b></span>${tally}</div>
  <button class="watch" data-replay="${c.replay}">Watch it ▶</button></div></article>`;
}).join('');

// One replay at a time; the buttons swap which recorded run it shows.
const pick = document.getElementById('pick');
const DATA = window.LF_REPLAYS;
if (pick && DATA && window.LF_replay) {
  const label = {alone: 'Leader alone', crossing: 'Someone in between', beside: 'Double beside', swap: 'Double crosses',
                 stop: 'Leader stops', crowd: 'Crowd of 8', freeze: 'The failure (before the fix)'};
  pick.innerHTML = DATA.runs.map(r => `<button data-replay="${r.key}" class="${r.metrics.success ? '' : 'bad'}">${esc(label[r.key] || r.title)}</button>`).join('');
  const show = (key, scroll) => {
    const old = document.querySelector('#watch figure.replay');
    if (!old) return;
    if (old.dataset.replay !== key) {
      const f = document.createElement('figure'); f.className = 'replay'; f.dataset.replay = key;
      old.replaceWith(f); window.LF_replay(f);
    }
    pick.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', b.dataset.replay === key));
    if (scroll) document.getElementById('watch').scrollIntoView({behavior: matchMedia('(prefers-reduced-motion: reduce)').matches ? 'auto' : 'smooth'});
  };
  pick.addEventListener('click', e => { const b = e.target.closest('button[data-replay]'); if (b) show(b.dataset.replay); });
  score?.addEventListener('click', e => { const b = e.target.closest('button.watch'); if (b) show(b.dataset.replay, true); });
  const asked = new URLSearchParams(location.search).get('run');
  show(DATA.runs.some(r => r.key === asked) ? asked : document.querySelector('#watch figure.replay').dataset.replay);
}
}

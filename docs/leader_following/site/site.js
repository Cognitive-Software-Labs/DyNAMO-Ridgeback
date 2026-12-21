{
// One list drives the sidebar, the previous/next links and the page index on the home page.
const NAV = [
  {g: 'Start here', c: '--teal', items: [
    ['index.html', 'Leader following', 'The whole story on one page: the pipeline, the lock, distances, the plan and the results.'],
    ['overview.html', 'The system at a glance', 'The five stages from sensors to wheels, and what is AI, what is our maths and what is existing software.'],
    ['get-started.html', 'Get started', 'Build the packages, run one scene, run the follow stack, a campaign and the results page.'],
    ['plan.html', 'The plan: F1 to F6', 'Six phases, each with a check that says when it is done, and how they came together.']]},
  {g: 'How it works', c: '--violet', items: [
    ['perception.html', 'Seeing people', 'Two lidars and one camera, three pretrained models and ByteTrack fused into tracked people.'],
    ['identity.html', 'Who is the leader', 'The leader lock: choosing, remembering, keeping and recovering the leader, and its four states.'],
    ['following.html', 'Following and the six cases', 'The follow controller and each of the plan\'s six cases, with a replay of a recorded run and its result.'],
    ['safety.html', 'Speed and safety', 'Every distance the system works with, drawn to scale, and the four safety layers.']]},
  {g: 'Evidence', c: '--amber', items: [
    ['simulation.html', 'Simulation and scoring', 'Scenes in Gazebo and Isaac Sim, the modern office, the recorder, the metrics and the harder test.'],
    ['results.html', 'Results and lessons', 'Every run as a dot, a failure replayed, the problems we hit and how we solved them, and what is still weak.'],
    ['all-runs.html', 'Every run\'s numbers', 'The generated page with every scored run, false alarms per detector and a dot chart per measure.']]},
  {g: 'Reference', c: '--blue', items: [
    ['sources.html', 'Sources and every document', 'Where each fact is owned, and every leader-following document in one place: plan, references, results and explainers.']]}
];
const OPEN = ['open-work.html', 'Open work', '3 open'];

const here = location.pathname.split('/').pop() || 'index.html';
const flat = NAV.flatMap(g => g.items.map(i => ({...g, i})));
const esc = s => s.replace(/[&<>"']/g, c => ({'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'}[c]));
let saved = {};
try { saved = JSON.parse(localStorage.getItem('lf-nav') || '{}'); } catch (e) {}

const logo = `<svg viewBox="0 0 36 36" aria-hidden="true"><rect x="1" y="1" width="34" height="34" rx="9" fill="none" stroke="var(--teal)" stroke-width="1.5"/>
 <circle cx="23" cy="12" r="3" fill="var(--teal)"/><path d="M23 15v7m0 0-3 6m3-6 3 6m-6-10h6" stroke="var(--teal)" stroke-width="1.6" fill="none" stroke-linecap="round"/>
 <rect x="6" y="20" width="9" height="7" rx="1.5" fill="none" stroke="var(--violet)" stroke-width="1.6"/><path d="M15 23.5h3" stroke="var(--violet)" stroke-width="1.6" stroke-dasharray="1.5 1.5"/></svg>`;

const side = document.getElementById('side');
side.innerHTML = `<a class="brand" href="index.html">${logo}<div><b>Leader following</b><span>Ridgeback · one person through a crowd · F1–F6</span></div></a>
<a class="open" href="${OPEN[0]}"${here === OPEN[0] ? ' aria-current="page"' : ''}><i></i>${OPEN[1]}<em>${OPEN[2]}</em></a>` +
  NAV.map((g, n) => `<div class="grp${saved[n] ? ' shut' : ''}" style="--c:var(${g.c})"><button aria-expanded="${!saved[n]}" data-n="${n}">${g.g}</button><ul>` +
    g.items.map(([h, t]) => `<li><a href="${h}"${h === here ? ' aria-current="page"' : ''}>${t}</a></li>`).join('') + '</ul></div>').join('');
side.addEventListener('click', e => {
  const b = e.target.closest('button[data-n]'); if (!b) return;
  const g = b.parentElement; g.classList.toggle('shut');
  b.setAttribute('aria-expanded', !g.classList.contains('shut'));
  saved[b.dataset.n] = g.classList.contains('shut');
  try { localStorage.setItem('lf-nav', JSON.stringify(saved)); } catch (e) {}
});
document.querySelector('.menu')?.addEventListener('click', () => document.body.classList.toggle('nav-open'));
document.addEventListener('click', e => { if (document.body.classList.contains('nav-open') && !e.target.closest('aside,.menu')) document.body.classList.remove('nav-open'); });

// Chips: the story on this page, from each chapter's heading.
const chips = document.getElementById('chips');
if (chips) chips.innerHTML = [...document.querySelectorAll('section.ch[id]')].map(s => `<a href="#${s.id}">${esc(s.dataset.chip || s.querySelector('h2').textContent)}</a>`).join('');

// Every page index (home page).
const every = document.getElementById('every');
if (every) every.innerHTML = NAV.map(g => `<h3 style="color:var(${g.c})">${g.g}</h3><div class="cards">` +
  g.items.filter(([h]) => h !== 'index.html').map(([h, t, d]) => `<a class="card" style="--c:var(${g.c})" href="${h}"><h4>${t}</h4><p>${d}</p></a>`).join('') + '</div>').join('') +
  `<h3 style="color:var(--amber)">Open work</h3><div class="cards"><a class="card" style="--c:var(--amber)" href="${OPEN[0]}"><h4>Open work</h4><p>What is left: finish F4 in simulation, F5 on the real robot, F6 the OmTrackVLA comparison, and housekeeping.</p></a></div>`;

// Previous and next.
const pages = [...flat.map(x => x.i), OPEN];
const k = pages.findIndex(p => p[0] === here);
const pn = document.getElementById('pn');
if (pn && k >= 0) pn.innerHTML = (k > 0 ? `<a href="${pages[k - 1][0]}"><span>Previous</span>${pages[k - 1][1]}</a>` : '') +
  (k < pages.length - 1 ? `<a class="nx" href="${pages[k + 1][0]}"><span>Next</span>${pages[k + 1][1]}</a>` : '');

// Copy buttons on code blocks.
for (const pre of document.querySelectorAll('pre')) {
  const b = document.createElement('button'); b.className = 'copy'; b.textContent = 'Copy';
  b.addEventListener('click', async () => {
    try { await navigator.clipboard.writeText(pre.querySelector('code').textContent); b.textContent = 'Copied'; }
    catch (e) { b.textContent = 'Select and copy'; }
    setTimeout(() => b.textContent = 'Copy', 1600);
  });
  pre.append(b);
}
}

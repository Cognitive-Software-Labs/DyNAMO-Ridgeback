{
// One list drives the sidebar, the previous/next links and the page index on the home page.
const NAV = [
  {g: 'Start here', c: '--teal', items: [
    ['index.html', 'Home: the project on one page', 'What the robot does, how it works and how well, on one page.'],
    ['results.html', 'Results: does it work?', 'The answer in plain words: what was tested, how many runs passed, replays of real runs and what is still weak.'],
    ['overview.html', 'How it works in five steps', 'From the robot\'s sensors to its wheels, and which parts are AI, which are our own rules and which are existing software.'],
    ['glossary.html', 'Words explained', 'Every technical word on this site in one plain sentence.']]},
  {g: 'How it works, step by step', c: '--violet', items: [
    ['perception.html', '1 · Seeing people', 'Two laser scanners and a camera find every person around the robot and keep each one tracked.'],
    ['identity.html', '2 · Knowing who the leader is', 'The leader lock: how the robot chooses, remembers and recovers the right person, and why it stops when unsure.'],
    ['following.html', '3 · Following, case by case', 'How the robot follows, and a replay of each of the six test situations.'],
    ['safety.html', '4 · Keeping people safe', 'Every distance the robot keeps, drawn to scale, and the four safety layers.']]},
  {g: 'How we tested it', c: '--amber', items: [
    ['simulation.html', 'Simulated worlds and scoring', 'The two simulators, the office, the virtual people and how each run is marked pass or fail.'],
    ['all-runs.html', 'Every run\'s numbers', 'The full tables: every scored run, false alarms per detector and a dot chart per measure.'],
    ['plan.html', 'The plan and timeline', 'The six phases of the plan, each with the check that says it is done, and how the work came together.']]},
  {g: 'For engineers', c: '--blue', items: [
    ['get-started.html', 'Run it yourself', 'Build the packages, run one scene, run the follow stack, a campaign and refresh this site.'],
    ['sources.html', 'Sources and every document', 'Where each fact is owned, and every leader-following document in one place.']]}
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

// The sections of this page, nested under its entry in the sidebar.
const secs = [...document.querySelectorAll('section.ch[id]')];
function outline() {
  return secs.length ? '<ol class="toc">' + secs.map(x => `<li><a href="#${x.id}" data-sec="${x.id}">${esc(x.dataset.chip || x.querySelector('h2').textContent)}</a></li>`).join('') + '</ol>' : '';
}
const side = document.getElementById('side');
side.innerHTML = `<a class="brand" href="index.html">${logo}<div><b>Leader following</b><span>Ridgeback · one person through a crowd · F1–F6</span></div></a>
<a class="open" href="${OPEN[0]}"${here === OPEN[0] ? ' aria-current="page"' : ''}><i></i>${OPEN[1]}<em>${OPEN[2]}</em></a>` +
  NAV.map((g, n) => `<div class="grp${saved[n] ? ' shut' : ''}" style="--c:var(${g.c})"><button aria-expanded="${!saved[n]}" data-n="${n}">${g.g}</button><ul>` +
    g.items.map(([h, t]) => `<li><a href="${h}"${h === here ? ' aria-current="page"' : ''}>${t}</a>${h === here ? outline() : ''}</li>`).join('') + '</ul></div>').join('');
side.addEventListener('click', e => {
  const b = e.target.closest('button[data-n]'); if (!b) return;
  const g = b.parentElement; g.classList.toggle('shut');
  b.setAttribute('aria-expanded', !g.classList.contains('shut'));
  saved[b.dataset.n] = g.classList.contains('shut');
  try { localStorage.setItem('lf-nav', JSON.stringify(saved)); } catch (e) {}
});
document.querySelector('.menu')?.addEventListener('click', () => document.body.classList.toggle('nav-open'));
document.addEventListener('click', e => { if (document.body.classList.contains('nav-open') && !e.target.closest('aside,.menu')) document.body.classList.remove('nav-open'); });

// Open the group holding this page even if the reader closed it earlier.
side.querySelector('a[aria-current]')?.closest('.grp')?.classList.remove('shut');
side.querySelector('a[aria-current]')?.scrollIntoView({block: 'nearest'});

// Highlight the section being read, in the sidebar outline and the chips.
if (secs.length && 'IntersectionObserver' in window) {
  const seen = new Map();
  const mark = () => {
    let cur = null;
    for (const x of secs) if (x.getBoundingClientRect().top < innerHeight * .35) cur = x.id;
    document.querySelectorAll('[data-sec]').forEach(a => a.classList.toggle('on', a.dataset.sec === cur));
  };
  addEventListener('scroll', mark, {passive: true}); mark();
}

// Where am I: home > group > page, and the page number.
const crumb = flat.find(x => x.i[0] === here);
const hero = document.querySelector('header.hero');
if (hero && crumb && here !== 'index.html') {
  const pos = flat.findIndex(x => x.i[0] === here) + 1;
  hero.insertAdjacentHTML('beforebegin', `<nav class="crumbs" aria-label="You are here"><a href="index.html">Home</a><span>›</span><span style="color:var(${crumb.c})">${crumb.g}</span><span>›</span><b>${crumb.i[1]}</b><em>Page ${pos} of ${flat.length}</em></nav>`);
}

// Back to top.
document.body.insertAdjacentHTML('beforeend', '<a class="totop" href="#" aria-label="Back to top">↑ Top</a>');
addEventListener('scroll', () => document.querySelector('.totop').classList.toggle('show', scrollY > 900), {passive: true});

// Plain explanations of technical words: the first use on each page gets a dotted underline
// and a short explanation on hover, focus or tap. The same list fills glossary.html.
const GLOSS = [
  ['leader', 'The one person the robot has been told to follow.'],
  ['leader lock', 'The robot\'s decision about which tracked person is the leader. It only drives while the lock is on, so when it is unsure it stops instead of guessing.'],
  ['lock', 'The robot\'s decision about which tracked person is the leader. It only drives while the lock is on, so when it is unsure it stops instead of guessing.'],
  ['lidar', 'A laser scanner that measures distances all around the robot. Ours sit low, so they see legs. The robot has two, front and back.'],
  ['lidars', 'Laser scanners that measure distances all around the robot. Ours sit low, so they see legs.'],
  ['camera', 'The robot\'s colour and depth camera. It sees what people look like, but only in front of the robot.'],
  ['track', 'One person followed over time by the robot\'s tracker, with its own number, position and speed.'],
  ['tracks', 'People followed over time by the robot\'s tracker, each with its own number, position and speed.'],
  ['tracker', 'The software that turns many single detections into people followed over time, each keeping one number.'],
  ['re-identification', 'Recognising a person again from how they look: clothes, colours and build.'],
  ['re-ID', 'Short for re-identification: recognising a person again from how they look.'],
  ['appearance', 'What a person looks like to the camera, stored as a list of 512 numbers that can be compared.'],
  ['false alarm', 'The detector reports a person where there is nobody. The robot would treat it as an obstacle.'],
  ['false alarms', 'The detector reports a person where there is nobody. The robot would treat it as an obstacle.'],
  ['precision', 'Of everything a detector called a person, the share that really was a person. The rest are false alarms.'],
  ['recall', 'Of all the real people, the share the detector found.'],
  ['gap error', 'How far the robot\'s distance to the leader was from its 1.2 m target, as a typical value over one run.'],
  ['median', 'The middle value: half of the values are lower and half are higher. One odd run does not move it much.'],
  ['simulation', 'A computer-made 3D world with physics, where the robot and the people are virtual, so tests can be repeated exactly and safely.'],
  ['simulator', 'Software that builds a virtual 3D world with physics for the robot to drive in.'],
  ['Isaac Sim', 'NVIDIA\'s photo-realistic robot simulator, one of the two used here.'],
  ['Gazebo', 'A widely used open-source robot simulator, the second one used here.'],
  ['Nav2', 'Existing open-source navigation software for ROS robots. It plans a path to a goal and drives along it.'],
  ['ROS 2', 'Robot Operating System: the common software framework the robot\'s programs use to talk to each other.'],
  ['costmap', 'Nav2\'s map of where the robot must not drive, or should drive carefully.'],
  ['campaign', 'The big batch of tests: six situations, both simulators, ten repeats each, 160 runs in all.'],
  ['run', 'One test from start to end, about 40 seconds of the robot following the leader.'],
  ['look-alike', 'A second person dressed exactly like the leader, to test that the robot does not swap to them.'],
  ['bystander', 'Anyone near the robot who is not the leader.'],
  ['bystanders', 'Everyone near the robot who is not the leader.'],
  ['sensor noise', 'Small random errors added to the virtual sensors so they behave like real, imperfect ones.'],
  ['ground truth', 'Where everyone really was, taken from the simulator. Used only to mark the test, never given to the robot.'],
  ['odom', 'The robot\'s own estimate of where it is, from its wheels and motion sensors. It drifts slowly.'],
  ['OWLv2', 'A pretrained AI model that finds people in camera images.'],
  ['LFE-PPN', 'A pretrained AI model that finds people\'s legs in lidar scans.'],
  ['ByteTrack', 'A matching method (not AI) that links the same person from one camera frame to the next.'],
  ['OSNet-AIN', 'A pretrained AI model that turns a picture of a person into an appearance code for recognising them again.'],
  ['collision monitor', 'The last safety layer: it stops the robot if anything comes within 0.25 m of its body.'],
  ['escape', 'The robot stepping aside when a walker heads towards it.'],
  ['Ridgeback', 'The Clearpath Ridgeback: a wheeled robot base that can drive in any direction, used for this project.'],
];
const G = new Map(GLOSS.map(([t, d]) => [t.toLowerCase(), d]));
const glossList = document.getElementById('glossary');
if (glossList) {
  const skip = new Set(['lock', 'lidars', 'tracks', 'false alarms', 'bystanders', 'simulator']);
  glossList.innerHTML = GLOSS.filter(([t]) => !skip.has(t))
    .sort((a, b) => a[0].localeCompare(b[0], 'en', {sensitivity: 'base'}))
    .map(([t, d]) => `<div><dt>${esc(t)}</dt><dd>${esc(d)}</dd></div>`).join('');
} else {
  const terms = GLOSS.map(g => g[0]).sort((a, b) => b.length - a.length);
  const re = new RegExp('(^|[^\\w-])(' + terms.map(t => t.replace(/[.*+?^${}()|[\]\\]/g, '\\$&')).join('|') + ')(?![\\w-])', 'i');
  const done = new Set();
  const roots = document.querySelectorAll('main p, main li, main .short');
  for (const root of roots) {
    if (root.closest('figure, pre, nav, .toc, .crumbs, table, .stat, h1, h2, h3')) continue;
    const walker = document.createTreeWalker(root, NodeFilter.SHOW_TEXT, {acceptNode: n =>
      n.parentElement.closest('a, code, b.term, button, .gl, dfn') ? NodeFilter.FILTER_REJECT : NodeFilter.FILTER_ACCEPT});
    const nodes = []; while (walker.nextNode()) nodes.push(walker.currentNode);
    for (let node of nodes) {
      let from = 0;
      while (node) {
        const m = re.exec(node.data.slice(from)); if (!m) break;
        const def = G.get(m[2].toLowerCase()), at = from + m.index + m[1].length;
        if (!def || done.has(def)) { from = at + m[2].length; continue; }
        done.add(def);
        const span = document.createElement('dfn');
        span.className = 'gl'; span.tabIndex = 0; span.dataset.tip = def; span.textContent = m[2];
        const rest = node.splitText(at); rest.data = rest.data.slice(m[2].length); node.after(span);
        node = rest; from = 0;
      }
    }
  }
  const tip = document.createElement('div'); tip.className = 'tip'; tip.setAttribute('role', 'tooltip'); document.body.append(tip);
  let cur = null;
  const show = el => {
    cur = el; tip.innerHTML = `<b>${esc(el.textContent)}</b>${esc(el.dataset.tip)}<a href="glossary.html">All words explained →</a>`;
    tip.classList.add('show');
    const r = el.getBoundingClientRect(), w = Math.min(320, innerWidth - 24);
    tip.style.width = w + 'px';
    tip.style.left = Math.max(12, Math.min(r.left + r.width / 2 - w / 2, innerWidth - w - 12)) + 'px';
    const below = r.bottom + 10 + tip.offsetHeight < innerHeight;
    tip.style.top = (below ? r.bottom + 8 : r.top - tip.offsetHeight - 8) + scrollY + 'px';
  };
  const hide = () => { cur = null; tip.classList.remove('show'); };
  document.addEventListener('mouseover', e => { const d = e.target.closest('dfn.gl'); if (d) show(d); else if (!e.target.closest('.tip') && cur) hide(); });
  document.addEventListener('focusin', e => { const d = e.target.closest('dfn.gl'); if (d) show(d); });
  document.addEventListener('focusout', e => { if (e.target.closest('dfn.gl')) setTimeout(() => { if (!tip.contains(document.activeElement)) hide(); }, 0); });
  document.addEventListener('click', e => { const d = e.target.closest('dfn.gl'); if (d) { e.preventDefault(); cur === d ? hide() : show(d); } else if (!e.target.closest('.tip')) hide(); });
  document.addEventListener('keydown', e => { if (e.key === 'Escape') hide(); });
}

// Chips: the story on this page, from each chapter's heading.
const chips = document.getElementById('chips');
if (chips) chips.innerHTML = '<span class="chips-l">On this page</span>' + secs.map(s => `<a href="#${s.id}" data-sec="${s.id}">${esc(s.dataset.chip || s.querySelector('h2').textContent)}</a>`).join('');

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

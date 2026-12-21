{
// Puts the generated results tables (data/tables.js, written by tools/leader_follow_results_page) on their
// pages. A page asks for tables by key: <div class="gt" data-tables="f2-camera f2-lidar"></div>.
const T = window.LF_TABLES || {};
document.querySelectorAll('.gt[data-tables]').forEach(el => {
  el.innerHTML = el.dataset.tables.split(/\s+/).map(k => T[k] || '').join('');
});
const target = location.hash && document.getElementById(location.hash.slice(1));
if (target) {
  const box = target.closest('details');
  if (box) box.open = true;
  target.scrollIntoView();
}
}

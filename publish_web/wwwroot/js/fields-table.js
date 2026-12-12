// fields-table.js — one row per $PDIAG field, built from whatever the host sends, so a new
// field in the firmware/Protocol shows up here without a change in this file. A value that
// changed since the last sentence is highlighted until the next one.
(function () {
  var prev = {}, rows = {}, body = document.getElementById('fieldBody');
  function fmt(v) { return v === null || v === undefined ? '—' : String(v); }
  function applyFilter() {
    var q = document.getElementById('fieldFilter').value.trim().toLowerCase(), shown = 0;
    Object.keys(rows).forEach(function (k) {
      var on = !q || k.toLowerCase().indexOf(q) >= 0;
      rows[k].tr.style.display = on ? '' : 'none';
      if (on) shown++;
    });
    document.getElementById('fieldCount').textContent = shown + ' / ' + Object.keys(rows).length;
  }
  transport.on('pdiag', function (m) {
    Object.keys(m.d).forEach(function (k) {
      var v = fmt(m.d[k]), r = rows[k];
      if (!r) {
        var tr = document.createElement('tr'), a = document.createElement('td'), b = document.createElement('td');
        a.textContent = k; tr.appendChild(a); tr.appendChild(b); body.appendChild(tr);
        r = rows[k] = { tr: tr, val: b };
      }
      r.val.textContent = v;
      r.tr.className = (k in prev && prev[k] !== v) ? 'changed' : '';
      prev[k] = v;
    });
    applyFilter();
  });
  document.getElementById('fieldFilter').addEventListener('input', applyFilter);
})();

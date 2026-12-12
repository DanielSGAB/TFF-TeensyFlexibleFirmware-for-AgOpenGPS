// status-bar.js — the bar at the top: Teensy heard?, its IP, age of the last $PDIAG, page link.
(function () {
  var wasConnected = null;
  function render() {
    var dot = document.getElementById('dot');
    var conn = document.getElementById('stConn');
    if (hostStatus.connected) { dot.className = 'dot on'; conn.textContent = 'Teensy connected'; }
    else if (hostStatus.sentences > 0) { dot.className = 'dot warn'; conn.textContent = 'Teensy silent'; }
    else { dot.className = 'dot off'; conn.textContent = 'waiting for the Teensy…'; }
    document.getElementById('stIp').textContent = hostStatus.teensyIp ? hostStatus.teensyIp : '';
    document.getElementById('stAge').textContent = hostStatus.ageSeconds != null ? 'last $PDIAG ' + hostStatus.ageSeconds.toFixed(1) + ' s ago' : '';
    document.getElementById('stCount').textContent = hostStatus.sentences ? hostStatus.sentences + ' sentences' : '';
    if (wasConnected !== null && wasConnected !== hostStatus.connected)
      logEvent(hostStatus.connected ? 'Teensy connected (' + hostStatus.teensyIp + ')' : 'Teensy went silent');
    wasConnected = hostStatus.connected;
  }
  transport.on('status', render);
  transport.onState(function (s) {
    document.getElementById('stWs').textContent = 'page: ' + (s === 'open' ? 'connected' : s === 'closed' ? 'disconnected, retrying…' : 'connecting…');
    if (s === 'closed') logEvent('connection to the host lost');
    if (s === 'open') logEvent('connected to the host');
  });
})();

// Steg 93: which version this page is (from the host's AppInfo, /api/version). window.appInfo is also read by the files the page writes (attitude-log.js).
window.appInfo = { short: 'TeensyTool', title: 'TeensyTool', firmwareKin: 0 };
fetch('/api/version').then(function (r) { return r.json(); }).then(function (v) {
  window.appInfo = v;
  var el = document.getElementById('stVer');
  el.textContent = v.version + ' Steg ' + v.step;
  el.title = 'Made for firmware ' + v.version + '-kin' + v.firmwareKin + ' (a Teensy with an older kin works, but not every feature has an answer from it)';
}).catch(function () { /* the version is only shown, nothing depends on it */ });

// Steg 40: the red Last Resort banner above the tabs (the WinForms _lastResortBanner)
transport.on('pdiag', function (m) { document.getElementById('lastResort').hidden = (m.d.LastResortActive !== 1); });

// Steg 80: the firmware version the Teensy reports (kin42 and later). Older firmware does not send it.
transport.on('pdiag', function (m) {
  var el = document.getElementById('stFw');
  if (m.d.FwKin != null) { el.textContent = 'firmware kin' + m.d.FwKin + (m.d.FwVariant === 1 ? ' (diagnostic)' : m.d.FwVariant === 2 ? ' (diagnostic_binary)' : '') + (m.d.HrpN != null ? ' | HRP n=' + m.d.HrpN + ' mode ' + (m.d.HrpMode != null && m.d.HrpMode >= 0 ? m.d.HrpMode : '-') + (m.d.HrpN > 0 && m.d.HrpNoHdg >= m.d.HrpN ? ' (no heading)' : '') : ''); el.className = ''; el.title = 'The Teensy reports firmware kin' + m.d.FwKin + (m.d.HrpRaw ? '. Last HRP sentence: ' + m.d.HrpRaw + (m.d.HrpModes ? ' | modes 0..8: ' + m.d.HrpModes : '') : ''); }
  else { el.textContent = 'firmware older than kin42 (version unknown)'; el.className = 'warn'; el.title = 'The firmware does not report its version (kin42 does). Flash kin42 or later to see it here.'; }
});

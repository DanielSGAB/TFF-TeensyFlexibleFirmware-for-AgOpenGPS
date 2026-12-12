// core.js — the model the transport feeds (host status, last $PDIAG) and the event log.
var hostStatus = { connected: false, teensyIp: null, ageSeconds: null, sentences: 0, commandsAllowed: false };
var pdiag = null;

function logEvent(text) {
  var box = document.getElementById('logBox');
  var t = new Date().toTimeString().slice(0, 8);
  box.textContent += t + '  ' + text + '\n';
  var lines = box.textContent.split('\n');
  if (lines.length > 200) box.textContent = lines.slice(-200).join('\n');
  box.scrollTop = box.scrollHeight;
}

transport.on('status', function (m) { hostStatus = m; });
transport.on('pdiag', function (m) { pdiag = m.d; });

// commands.js — the command bar. The host decides whether commands are allowed
// (--read-only turns them off); the button follows the host's status and every answer is shown.
(function () {
  var input = document.getElementById('cmdInput'), btn = document.getElementById('cmdSend'), st = document.getElementById('cmdState');
  function refresh() {
    btn.disabled = !hostStatus.commandsAllowed;
    input.disabled = !hostStatus.commandsAllowed;
    if (!hostStatus.commandsAllowed) { st.className = ''; st.textContent = 'commands are off (host started with --read-only)'; }
    else if (st.textContent.indexOf('commands are off') === 0) st.textContent = '';
  }
  function send() {
    var c = input.value.trim();
    if (!c) return;
    if (!transport.send('cmd|' + c)) { st.className = 'bad'; st.textContent = 'not connected to the host'; return; }
    st.className = ''; st.textContent = 'sending…';
  }
  btn.addEventListener('click', send);
  input.addEventListener('keydown', function (e) { if (e.key === 'Enter') send(); });
  transport.on('status', refresh);
  transport.on('ack', function (m) {
    st.className = m.ok ? 'ok' : 'bad';
    st.textContent = m.ok ? 'sent: ' + m.cmd : 'refused: ' + m.msg;
    logEvent((m.ok ? 'sent ' : 'refused ') + m.cmd + (m.ok ? '' : ' — ' + m.msg));
  });
})();

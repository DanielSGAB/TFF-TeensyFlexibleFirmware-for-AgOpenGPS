// transport.js — the WebSocket to the host, with automatic reconnect.
// Usage: transport.on(type, fn); transport.send('cmd|NAME:1'); transport.start().
var transport = (function () {
  var ws = null, handlers = {}, state = 'connecting', stateFns = [];
  function setState(s) { state = s; stateFns.forEach(function (f) { f(s); }); }
  function connect() {
    var url = (location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/ws';
    ws = new WebSocket(url);
    ws.onopen = function () { setState('open'); };
    ws.onclose = function () { setState('closed'); setTimeout(connect, 2000); };
    ws.onerror = function () { /* onclose follows */ };
    ws.onmessage = function (ev) {
      var m; try { m = JSON.parse(ev.data); } catch (e) { return; }
      (handlers[m.t] || []).forEach(function (fn) { fn(m); });
    };
  }
  return {
    start: connect,
    on: function (type, fn) { (handlers[type] = handlers[type] || []).push(fn); },
    // Steg 94: lets a test (Tools/lamp_test.py) hand the page a message as if the host had sent it; nothing in the page itself calls this.
    emit: function (type, m) { m.t = type; (handlers[type] || []).forEach(function (fn) { fn(m); }); },
    onState: function (fn) { stateFns.push(fn); fn(state); },
    send: function (text) { if (ws && ws.readyState === 1) { ws.send(text); return true; } return false; }
  };
})();

// panel-receiver.js - the Receiver tab (Steg 54, firmware kin37; Steg 55: settings in text files on the host computer; Steg 56 + firmware kin39: u-blox F9P through UBX): settings for the GNSS receiver (UM982) through the Teensy,
// the same text commands as in uPrecise. A trial: web page only, not in the Windows (net48) app yet.
//   page -> host: 'gnss|<line>' (one text line to the receiver), 'cmd|GNSSBAUD:<n>' (baud rate towards the receiver, 0 = normal)
//   host -> page: {t:'gnss', kind: 0 notice from the Teensy / 1 line from the receiver / 2 the line that was sent, text}
(function () {
  var root = document.getElementById('tab-receiver');
  if (!root) return;
  var NORMAL_BAUD = 460800;   // baudGPS in the firmware: the Teensy talks to the receiver at this rate

  // Steg 86: transcript = everything sent and received with the time, to be saved as a text file ('>' sent, '<' received, '!' note, '=' command to the Teensy)
  var transcript = [];
  function rec(text) {
    var d = new Date(), z = function (n, w) { n = String(n); while (n.length < (w || 2)) n = '0' + n; return n; };
    transcript.push(z(d.getHours()) + ':' + z(d.getMinutes()) + ':' + z(d.getSeconds()) + '.' + z(d.getMilliseconds(), 3) + '  ' + text);
    if (transcript.length > 20000) transcript.splice(0, 5000);
  }
  function transcriptText(title) {
    return 'TeensyTool transcript: ' + title + '\nSaved ' + new Date().toISOString() + '; Teensy baud towards the receiver now ' + curBaud + '\n'
      + "'>' sent, '<' received (only lines starting with $ or #), '!' note, '=' command to the Teensy.\n" + '------------------------------------------------------------------\n' + transcript.join('\n') + '\n';
  }
  // Steg 87: raw capture ("sniffer"). Firmware kin45: GNSSCAP:1 (repeated every 3 s) makes the Teensy send every byte the receiver sends as hex lines (kind 4) with markers on its own clock (R bytes, Q/X command arrived/written, M RTCM frame, L lost).
  var capOn = false, capTimer = null, capLines = [];
  var SEP = '\n==================================================================\n';
  function decodeCap(t) {
    var m = /^(T\d+),R,([0-9A-Fa-f]+)$/.exec(t); if (!m || m[2].length % 2) return t;
    var s2 = ''; for (var i = 0; i < m[2].length; i += 2) { var b = parseInt(m[2].substr(i, 2), 16); s2 += (b >= 0x20 && b < 0x7F) ? String.fromCharCode(b) : b === 13 ? '\\r' : b === 10 ? '\\n' : '.'; }
    return t + '   |' + s2 + '|';
  }
  function capAdd(t) {
    if (!capOn || t == null) return;
    var d = new Date(), z = function (n, w) { n = String(n); while (n.length < (w || 2)) n = '0' + n; return n; };
    if (capLines.length < 300000) capLines.push(z(d.getHours()) + ':' + z(d.getMinutes()) + ':' + z(d.getSeconds()) + '.' + z(d.getMilliseconds(), 3) + '  ' + decodeCap(t));
  }
  function startCapture() {
    capLines = []; capOn = true; sendCmd('GNSSCAP:1'); rec('raw capture started (GNSSCAP:1; needs firmware kin45)');
    capTimer = setInterval(function () { if (capOn) sendCmd('GNSSCAP:1'); }, 3000);
  }
  function stopCapture(cb) {
    if (!capOn) { cb(''); return; }
    clearInterval(capTimer); capTimer = null; sendCmd('GNSSCAP:0');
    setTimeout(function () {
      capOn = false;
      var head = 'RAW CAPTURE from the Teensy (firmware kin45 or newer). The time before each line is the PC clock when it arrived; T<ms> is the Teensy\'s own clock.\n'
        + 'R = bytes the receiver sent (hex, then the same as text), Q = a command line arrived at the Teensy, X = it was written to the receiver (rtcmstate: 0 = no RTCM frame in progress), M = RTCM3 frame (type,length,fwd/drop), L = bytes lost to the rate limit.\n';
      cb(head + capLines.join('\n') + (capLines.length ? '\n' : '(no capture lines arrived: the Teensy firmware is older than kin45, or the receiver sent nothing, or the capture lines were lost)\n'));
    }, 400);
  }
  function finishCapture(name, title) {   // stops the capture and downloads transcript + capture as one text file
    stopCapture(function (cap) { downloadText(name, transcriptText(title) + (cap ? SEP + cap : '')); });
  }
  function downloadText(name, text) {
    var a = el('a'); a.href = URL.createObjectURL(new Blob([text], { type: 'text/plain' })); a.download = name;
    document.body.appendChild(a); a.click(); setTimeout(function () { URL.revokeObjectURL(a.href); document.body.removeChild(a); }, 500);
  }
  function saveTranscript(name, title) {
    var a = el('a'); a.href = URL.createObjectURL(new Blob([transcriptText(title)], { type: 'text/plain' })); a.download = name;
    document.body.appendChild(a); a.click(); setTimeout(function () { URL.revokeObjectURL(a.href); document.body.removeChild(a); }, 500);
  }
  function stamp() { var d = new Date(), z = function (n) { return (n < 10 ? '0' : '') + n; }; return d.getFullYear() + z(d.getMonth() + 1) + z(d.getDate()) + '_' + z(d.getHours()) + z(d.getMinutes()) + z(d.getSeconds()); }
  function say(lbl, text, cls) { lbl.textContent = text; lbl.className = 'line ' + (cls || ''); lbl.hidden = !text; if (text && (lbl.id === 'rxRun' || lbl.id === 'rxVer')) rec('[' + (lbl.id === 'rxRun' ? 'status' : 'verification') + ' ' + (cls || '') + '] ' + text.replace(/\n/g, '\n    ')); }
  var banner = el('div', { class: 'banner muted' });
  var body = el('fieldset');
  root.appendChild(banner); root.appendChild(body);

  // ---- the connection to the receiver ------------------------------------------------------------------------------------------------------
  // Steg 56: which receiver / role the Teensy cable is wired to. UM982 = text commands; F9P = UBX (one setting per line "CFG-NAME value").
  // Steg 64: the receiver port the Teensy is wired to is part of the profile name (UM982-DUAL COM1/COM2/COM3 ...): every one has its own default and custom file.
  var PROFILES = [];
  [['um982_dual', 'UM982-DUAL'], ['um982_single', 'UM982-SINGLE'], ['um980_single', 'UM980-SINGLE'], ['um980_dual_position', 'UM980 dual: position receiver'], ['um980_dual_heading', 'UM980 dual: heading receiver']].forEach(function (f) {
    [1, 2, 3].forEach(function (n) { PROFILES.push([f[0] + '_com' + n, f[1] + ' COM' + n]); });
  });
  // Steg 72: Septentrio mosaic-G5 P3H (two serial ports: COM1 and COM2)
  // Steg 91: the standard mosaic lists first; the diagnostic lists (Steg 82-86) are shown only in Advanced mode (see isAdvancedId)
  [1, 2].forEach(function (n) { PROFILES.push(['mosaic_dual_com' + n, 'mosaic-G5 P3H DUAL COM' + n]); });
  [1, 2].forEach(function (n) { PROFILES.push(['mosaic_single_com' + n, 'mosaic-G5 P3H SINGLE COM' + n]); });
  [1, 2].forEach(function (n) { PROFILES.push(['mosaic_dual_ff_com' + n, 'mosaic-G5 P3H DUAL Float+Fixed (with reset) COM' + n]); });   // Steg 82
  [1, 2].forEach(function (n) { PROFILES.push(['mosaic_dual_diag_com' + n, 'mosaic-G5 P3H DUAL diagnostic (Float+Fixed, +THS+HDT+ROT) COM' + n]); });
  [1, 2].forEach(function (n) { PROFILES.push(['mosaic_dual_diagbin_com' + n, 'mosaic-G5 P3H DUAL diagnostic_binary (diagnostic + SBF blocks) COM' + n]); });
  [1, 2].forEach(function (n) { PROFILES.push(['mosaic_dual_safe_com' + n, 'mosaic-G5 P3H DUAL safe (no reset, diagnostic_binary settings) COM' + n]); });   // Steg 86
  PROFILES.push(['f9p_single', 'u-blox F9P, single receiver'], ['f9p_dual_position', 'u-blox F9P, dual: position receiver (moving base)'], ['f9p_dual_heading', 'u-blox F9P, dual: heading receiver (rover)']);
  // Steg 65: which receiver is configured: 0 = master (position receiver), 1 = slave (heading receiver). Set with the two buttons under "AIO receiver configuration".
  // The slot choices themselves are made on the AIO tab. Master: every profile but the F9P heading one; slave: only the F9P heading profile (for now).
  var tgt = 0, tgtSent = -1, tgtAt = 0;
  var saved = [{ profile: null, baud: '0' }, { profile: null, baud: '0' }];
  // Steg 71: files saved with "Save as" (GET /api/receiver/saved: [{id, label, base}]); each one is a row after its profile ("UM982-DUAL COM2 - my file")
  var savedFiles = [];
  function baseId(id) { var i = (id || '').indexOf('~'); return i < 0 ? id : id.substr(0, i); }
  function isSavedId(id) { return (id || '').indexOf('~') >= 0; }
  // Steg 91: the choices above the file list: which receiver (UM982 / UM980 / F9P / mosaic), the receiver port (COM1-COM3) and Advanced mode. The list shows only the files of that
  // receiver and port; the files the user saved under their own names are always shown for the receiver (whatever the port). Kept equal to ReceiverFiles.Visible in the C# tool by hand.
  var RECEIVERS = [['UM982', 'UM982'], ['UM980', 'UM980'], ['F9P', 'u-blox F9P'], ['mosaic', 'mosaic-G5 P3H']];
  var advanced = false; try { advanced = localStorage.getItem('rxAdv') === '1'; } catch (e) { }
  var selRecv = el('select', { id: 'rxRecv' }, RECEIVERS.map(function (r) { return el('option', { value: r[0], text: r[1] }); }));
  var selPort = el('select', { id: 'rxPort' }, [1, 2, 3].map(function (n) { return el('option', { value: String(n), text: 'COM' + n }); }));   // Steg 68: the receiver port is chosen here (COM1-COM3); Find sets it
  var chkAdv = el('input', { type: 'checkbox', id: 'rxAdvanced' }); chkAdv.checked = advanced;
  function receiverOf(id) { var b = baseId(id); return b.indexOf('um982') === 0 ? 'UM982' : b.indexOf('um980') === 0 ? 'UM980' : b.indexOf('mosaic') === 0 ? 'mosaic' : 'F9P'; }
  function isAdvancedId(id) { return /^mosaic_dual_(ff|diag|diagbin|safe)_/.test(baseId(id)); }
  function portOfId(id) { var m = /_com([123])$/.exec(baseId(id)); return m ? +m[1] : 0; }
  function listFor(n, recv) {
    if (recv === 'mosaic' && selPort.value === '3') selPort.value = '2';   // a mosaic has COM1 and COM2 only
    var out = [], port = +selPort.value;
    PROFILES.forEach(function (p) {
      var heading = p[0] === 'f9p_dual_heading' || p[0].indexOf('um980_dual_heading') === 0;
      if (heading !== (n === 1) || receiverOf(p[0]) !== recv) return;
      var pp = portOfId(p[0]);
      if ((!pp || pp === port) && (advanced || !isAdvancedId(p[0]))) out.push(p);
      savedFiles.forEach(function (sf) { if (sf.base === p[0]) out.push([sf.id, sf.label]); });   // saved files: always shown
    });
    return out;
  }
  function profilesFor(n) { return listFor(n, selRecv.value); }
  var selProfile = el('select', { id: 'rxProfile' }, []);
  function fillProfiles(n) {
    var keep = selProfile.value, list = listFor(n, selRecv.value);
    if (!list.length) for (var i = 0; i < RECEIVERS.length && !list.length; i++) { list = listFor(n, RECEIVERS[i][0]); if (list.length) selRecv.value = RECEIVERS[i][0]; }   // the slave has heading profiles for some receivers only
    while (selProfile.firstChild) selProfile.removeChild(selProfile.firstChild);
    list.forEach(function (p) { selProfile.appendChild(el('option', { value: p[0], text: p[1] })); });
    if (keep && Array.prototype.some.call(selProfile.options, function (o) { return o.value === keep; })) selProfile.value = keep;
    else { for (var k = 0; k < selProfile.options.length; k++) if (!isSavedId(selProfile.options[k].value)) { selProfile.selectedIndex = k; break; } }   // Steg 94: with nothing kept, a built-in list is chosen first: an own file of another port would move the port list away from the list shown
  }
  (function () {
    var spf = null; try { spf = localStorage.getItem('rxProfile2'); } catch (e) { }
    if (spf === 'um982') spf = 'um982_dual_com2'; if (spf === 'um982_single') spf = 'um982_single_com2';
    if (!spf) spf = 'um982_dual_com2';
    if (!isSavedId(spf) && isAdvancedId(spf) && !advanced) spf = spf.replace(/^mosaic_dual_(ff|diag|diagbin|safe)_/, 'mosaic_dual_');   // Steg 91: the diagnostic lists are Advanced only
    selRecv.value = receiverOf(spf); if (portOfId(spf)) selPort.value = String(portOfId(spf));
    fillProfiles(0);
    if (Array.prototype.some.call(selProfile.options, function (o) { return o.value === spf; })) selProfile.value = spf;
  })();
  var selUart = el('select', { id: 'rxUart' }, [el('option', { value: '1', text: 'UART1' }), el('option', { value: '2', text: 'UART2' })]);
  try { var su = localStorage.getItem('rxUart'); if (su) selUart.value = su; } catch (e) { }
  function isF9p() { return selProfile.value.indexOf('f9p') === 0; }
  function portName() { var m = /_com([123])$/.exec(baseId(selProfile.value)); return m ? 'COM' + m[1] : 'COM2'; }
  // Steg 72: a Septentrio mosaic: its own commands, and it answers an accepted command with "$R: <command>" and an invalid one with "$R? ...". The same run as for the UM982
  // otherwise (kept equal to ReceiverRunner.cs by hand).
  function isMosaic() { return selProfile.value.indexOf('mosaic') === 0; }
  function probeLine() { return isMosaic() ? 'getCOMSettings,all' : 'VERSION'; }
  function baudRe() { return isMosaic() ? new RegExp('^(?:setCOMSettings|scs)\\s*,\\s*' + portName() + '\\s*,\\s*baud(\\d+)', 'i') : new RegExp('^CONFIG ' + portName() + ' (\\d+)', 'i'); }
  function isResetLine(l) { return isMosaic() ? /^(?:exeResetReceiver|erst)\s*,\s*(?:Hard|Soft)\b/i.test(l) : /^FRESET$/i.test(l); }
  function isFactoryLine(l) { return !isMosaic() || /,\s*(?:Config|all)\b/i.test(l); }   // the reset that erases the settings: the COM ports are at 115200 afterwards
  function baudCmdText() { return isMosaic() ? 'setCOMSettings, ' + portName() + ', baud' + NORMAL_BAUD : 'CONFIG ' + portName() + ' ' + NORMAL_BAUD; }

  // ---- Steg 60: the baud rate between the Teensy and the receiver -----------------------------------------------------------------------
  // "Auto" = the normal 460800 first and a search if there is no answer. The Teensy's override lasts 2 minutes (firmware), then it is normal again.
  var selBaud = el('select', { id: 'rxBaud' }, ['Auto', '9600', '38400', '115200', '230400', '460800', '921600'].map(function (b) { return el('option', { value: b === 'Auto' ? '0' : b, text: b }); }));
  var bResetBaud = el('button', { type: 'button', class: 'secondary', id: 'rxResetBaud', text: 'Reset Teensy baud' });
  var lblBaudNow = el('span', { class: 'muted', id: 'rxBaudNow', text: 'Teensy talks to the receiver at ' + NORMAL_BAUD + ' baud (normal).' });
  var curBaud = NORMAL_BAUD;
  var BAUDS = [NORMAL_BAUD, 115200, 230400, 921600, 38400, 9600];
  function startBaud() { return parseInt(selBaud.value, 10) || 0; }
  function setBaud(b, cb) {   // cb (optional) after a short pause, so the Teensy has changed speed before the next line
    sendCmd('GNSSBAUD:' + (b === NORMAL_BAUD ? 0 : b));
    curBaud = b;
    lblBaudNow.textContent = 'Teensy talks to the receiver at ' + b + ' baud' + (b === NORMAL_BAUD ? ' (normal).' : ' (back to normal within 2 minutes).');
    if (cb) setTimeout(cb, 150);
  }
  function applyStartBaud(cb) { var sb = startBaud(); if (sb && sb !== curBaud) setBaud(sb, cb); else cb(); }
  function echoed(lines) { return (lines || []).some(function (t) { return /^\$(R[:!]|TE)/.test(t); }); }   // Steg 86: the receiver's own $R: echo (or a $TE restart line)
  function describeSend(res, lines) {
    var pr = (lines || []).some(function (t) { return /^(COM|USB|IP1)\d>$/.test(t); }) ? '; prompt seen (the receiver is listening)' : '';   // firmware kin44 passes the prompt on
    return describeSend0(res, lines) + pr;
  }
  function describeSend0(res, lines) {
    return res === 'ok' ? '$R: echo seen (command accepted)' : res === 'error' ? '$R? error seen (heard, not accepted)' : res === 'lines' ? (echoed(lines) ? '$R:/$TE seen' : 'only other lines (' + (lines || []).length + '), no echo of the command') : res === 'refused' ? 'REFUSED by the Teensy' : res === 'offline' ? 'no connection to the Teensy' : 'NOTHING came back';
  }
  // the mosaic escape sequence: ten S and Enter. A port set to "auto" that has seen RTCM is closed for commands until it gets this (ROSaic, PX4 and ArduPilot send it first). Harmless otherwise.
  function mosaicEscape(why, cb, ms) {
    logLine('!', 'escape sequence SSSSSSSSSS (' + why + ')', 'muted');
    sendLine('SSSSSSSSSS', ms || 1200, function (r, lines) { logLine('!', 'escape sequence answer: ' + describeSend(r, lines), 'muted'); wait(300, cb); });
  }
  function alive(res) { return res === 'ok' || res === 'lines' || res === 'error'; }
  function profileQ() { return '?profile=' + encodeURIComponent(selProfile.value); }

  var logBox = el('pre', { class: 'rxlog', tabindex: '0' });
  function logLine(prefix, text, cls) {
    rec(prefix + ' ' + text);
    var d = el('div', { text: prefix + ' ' + text }); if (cls) d.className = cls;
    logBox.appendChild(d);
    while (logBox.childNodes.length > 400) logBox.removeChild(logBox.firstChild);
    logBox.scrollTop = logBox.scrollHeight;
  }

  // a pending step: collects the lines that come back, finishes at the first answer or after a time out
  var pending = null;
  var gnssMode = -1, portOk = null;   // Steg 66: the Teensy's GNSS mode (PDIAG), and the receiver port a test message has been seen on this session
  function modeHint() {
    if (gnssMode <= 1) return '';
    return ' The Teensy\'s GNSS mode is ' + (gnssMode === 2 ? 'Single+IMU' : 'Dual') + '. Firmware older than kin40 only passes the receiver\'s answers on in mode UM982: update the firmware, or set the mode to UM982 while you configure.';
  }
  function sendTarget(force) {   // the Teensy forgets the target at a reboot: it is sent again when it is older than 20 s
    if (!force && tgtSent === tgt && Date.now() - tgtAt < 20000) return;
    sendCmd('GNSSTARGET:' + tgt); tgtSent = tgt; tgtAt = Date.now();
    if (typeof sendDiag === 'function') sendDiag(false);
  }
  function sendLine(line, waitMs, done) {
    sendTarget(false);
    var p = { lines: [], finished: false, refused: null, timer: null, extra: null };
    function finish(result) {
      if (p.finished) return;
      p.finished = true; clearTimeout(p.timer); clearTimeout(p.extra); if (pending === p) pending = null;
      done(result, p.lines);
    }
    p.finish = finish;
    // a query (CONFIG / MODE / VERSION): "$command,..,response: OK" comes FIRST and the data lines after it, so we are done when it has been quiet for 700 ms
    var mo = isMosaic();
    // Steg 76: a mosaic's get-command answers "$R: <cmd>" and then the data lines (firmware kin41 passes them on): wait until it has been quiet, like CONFIG / MODE
    var collect = mo ? /^(get|lst)/i.test(line.trim()) : /^(CONFIG|MODE|VERSION)$/i.test(line.trim());
    p.onLine = function (t) {
      p.lines.push(t);
      // Steg 72: a mosaic sends other "$" lines meanwhile (for instance $PSSN,HRP at 10 Hz): only its "$R" / "$TE" lines count as an answer
      if (mo) {
        if (/^\$R\?/.test(t)) { finish('error'); return; }
        if (/^\$R:/.test(t)) {
          p.ok = true;
          if (!collect) { finish('ok'); return; }
        }
        if (collect) {
          if (!/^\$(G|PSSN)/.test(t)) { clearTimeout(p.extra); p.extra = setTimeout(function () { finish(p.ok ? 'ok' : 'lines'); }, 700); }   // the data lines count; the receiver's own streams do not
        } else if (/^\$(R|TE)/.test(t) && p.extra === null) p.extra = setTimeout(function () { finish('lines'); }, 700);
        return;
      }
      if (/error|fail|invalid|unknown|not support/i.test(t) && /^\$command/i.test(t)) finish('error');
      else if (!collect && /^\$command/i.test(t) && /\bOK\b/i.test(t)) finish('ok');
      else if (collect) { clearTimeout(p.extra); p.extra = setTimeout(function () { finish('lines'); }, 700); }
      else if (p.extra === null) p.extra = setTimeout(function () { finish('lines'); }, 700);   // several lines without an OK line: 700 ms after the first
    };
    p.timer = setTimeout(function () { finish(p.ok ? 'ok' : (p.lines.length ? 'lines' : 'none')); }, waitMs);
    pending = p;
    if (!transport.send('gnss|' + line)) finish('offline');
  }
  // no answer: look for the baud rate the receiver answers VERSION at (the current one first). Two rounds, with a pause for a restarting receiver between.
  function recoverBaud(cb) {
    var start = curBaud, order = [start], round = 0, i = 0;
    BAUDS.forEach(function (b) { if (order.indexOf(b) < 0) order.push(b); });
    (function next() {
      if (stopFlag) { setBaud(start, function () { cb(false); }); return; }
      if (i >= order.length) {
        round++; i = 0;
        if (round >= 2) { setBaud(start, function () { cb(false); }); return; }
        say(lblRun, 'No answer at any baud rate. Waiting in case the receiver is restarting ...', 'warn');
        wait(6000, next); return;
      }
      var b = order[i++];
      function go() {
        if (isMosaic()) { mosaicEscape('at ' + b + ' baud', go2, 500); return; }   // Steg 88
        go2();
      }
      function go2() {
        say(lblRun, 'No answer. Trying ' + b + ' baud (' + (isMosaic() ? 'getCOMSettings' : 'VERSION') + ') ...', 'warn');
        sendLine(probeLine(), 1500, function (res) {
          if (alive(res)) { logLine('!', 'the receiver answers at ' + b + ' baud', 'strong'); cb(true); } else next();
        });
      }
      if (b !== curBaud) setBaud(b, go); else go();
    })();
  }
  // sendLine, and with no answer: look for the right baud rate and send the line again once
  function sendWithRecovery(line, waitMs, done) {
    sendLine(line, waitMs, function (res, lines) {
      if (res !== 'none') { done(res, lines); return; }
      // Steg 66: UDP has no acknowledgement, so one lost packet looks like "no receiver". The lines sent through here can be sent twice without harm.
      logLine('!', 'no answer, sending it once more', 'muted');
      sendLine(line, waitMs, function (res2, lines2) {
        if (res2 !== 'none') { done(res2, lines2); return; }
        recoverBaud(function (found) { if (!found) { done('none', lines2); return; } sendLine(line, waitMs, done); });
      });
    });
  }

  transport.on('gnss', function (m) {
    if (m.kind === 4) { capAdd(m.text); if (attLog) attLog.feed(m.text, new Date()); return; }   // Steg 87: raw capture lines are not receiver text answers; Steg 90: and the attitude log when it runs
    if (m.kind === 5 || (m.kind === 0 && /^TM171/.test(m.text || ''))) return;   // Steg 95: the TM171 tab's frames and notices are not receiver answers
    if (m.kind === 0) { logLine('!', m.text, /refused/i.test(m.text) ? 'bad' : 'muted'); if (pending && /refused/i.test(m.text)) pending.finish('refused'); }
    else if (m.kind === 2) logLine('>', m.text, 'strong');
    else { logLine('<', m.text); if (pending) pending.onLine(m.text); }
  });
  transport.on('ack', function (m) {
    if (m.cmd && m.cmd.indexOf('GNSSTX:') === 0 && !m.ok) { logLine('!', 'not sent: ' + m.msg, 'bad'); if (pending) pending.finish('refused'); }
  });

  // ---- one line / queries ----------------------------------------------------------------------------------------------------------------
  var txt = el('input', { type: 'text', placeholder: 'a receiver command, e.g. CONFIG COM2 460800', autocomplete: 'off', spellcheck: 'false' });
  txt.style.minWidth = '22em';
  var bSend = el('button', { type: 'button', text: 'Send' });
  function manual(line) {
    if (!line) return;
    applyStartBaud(function () {
      sendWithRecovery(line, 3000, function (res) {
        if (res === 'none') { say(lblRun, 'No answer from the receiver at any baud rate. Check the cable and that the receiver is powered.' + modeHint(), 'bad'); return; }
        if (curBaud !== NORMAL_BAUD) say(lblRun, 'The Teensy now talks to the receiver at ' + curBaud + ' baud. It goes back to ' + NORMAL_BAUD + ' by itself after 2 minutes, or press "Reset Teensy baud".', 'warn');
      });
    });
  }
  bSend.addEventListener('click', function () { manual(txt.value.trim()); txt.value = ''; });
  txt.addEventListener('keydown', function (e) { if (e.key === 'Enter') bSend.click(); });
  // Steg 86: the mosaic link test: a fixed set of commands, each of which must be answered; everything goes to the transcript, which is downloaded as a text file. Nothing is changed in the receiver.
  var bLink = el('button', { type: 'button', class: 'secondary', text: 'Link test (mosaic)' });
  var bSaveTr = el('button', { type: 'button', class: 'secondary', text: 'Save transcript' });
  // Steg 90: attitude log. Mirror of ReceiverRunner.RunAttitudeLog: the raw capture (GNSSCAP, firmware kin45+) is decoded at once (attitude-log.js = AttitudeLog.cs) and ten minutes become a small text file:
  // the summary on top and one CSV row per HRP / AttEuler / AuxAntPositions / GGA item. Nothing is sent to the receiver. window.TT_ATT_SECONDS (a test hook) shortens it.
  var bAtt = el('button', { type: 'button', class: 'secondary', text: 'Attitude log (10 min)' });
  var attLog = null;
  function clock2(sec) { return Math.floor(sec / 60) + ':' + (sec % 60 < 10 ? '0' : '') + (sec % 60); }
  function runAttitudeLog() {
    if (running || !isMosaic()) return;
    var seconds = (typeof window.TT_ATT_SECONDS === 'number' && window.TT_ATT_SECONDS >= 10) ? window.TT_ATT_SECONDS : 600;
    var log = new AttitudeLog(), sec = 0, noData = false, name = 'attitude_log_' + stamp() + '.txt';
    busy(true); stopFlag = false; say(lblVer, '', '');
    rec('=== attitude log, ' + seconds + ' s, Teensy baud ' + curBaud + ' ===');
    attLog = log; sendCmd('GNSSCAP:1');
    (function tick() {
      if (stopFlag || sec >= seconds) { finish(); return; }
      wait(1000, function () {
        sec++;
        if (sec % 3 === 0) sendCmd('GNSSCAP:1');   // the Teensy switches the capture off after 10 s without the repeat
        if (sec === 15 && log.rawBytes === 0) { noData = true; finish(); return; }
        if (sec % 5 === 0 || sec === 2) say(lblRun, 'Attitude log ' + clock2(sec) + ' of ' + clock2(seconds) + ': ' + log.liveStatus(), 'muted');
        tick();
      });
    })();
    function finish() {
      attLog = null; sendCmd('GNSSCAP:0');
      rec('attitude log ended after ' + sec + ' s: ' + log.rowCount() + ' rows');
      var stopped = stopFlag;
      busy(false);
      if (noData) { say(lblRun, 'Attitude log: no data from the receiver after 15 s. The Teensy firmware may be older than kin45, or the receiver sends nothing on this port. Nothing was saved.', 'bad'); return; }
      if (log.rowCount() > 0) downloadText(name, log.fileText());
      say(lblRun, (stopped ? 'Attitude log stopped after ' + clock2(sec) + '.' : 'Attitude log finished.') + (log.rowCount() > 0 ? ' The file ' + name + ' was downloaded: send it.' : ''), log.rowCount() > 0 ? 'ok' : 'warn');
      say(lblVer, log.summary().replace(/# ?/g, '').replace(/\s+$/, ''), log.fixedPercent() >= 95 && log.hrpN > 0 ? 'ok' : 'warn'); lblVer.style.whiteSpace = 'pre-wrap';
    }
  }
  bAtt.addEventListener('click', runAttitudeLog);
  function linkTest() {
    if (running || !isMosaic()) return;
    var port = portName(), table = [], nOk = 0, nTot = 0, rep = 0;
    busy(true); stopFlag = false; say(lblVer, '', '');
    rec('=== mosaic link test, port ' + port + ', Teensy baud ' + curBaud + ' ==='); rec('Note: say in the report if corrections (NTRIP/radio) were arriving during this test.');
    function good(r, lines) { return r === 'ok' || (r === 'lines' && echoed(lines)); }
    function step(label, line, wait2, cb) {
      if (stopFlag) { cb(); return; }
      say(lblRun, 'Link test: ' + label + ' (' + line + ')', 'muted');
      sendLine(line, wait2, function (r, lines) {
        nTot++; var g = line === 'notACommand' ? r === 'error' : good(r, lines); if (g) nOk++;
        table.push((g ? 'ANSWERED  ' : r === 'error' ? 'ERROR     ' : r === 'lines' ? 'NO ECHO   ' : 'NOTHING    ') + label + '  [' + line + ']  -> ' + describeSend(r, lines));
        wait(250, cb);
      });
    }
    function finish() {
      var out = 'Link test (' + port + '): ' + nOk + ' of ' + nTot + ' commands answered with the receiver\'s $R: echo.\n' + table.join('\n') + '\nThe transcript is downloaded as a text file: send it to the developer. If "NOTHING" appears for commands that work later, or only after the escape sequence, say so: that is the clue.';
      rec('=== result ==='); table.forEach(function (t) { rec(t); });
      busy(false); say(lblRun, 'Link test finished.', 'muted'); say(lblVer, out, nOk === nTot ? 'ok' : 'warn'); lblVer.style.whiteSpace = 'pre-wrap';
      finishCapture('mosaic_linktest_' + stamp() + '.txt', 'mosaic link test');
    }
    var seq = [
      function (cb) { step('bare probe', 'getCOMSettings, ' + port, 3000, cb); },
      function (cb) { step('data in/out', 'getDataInOut, ' + port, 3000, cb); },
      function (cb) { step('current user', 'lstCurrentUser', 3000, cb); },
      function (cb) { step('default access', 'getDefaultAccessLevel', 3000, cb); },
      function (cb) { step('a wrong command (must give $R?)', 'notACommand', 2500, cb); },
      function (cb) {
        rec('--- round 2: five repeats of one command (lost packets?) ---');
        var k = 0;
        (function again() {
          if (k >= 5 || stopFlag) { table.push((rep === 5 ? 'ANSWERED  ' : 'PARTLY    ') + 'five repeats  ' + rep + ' of 5 answered'); cb(); return; }
          k++; sendLine('getCOMSettings, ' + port, 2500, function (r, lines) { if (good(r, lines)) rep++; wait(200, again); });
        })();
      },
      function (cb) { rec('--- round 3: after the escape sequence ---'); mosaicEscape('link test', cb); },
      function (cb) { step('after escape: COM settings', 'getCOMSettings, ' + port, 3000, cb); },
      function (cb) { step('after escape: data in/out', 'getDataInOut, ' + port, 3000, cb); },
      function (cb) { step('after escape: capabilities', 'getReceiverCapabilities', 4000, cb); },
      function (cb) { step('after escape: interface', 'getReceiverInterface', 3000, cb); }
    ];
    (function go(n) { if (n >= seq.length) { finish(); return; } seq[n](function () { go(n + 1); }); })(0);
    var firstProbe = function () { rec('--- round 1: read commands without the escape sequence ---'); };
    firstProbe();
  }
  bLink.addEventListener('click', function () { if (running) return; transcript.length = 0; startCapture(); applyStartBaud(function () {
    sendWithRecovery(probeLine(), 1500, function (r, lines) {
      rec('first probe: ' + describeSend(r, lines) + ' at ' + curBaud + ' baud');
      if (!alive(r)) { say(lblRun, 'Link test: no answer at any baud rate. The transcript and capture are downloaded as a text file: send it.', 'bad'); finishCapture('mosaic_linktest_' + stamp() + '.txt', 'mosaic link test'); return; }
      linkTest();
    });
  }); });
  bSaveTr.addEventListener('click', function () { saveTranscript('receiver_session_' + stamp() + '.txt', 'receiver session'); say(lblFile, 'The transcript was downloaded as a text file.', 'ok'); });
  function qBtn(name) { var b = el('button', { type: 'button', class: 'secondary', text: name }); b.addEventListener('click', function () { manual(name); }); return b; }

  // ---- settings files (Steg 55) --------------------------------------------------------------------------------------------------------
  // The host keeps UM982_dual_default.txt, UM982_dual_custom.txt (and the same for UM980_UM982_single and the F9P profiles) in Documents\TeensyTool. The buttons read the file when pressed, so what
  // was saved in the editor is what is sent. 'area' is only the fall-back editor (for a host that cannot open an editor here).
  var area = el('textarea', { rows: '14', spellcheck: 'false' });
  area.style.width = '100%'; area.style.fontFamily = 'monospace';
  var lblFile = el('div', { id: 'rxFile', class: 'line muted' }); lblFile.hidden = true;
  var info = { dir: '', hasCustom: false };
  function getJson(url, opt, cb) {
    fetch(url, opt).then(function (r) { return r.json(); }).then(cb, function (e) { cb({ ok: false, error: String(e) }); });
  }
  function loadInfo(cb) {
    getJson('/api/receiver/files' + profileQ(), null, function (m) {
      info.path = m.path || '';
      lblWhere.textContent = m.path ? 'File: ' + m.path + (isSavedId(selProfile.value) ? '   (your own file: Customize selected, Save, Save as…)' : '   (default list: written by the program, read-only, never changed here)') : '';
      info.dir = m.dir || ''; info.hasCustom = !!m.hasCustom; info.defaultText = m.defaultText; info.customText = m.customText; info.experimentalText = m.experimentalText;
      bExp.disabled = running || !m.experimentalText;
      if (m.ok === false) say(lblFile, 'Could not read/write the settings folder ' + info.dir + ': ' + m.error + '. The built-in default is used.', 'warn');
      else say(lblFile, 'Settings files: ' + info.dir, 'muted');
      if (cb) cb(m);
    });
  }
  var lblWhere = el('div', { id: 'rxWhere', class: 'line muted' });   // Steg 97: where the selected file is, and what kind it is
  var bDefault = el('button', { type: 'button', id: 'rxLoad', text: 'Load selected' });   // Steg 97: one name for every choice in the list (default or own file)
  var bEdit = el('button', { type: 'button', class: 'secondary', id: 'rxCustomize', text: 'Customize selected' });   // Steg 97 (Steg 94: was "Edit settings"): opens the selected file in the box; loads nothing
  var bCustom = el('button', { type: 'button', text: 'Load customized' }); bCustom.hidden = true;   // Steg 94: gone: own files are named files, loaded with the main button (the object stays so old references do not break)
  var bExp = el('button', { type: 'button', class: 'secondary', text: 'Load experimental' });
  var bVerify = el('button', { type: 'button', class: 'secondary', text: 'Verify only' });
  var bFind = el('button', { type: 'button', id: 'rxFind', text: 'Find your com port' });
  // Steg 68: the receiver port is chosen here (COM1-COM3); it is the port part of the profile below. Find sets it.
  var lblFind = el('span', { class: 'line muted', id: 'rxFindRes', style: 'margin-left:10px' });   // Steg 68: the answer of Find sits right next to the button
  var bStop = el('button', { type: 'button', class: 'secondary', text: 'Stop' });
  var lblRun = el('div', { id: 'rxRun', class: 'line muted' }); lblRun.hidden = true;
  var lblVer = el('div', { id: 'rxVer', class: 'line' }); lblVer.hidden = true; lblVer.style.whiteSpace = 'pre-wrap'; lblVer.style.fontFamily = 'monospace';
  var running = false, stopFlag = false;
  function busy(b) { running = b; if (typeof showSlots === 'function') showSlots(); bResetBaud.disabled = b; selBaud.disabled = b; bDefault.disabled = b; bVerify.disabled = b; bLink.disabled = b; bAtt.disabled = b; bFind.disabled = b; selPort.disabled = b; selRecv.disabled = b; chkAdv.disabled = b; bExp.disabled = b || !info.experimentalText; editShow(); }
  var lastText = null;   // the text that was last sent: "Verify only" checks against it

  // fall-back editor (collapsed)
  var det = el('details');
  var bSaveArea = el('button', { type: 'button', class: 'secondary', id: 'rxSave', text: 'Save' });
  var bSaveNew = el('button', { type: 'button', class: 'secondary', id: 'rxSaveAs', text: 'Save as…' });   // Steg 97: keeps the text in the box as a new file with a name of your own
  var lblEdit = el('div', { id: 'rxEditing', class: 'line' });   // Steg 97: which file the box belongs to, and whether it has unsaved changes
  // Steg 97: what the box holds. editId = the own file it was opened from ('' = a copy of the default list, not saved yet), editBase = the profile the file belongs to.
  var edit = { open: false, id: '', base: '', label: '', dirty: false };
  var bSaveAs = el('button', { type: 'button', class: 'secondary', id: 'rxImport', text: 'Import .txt' });   // Steg 94: was "Save as ...": copies a settings file of your own into the settings folder under a name of its own; it joins the list
  var fileIn = el('input', { type: 'file', id: 'rxImportFile', accept: '.txt,text/plain' }); fileIn.hidden = true;
  var bOpenEd = el('button', { type: 'button', class: 'secondary', id: 'rxOpenEditor', text: 'Open in text editor' });
  var bFromDef = el('button', { type: 'button', class: 'secondary', text: 'Fill with default' });
  var bFromCust = el('button', { type: 'button', class: 'secondary', text: 'Reload file' });
  det.appendChild(el('summary', { text: 'Edit settings here' }));
  det.appendChild(el('div', { class: 'line muted', text: 'The box edits the file chosen with "Customize selected". A default list is never changed: a copy of it can only be kept with "Save as…" under a name of your own. For an own file "Save" overwrites it and "Save as…" makes another one. "Reload file" shows the file as it is on disk. Nothing in the box is sent to the receiver: "Load selected" sends the chosen file as it is saved.' }));
  det.appendChild(lblEdit);
  det.appendChild(area);
  det.appendChild(el('div', { class: 'line' }, [bFromDef, document.createTextNode(' '), bFromCust, document.createTextNode(' '), bSaveArea, document.createTextNode(' '), bSaveNew, document.createTextNode(' '), bOpenEd]));
  // Steg 97: the state line and the buttons follow what the box holds
  function editShow() {
    prevProfile = selProfile.value;   // the guard must remember a choice made by the program too (Save as selects the new file)
    var own = !!edit.id;
    lblEdit.textContent = !edit.open ? 'Nothing is open: press "Customize selected" to edit the file chosen in the list.'
      : (own ? 'Editing your own file "' + edit.label + '".' : 'Editing a copy of the default list "' + edit.label + '" - not saved yet. Only "Save as…" keeps it.') + (edit.dirty ? '  ● changed, not saved' : '');
    lblEdit.className = 'line' + (edit.dirty ? ' warn' : ' muted');
    bSaveArea.disabled = !(edit.open && own) || running;
    bSaveNew.disabled = !edit.open || running;
    bFromCust.disabled = !edit.open;
    bFromDef.disabled = !edit.open;
    bOpenEd.disabled = !(edit.open && own) || running;   // the default file itself is never opened in an editor
  }
  editShow();
  area.addEventListener('input', function () { if (edit.open) { edit.dirty = true; editShow(); } });
  function setEdit(open, id, base, label, text) {
    edit.open = open; edit.id = id; edit.base = base; edit.label = label; edit.dirty = false;
    if (text !== null && text !== undefined) area.value = text;
    editShow();
  }
  function discardOk() { return !edit.dirty || window.confirm('The box has changes that are not saved. Discard them?'); }
  bFromDef.addEventListener('click', function () {
    if (!edit.open) return;
    getJson('/api/receiver/files?profile=' + encodeURIComponent(edit.base), null, function (m) { area.value = m.defaultText || ''; edit.dirty = true; editShow(); });
  });
  bFromCust.addEventListener('click', function () {
    if (!edit.open) return;
    if (!edit.id) { getJson('/api/receiver/files?profile=' + encodeURIComponent(edit.base), null, function (m) { area.value = m.defaultText || ''; edit.dirty = false; editShow(); }); return; }
    getJson('/api/receiver/edit?profile=' + encodeURIComponent(edit.id), { method: 'POST' }, function (m) { if (m.ok) { area.value = m.customText || ''; edit.dirty = false; editShow(); } else say(lblRun, 'Could not read the file: ' + m.error, 'bad'); });
  });
  bSaveArea.addEventListener('click', function () {
    if (!edit.open || !edit.id) { say(lblFile, 'A default list is never changed. Use "Save as…" to keep the text under a name of your own.', 'warn'); return; }
    getJson('/api/receiver/custom?profile=' + encodeURIComponent(edit.id), { method: 'POST', headers: { 'Content-Type': 'text/plain' }, body: area.value }, function (m) {
      say(lblFile, m.ok ? 'Saved ' + m.path : 'Could not save: ' + m.error, m.ok ? 'ok' : 'bad');
      if (m.ok) { edit.dirty = false; editShow(); }
    });
  });
  // Save as…: asks for a name; the host refuses the default list's name and reserved words; an own file of that name is overwritten only after a question
  bSaveNew.addEventListener('click', function () {
    if (!edit.open || running) return;
    var base = (selProfile.options[selProfile.selectedIndex] || {}).text || 'my settings';
    var name = window.prompt('Save as: the name of your own file (letters, digits, space, - and _; not the name of a default list):', edit.id ? edit.label + ' copy' : base + ' mine');
    if (name === null) return;
    name = name.trim();
    if (!name) { say(lblRun, 'No name given: nothing saved.', 'warn'); return; }
    saveNamed(name, false);
  });
  function saveNamed(name, overwrite) {
    getJson('/api/receiver/saveas?profile=' + encodeURIComponent(edit.id || edit.base) + '&name=' + encodeURIComponent(name) + (overwrite ? '&overwrite=1' : ''), { method: 'POST', headers: { 'Content-Type': 'text/plain' }, body: area.value }, function (m) {
      if (!m.ok) {
        if (!overwrite && /already exists/.test(m.error || '') && window.confirm('A file named "' + name + '" already exists. Overwrite it with the text in the box?')) { saveNamed(name, true); return; }
        say(lblRun, m.error, 'bad'); return;
      }
      loadSaved(function () {
        edit.dirty = false; var keepText = area.value;
        fillProfiles(tgt); selProfile.value = m.id; selProfile.dispatchEvent(new Event('change'));
        setEdit(true, m.id, baseId(m.id), m.label, keepText);
        say(lblRun, 'Saved as ' + m.path + '. It is in the list above ("' + m.label + '") and chosen: "Load selected" sends it.', 'ok');
      });
    });
  }

  function loadSaved(cb) { getJson('/api/receiver/saved', null, function (m) { savedFiles = (m && m.ok && m.items) ? m.items : []; if (cb) cb(); }); }
  // Steg 94: makes an own file for the chosen list with the given text. The host refuses a name that is the default list's name (or a reserved word) and a name that exists.
  function createOwn(name, text, done) {
    getJson('/api/receiver/saveas?profile=' + encodeURIComponent(selProfile.value) + '&name=' + encodeURIComponent(name), { method: 'POST', headers: { 'Content-Type': 'text/plain' }, body: text }, function (m) {
      if (!m.ok) { say(lblRun, m.error, 'bad'); return; }
      loadSaved(function () { fillProfiles(tgt); selProfile.value = m.id; selProfile.dispatchEvent(new Event('change')); done(m); });
    });
  }
  // Import .txt: a settings file of your own is copied into the settings folder under a name you choose, and shows in the list
  bSaveAs.addEventListener('click', function () { if (running) return; fileIn.value = ''; fileIn.click(); });
  fileIn.addEventListener('change', function () {
    var f = fileIn.files && fileIn.files[0]; if (!f) return;
    var rd = new FileReader();
    rd.onload = function () {
      var guess = f.name.replace(/\.[^.]*$/, '').replace(/[^A-Za-z0-9 _-]/g, ' ').replace(/\s+/g, ' ').trim().slice(0, 40);
      var name = window.prompt('Import: the name of the file in the list (letters, digits, space, - and _; not the name of the default list):', guess);
      if (name === null) return;
      name = name.trim();
      if (!name) { say(lblRun, 'No name given: nothing imported.', 'warn'); return; }
      createOwn(name, String(rd.result), function (m) { say(lblRun, 'Imported ' + f.name + ' as ' + m.path + '. It is in the list of receivers above ("' + m.label + '"): "Load selected" sends it.', 'ok'); });
    };
    rd.readAsText(f);
  });
  bOpenEd.addEventListener('click', function () {
    getJson('/api/receiver/edit' + profileQ() + '&open=1', { method: 'POST' }, function (m) {
      if (!m.ok) { say(lblRun, 'Could not prepare the file: ' + m.error, 'bad'); return; }
      say(lblRun, m.opened ? 'Opened ' + m.path + ' in your text editor. Save and close it, then press "Reload file" so the box shows the new text.' : 'No text editor could be opened on this computer. The file is ' + m.path + ' (edit it there) or edit it in the box.', m.opened ? 'ok' : 'warn');
    });
  });
  bDefault.addEventListener('click', function () { loadInfo(function (m) { runList(m.defaultText); }); });
  bExp.addEventListener('click', function () {
    loadInfo(function (m) {
      if (!m.experimentalText) { say(lblRun, 'This profile has no experimental file.', 'warn'); return; }
      // Steg 94: no warning popup here any more (the experimental list is started directly)
      runList(m.experimentalText);
    });
  });
  bCustom.addEventListener('click', function () {
    loadInfo(function (m) {
      if (!m.hasCustom) { say(lblRun, 'There is no customized file yet. Press "Edit settings" first.', 'warn'); return; }
      runList(m.customText);
    });
  });
  // Customize selected (Steg 97): opens the file that is chosen in the list in the box. Nothing is loaded into the receiver and nothing is created on disk.
  //   a default list: the box holds a copy; only "Save as…" can keep it (the default itself is never written)
  //   an own file:    the box holds the file; "Save" overwrites it, "Save as…" makes another
  bEdit.addEventListener('click', function () {
    if (running) return;
    if (!discardOk()) return;
    var id = selProfile.value, label = (selProfile.options[selProfile.selectedIndex] || {}).text || '';
    if (isSavedId(id)) {
      getJson('/api/receiver/edit?profile=' + encodeURIComponent(id), { method: 'POST' }, function (m) {
        if (!m.ok) { say(lblRun, 'Could not open the file: ' + m.error, 'bad'); return; }
        setEdit(true, id, baseId(id), label, m.customText || '');
        det.open = true;
        say(lblRun, 'Your own file is open in the box below (file: ' + m.path + '). "Save" overwrites it, "Save as…" makes another file. Nothing was loaded into the receiver.', 'ok');
        try { det.scrollIntoView({ block: 'nearest' }); } catch (e) { }
      });
      return;
    }
    getJson('/api/receiver/files' + profileQ(), null, function (m) {
      if (!m.ok) { say(lblRun, 'Could not read the default list: ' + m.error, 'bad'); return; }
      setEdit(true, '', id, label, m.defaultText || '');
      det.open = true;
      say(lblRun, 'A copy of the default list is open in the box below. The default list is never changed: press "Save as…" to keep your changes under a name of your own. Nothing was loaded into the receiver.', 'ok');
      try { det.scrollIntoView({ block: 'nearest' }); } catch (e) { }
    });
  });

  // lines of the list: blank and // comment lines are skipped (Steg 64: the port is baked into the profile's file, nothing is replaced)
  function steps(text) {
    var out = [];
    (text || '').split(/\r?\n/).forEach(function (raw) {
      var t = raw.replace(/\s+/g, ' ').trim();
      if (!t || t.indexOf('//') === 0 || t.indexOf('*') === 0 || t.indexOf('#') === 0) return;
      out.push(t);
    });
    return out;
  }
  function wait(ms, fn) { setTimeout(fn, ms); }

  // the baud rate the list leaves the chosen port at (the last CONFIG <port> <baud>), or 0 if it does not set it
  function listBaud(list) {
    var b = 0, re = baudRe();
    list.forEach(function (l) { var m = re.exec(l); if (m) b = parseInt(m[1], 10); });
    return b;
  }

  function runList(text) {
    if (running) return;
    if (isF9p()) { runF9p(text); return; }
    var list = steps(text);
    if (!list.length) { say(lblRun, 'The list is empty.', 'warn'); return; }
    var hasReset = list.some(function (l) { return isResetLine(l) && isFactoryLine(l); });
    var mo = isMosaic(), lastBaud = 0;   // lastBaud: the baud rate the list has set so far (a restart without erasing comes back at it)
    var fb = listBaud(list);
    if (fb && fb !== NORMAL_BAUD) { say(lblRun, 'The list sets ' + portName() + ' to ' + fb + ' baud, but the Teensy talks to the receiver at ' + NORMAL_BAUD + '. The connection would be lost. Change the list to ' + NORMAL_BAUD + '.', 'bad'); return; }
    // Steg 66: the receiver port is part of the profile, but nothing says the cable is on that port: a test message must come through on it first
    var goCheck = function () { checkPortBeforeRun(portName(), function (portGo) { if (!portGo) return; startList(); }); };
    if (mo) transcript.length = 0;   // Steg 88: one upload = one transcript
    if (mo) { busy(true); applyStartBaud(function () { mosaicEscape('before the port check', function () { busy(false); goCheck(); }); }); } else goCheck();   // Steg 86: a port closed for commands would fail the port check
    function startList() {
    // Steg 94: no confirm popups when a list is sent to the receiver (reset warning and 'Send N commands'): the Load button starts it. Steering must still be off.
    busy(true); stopFlag = false; lastText = text;
    if (mo && advanced) startCapture();   // Steg 91: only in Advanced mode. Steg 87: raw capture of the whole upload, downloaded with the transcript as mosaic_upload_*.txt
    var resetSent = false;
    say(lblVer, '', '');
    logLine('=', '--- sending the list (' + list.length + ' lines, port ' + portName() + ') ---', 'strong');
    var i = 0;
    function next() {
      if (stopFlag) { end('Stopped by you.', 'warn'); return; }
      if (i >= list.length) {
        if (curBaud !== NORMAL_BAUD) {
          setBaud(NORMAL_BAUD, function () { end('The list ended with the receiver at another baud rate than the Teensy\'s ' + NORMAL_BAUD + '. The Teensy cannot talk to the receiver in normal operation. Add "' + baudCmdText() + '" to the list.', 'bad'); });
          return;
        }
        end('All ' + list.length + ' lines sent. Verifying ...', 'ok'); wait(800, function () { verify(true); }); return;
      }
      var line = list[i++];
      say(lblRun, 'Step ' + i + ' of ' + list.length + ': ' + line, 'muted');
      var isReset = isResetLine(line);
      var mBaud = baudRe().exec(line);
      if (isReset) {
        // FRESET may or may not be answered (the receiver restarts at once), so a missing answer is no error. Instead: go to 115200, wait, and
        // check that the receiver answers there. If it answers somewhere else, the FRESET did not reach it: send it again there.
        // Steg 72 (mosaic): "Hard, Config" = factory settings, the COM ports come back at 115200. A restart that keeps the settings ("Hard, none") comes back at the
        // baud rate the list set before it (or the present one).
        var factory = isFactoryLine(line), eb = factory ? 115200 : (lastBaud || curBaud);
        var attempt = 0;
        (function tryReset() {
          sendLine(line, 1500, function (rr, rlines) {
            if (rr === 'refused' || rr === 'offline') { end('Stopped: the line was not sent (' + rr + ').', 'bad'); return; }
            var proceed = function () {
            if (factory) resetSent = true;
            setBaud(eb, function () {
              say(lblRun, (mo ? 'Reset' : 'FRESET') + ' sent, waiting for the receiver to restart ...', 'muted');
              wait(mo ? 9000 : 6000, function () {
                if (stopFlag) { end('Stopped by you.', 'warn'); return; }
                sendLine(probeLine(), 1500, function (rv) {
                  var afterRestart = function () { if (mo) mosaicEscape('after the restart', next); else next(); };
                  if (alive(rv) && curBaud === eb) { afterRestart(); return; }   // reset and answering at the expected baud
                  recoverBaud(function (found) {
                    if (!found || curBaud === eb || ++attempt >= 2) { afterRestart(); return; }   // nothing answers: the next line reports it
                    logLine('!', 'the receiver is at ' + curBaud + ' baud, so the reset did not reach it; sending it again', 'muted');
                    tryReset();
                  });
                });
              });
            });
            };
            // Steg 86 (mosaic): a reset the receiver did not echo ($R: or $TE) most likely never reached it (the Teensy may be at another baud rate than the receiver): look for the receiver, open the port and send it once more
            if (mo && !echoed(rlines)) {
              logLine('!', 'no "$R:" or "$TE" answer to the reset: looking for the receiver\'s baud rate and sending it again', 'muted');
              recoverBaud(function (found) {
                if (!found) { end('Stopped at step ' + i + ': the receiver answers nothing at any baud rate tried, so the reset did not reach it. Use the link test (Single commands).', 'bad'); return; }
                mosaicEscape('before the reset is sent again', function () {
                  sendLine(line, 1500, function (rr2, rl2) {
                    if (rr2 === 'refused' || rr2 === 'offline') { end('Stopped: the line was not sent (' + rr2 + ').', 'bad'); return; }
                    if (!echoed(rl2)) { end('Stopped at step ' + i + ': the receiver is listening (it answers at ' + curBaud + ' baud) but gave no "$R:" or "$TE" answer to "' + line + '", so the reset probably did not reach it. The Teensy\'s baud rate was not changed. Use the link test (Single commands).', 'bad'); return; }
                    proceed();
                  });
                });
              });
              return;
            }
            proceed();
          });
        })();
        return;
      }
      if (mBaud) {
        // The receiver changes speed at once, so its OK comes at the new baud rate (or not at all): no answer is normal here.
        // Go to the new baud rate and check that the receiver answers there; if it answers elsewhere the line did not take: send it again.
        var nb = parseInt(mBaud[1], 10);
        sendLine(line, 1500, function (rb, blines) {
          if (rb === 'refused' || rb === 'offline') { end('Stopped: the line was not sent (' + rb + ').', 'bad'); return; }
          if (rb === 'error') { end('Stopped at step ' + i + ': the receiver answered with an error to "' + line + '".', 'bad'); return; }
          // Steg 88: the mosaic changes baud at once and answers at the NEW baud rate, so no "$R:" at the old rate is normal
          lastBaud = nb;
          setBaud(nb, function () {
            wait(500, function () {
              sendLine(probeLine(), 1500, function (rv) {
                if (alive(rv)) { wait(250, next); return; }
                recoverBaud(function (found) {
                  if (!found) { end('Stopped at step ' + i + ': after "' + line + '" the receiver does not answer at any baud rate tried.', 'bad'); return; }
                  if (curBaud === nb) { wait(250, next); return; }
                  logLine('!', 'the receiver is at ' + curBaud + ' baud, so "' + line + '" did not take; sending it again', 'muted');
                  sendLine(line, 1500, function () {
                    setBaud(nb, function () {
                      wait(500, function () {
                        sendLine(probeLine(), 1500, function (rv2) {
                          if (alive(rv2)) wait(250, next); else end('Stopped at step ' + i + ': the receiver does not answer at ' + nb + ' baud after "' + line + '".', 'bad');
                        });
                      });
                    });
                  });
                });
              });
            });
          });
        });
        return;
      }
      sendWithRecovery(line, 3000, function (res) {
        if (res === 'refused' || res === 'offline') { end('Stopped: the line was not sent (' + res + ').', 'bad'); return; }
        if (res === 'error') { end('Stopped at step ' + i + ': the receiver answered with an error to "' + line + '".', 'bad'); return; }
        if (res === 'none') { end('Stopped at step ' + i + ': no answer to "' + line + '", at any baud rate tried (' + BAUDS.join(', ') + '). Check the cable, the receiver port choice and that the receiver is powered.' + modeHint(), 'bad'); return; }
        if (mBaud) {   // the receiver's port changes speed: follow it
          setBaud(parseInt(mBaud[1], 10), function () { wait(700, next); });
          return;
        }
        wait(250, next);
      });
    }
    setBaud(startBaud() || NORMAL_BAUD, function () { if (mo) mosaicEscape('before the first command', next); else next(); });
    function end(msg, cls) {
      busy(false);
      if (resetSent && cls !== 'ok') msg += ' The receiver was reset (' + (mo ? 'exeResetReceiver' : 'FRESET') + ') and may send nothing until the list has been loaded again: switch steering OFF and press Load default again.';
      say(lblRun, msg, cls);
      if (mo && advanced) finishCapture('mosaic_upload_' + stamp() + '.txt', 'mosaic upload');
    }
    }   // startList
  }
  bStop.addEventListener('click', function () { stopFlag = true; });

  // ---- verify: CONFIG and MODE answers against the list -----------------------------------------------------------------------------------
  function norm(s) { return s.replace(/\s+/g, ' ').trim().toUpperCase(); }
  function sameTokens(exp, act) {   // the actual line may continue after the expected tokens; numbers are compared as numbers
    var e = norm(exp).split(' '), a = norm(act).split(' ');
    if (a.length < e.length) return false;
    for (var k = 0; k < e.length; k++) {
      if (e[k] === a[k]) continue;
      var x = parseFloat(e[k]), y = parseFloat(a[k]);
      if (!isNaN(x) && !isNaN(y) && x === y) continue;
      return false;
    }
    return true;
  }
  // ---- Steg 64: Find = which receiver port (COM1/2/3) is the Teensy wired to? The receiver is asked for a message on COM1, then COM2, then COM3, one at a time;
  // the port whose message reaches the Teensy is the one. Switched off again afterwards (RAM only; the FRESET at the start of a list clears it anyway).
  function listen(ms, cb) {
    var p = { lines: [], finished: false, finish: function () { }, onLine: function (t) { p.lines.push(t); } };
    pending = p;
    setTimeout(function () { if (pending === p) pending = null; cb(p.lines); }, ms);
  }
  function isMarker(line, msg) { return new RegExp('^\\$G[A-Z]' + msg.substr(2) + ',', 'i').test(line || ''); }
  // a test message that does not already arrive (an already configured receiver may send ZDA or GLL on its own port). Call right after a line was sent:
  // the Teensy only passes lines on for 4 s after a line.
  function pickMarker(cb) {
    var msgs = ['GPZDA', 'GPGLL'];
    (function pick(k) {
      if (k >= msgs.length) { cb(null); return; }
      listen(1300, function (lines) { if (lines.some(function (x) { return isMarker(x, msgs[k]); })) pick(k + 1); else cb(msgs[k]); });
    })(0);
  }
  // test message on for receiver port COMn, listen, off again: cb(1) it arrived, cb(0) it did not, cb(-1, rejectedCommand) the receiver did not accept it
  function testOnePort(msg, n, cb) {
    // Steg 72 (mosaic): the test message goes out on its own stream (Stream10), which the lists never use
    var onCmd = isMosaic() ? 'setNMEAOutput,Stream10,COM' + n + ',' + msg.substr(2) + ',sec1' : msg + ' COM' + n + ' 1';
    function esc(why, next) { if (isMosaic()) mosaicEscape(why, next, 500); else next(); }   // Steg 89: the corrections are let through again 1.5 s after the last command, and the mosaic port is then closed for commands
    esc('before the test message', function () {
    sendLine(onCmd, 1500, function (on) {
      if (on === 'error') { cb(-1, onCmd); return; }
      listen(2600, function (lines) {
        esc('before switching the test message off', function () {
        sendLine(isMosaic() ? 'setNMEAOutput,Stream10,COM' + n + ',none,off' : 'UNLOG COM' + n + ' ' + msg, 1500, function () {   // back off again (a failing UNLOG is not fatal: FRESET / restart clears it)
          cb(lines.some(function (x) { return isMarker(x, msg); }) ? 1 : 0);
        });
        });
      });
    });
    });
  }
  function findPort() {
    if (running || isF9p()) return;
    busy(true); stopFlag = false; say(lblFind, '', '');
    function end(text, level, n) { busy(false); if (n) selectPort(n); say(lblFind, text, level); }
    applyStartBaud(function () {
      say(lblFind, 'Looking for the receiver (' + (isMosaic() ? 'getCOMSettings' : 'VERSION') + ') ...', 'muted');
      var maxPort = isMosaic() ? 2 : 3;
      sendWithRecovery(probeLine(), 1500, function (r) {
        if (!alive(r)) { end(r === 'refused' ? 'The Teensy refused (steering must be off).' : 'No answer from the receiver at any baud rate. Check the cable and that the receiver is powered.' + modeHint(), 'bad'); return; }
        pickMarker(function (msg) {
          if (!msg) { end('The receiver already sends the messages used for the test. Run FRESET from the list first, then Find again.', 'warn'); return; }
          (function test(n) {
            if (stopFlag) { end('Stopped by you.', 'warn'); return; }
            if (n > maxPort) { end('No test message arrived from any of COM1-COM' + maxPort + '. Check the cable, or choose the profile by hand. (Firmware older than kin40 does not pass the test message on.)', 'bad'); return; }
            say(lblFind, 'Testing receiver port COM' + n + ' ...', 'muted');
            testOnePort(msg, n, function (t, rej) {
              if (t < 0) { end('The receiver did not accept "' + rej + '". Choose the profile by hand.', 'bad'); return; }
              if (t === 1) { portOk = 'COM' + n; end('The Teensy is wired to receiver port COM' + n + '.', 'ok', n); return; }
              test(n + 1);
            });
          })(1);
        });
      });
    });
  }
  // Steg 66: before a list is sent: does a test message come through on the profile's port? Asked once per port and target (Find counts too). A test that cannot be
  // made does not stop the run; a test message that does NOT arrive asks the user: the cable may be on another port, and FRESET plus "CONFIG COMx 460800" on the
  // wrong port makes the Teensy lose the receiver.
  function checkPortBeforeRun(port, cb) {
    var mp = /^COM([123])$/.exec(port || '');
    if (portOk === port || !mp) { cb(true); return; }
    var n = parseInt(mp[1], 10);
    busy(true); stopFlag = false;
    function done(go) { busy(false); cb(go); }
    applyStartBaud(function () {
      say(lblRun, 'Checking that the Teensy is wired to receiver port ' + port + ' ...', 'muted');
      sendWithRecovery(probeLine(), 1500, function (r) {
        if (!alive(r)) { logLine('!', 'port check skipped: no answer from the receiver yet (the list sending will search for it)', 'muted'); done(true); return; }
        pickMarker(function (msg) {
          if (!msg) { logLine('!', 'port check skipped: the receiver already sends the test messages', 'muted'); done(true); return; }
          testOnePort(msg, n, function (t, rej) {
            if (t < 0) { logLine('!', 'port check skipped: the receiver did not accept "' + rej + '"', 'muted'); done(true); return; }
            if (t === 1) { portOk = port; logLine('!', 'port check: the test message came through on ' + port, 'strong'); done(true); return; }
            busy(false);
            cb(confirm('The test message did not arrive from receiver port ' + port + '. Most likely the Teensy\'s cable is on another port (press Find), or the firmware is older than kin40 and does not pass the test message on. '
              + 'If ' + port + ' is wrong, the reset and the baud rate change on ' + port + ' make the Teensy lose the receiver. Send the list anyway?'));
          });
        });
      });
    });
  }
  function selectPort(n) {   // the same receiver type, the found port (Steg 91: the list is filtered by the port, so it is filled again)
    var m = /^(.*)_com[123]$/.exec(baseId(selProfile.value)); if (!m) return;
    var want = m[1] + '_com' + n;
    if (!PROFILES.some(function (p) { return p[0] === want; })) { showPortSel(); return; }   // Steg 72: no such port for this receiver (a mosaic has COM1 and COM2)
    selPort.value = String(n); fillProfiles(tgt);
    selProfile.value = want; selProfile.dispatchEvent(new Event('change'));
  }
  bFind.addEventListener('click', findPort);

  // Steg 72/76: verify (mosaic). The list's settings are read back from the receiver (firmware kin41 or later passes on the data lines of a get-command; they start with a space)
  // and compared with what the list set (mosaicEvaluate). With firmware kin40 the data lines do not arrive: then only "the receiver answers and accepts the read commands" is shown.
  // The answer layout (e.g. "  FrontendMode, DualAnt") is from the Reference Guide and NOT seen on a real receiver: parsing is tolerant, a line not found is "MISSING", never "OK".
  // Twin of MosaicVerify.cs - keep the two equal.
  var MOSAIC_READS = ['getCOMSettings,all', 'getNMEAOutput,all', 'getFrontendMode', 'getGNSSAttitude', 'getAttitudeOffset', 'getDiffCorrUsage', 'getReceiverCapabilities'];
  function mosaicRows(lines) {
    var o = [];
    (lines || []).forEach(function (raw) {
      var t = String(raw || '').trim();
      if (!t || t.charAt(0) === '$' || t.charAt(0) === '#' || /^\w+>$/.test(t)) return;
      o.push(t.split(',').map(function (x) { return x.trim(); }));
    });
    return o;
  }
  function mEq(a, b) { return String(a == null ? '' : a).trim().toLowerCase() === String(b == null ? '' : b).trim().toLowerCase(); }
  function mNum(a, b, tol) { var x = parseFloat(a), y = parseFloat(b); if (isNaN(x) || isNaN(y)) return mEq(a, b); return Math.abs(x - y) <= tol; }
  function mSet(s) { var h = {}; String(s || '').split('+').forEach(function (m) { m = m.trim().toLowerCase(); if (m) h[m] = true; }); return h; }
  function mSetEq(a, b) { var ka = Object.keys(mSet(a)), kb = mSet(b); return ka.length === Object.keys(kb).length && ka.every(function (k) { return kb[k]; }); }
  function mosaicEvaluate(listText, answers) {
    var frontend = null, attitude = null, offset = null, diff = null, com = {}, nmea = {};
    steps(listText).forEach(function (step) {
      var a = step.split(',').map(function (x) { return x.trim(); });
      switch (a[0].toLowerCase()) {
        case 'setfrontendmode': frontend = a[1] == null ? null : a[1]; break;
        case 'setgnssattitude': attitude = a[1] == null ? null : a[1]; break;
        case 'setattitudeoffset': offset = a; break;
        case 'setdiffcorrusage': diff = a; break;
        case 'setcomsettings': if (a.length >= 3) com[a[1].toUpperCase()] = a[2]; break;
        case 'setnmeaoutput': if (a.length >= 5 && !mEq(a[1], 'Stream10')) nmea[a[1].toLowerCase()] = a; break;   // Stream10 belongs to Find
      }
    });
    function rowsOf(c) { return mosaicRows(answers[c]); }
    function find(c, pred) { var r = rowsOf(c).filter(pred); return r.length ? r[0] : null; }
    var o = [];
    function add(what, status, detail) { o.push({ what: what, status: status, detail: detail }); }
    if (frontend !== null) { var r = find('getFrontendMode', function (x) { return mEq(x[0], 'FrontendMode') && x.length > 1; }); if (!r) add('FrontendMode', 'MISSING', 'list ' + frontend); else add('FrontendMode', mEq(r[1], frontend) ? 'OK' : 'DIFFERS', 'list ' + frontend + ', receiver ' + r[1]); }
    if (attitude !== null) { var r2 = find('getGNSSAttitude', function (x) { return mEq(x[0], 'GNSSAttitude') && x.length > 1; }); if (!r2) add('GNSSAttitude', 'MISSING', 'list ' + attitude); else add('GNSSAttitude', mEq(r2[1], attitude) ? 'OK' : 'DIFFERS', 'list ' + attitude + ', receiver ' + r2[1]); }
    if (attitude !== null && answers.getReceiverCapabilities) {   // diagnostic (Steg 82): Aux1 antenna capability
      var cap = find('getReceiverCapabilities', function (x) { return mEq(x[0], 'ReceiverCapabilities'); });
      if (cap) { var aux = answers.getReceiverCapabilities.some(function (l) { return /aux1/i.test(l || ''); }); add('Capabilities (Aux1 antenna)', aux ? 'OK' : 'DIFFERS', aux ? 'the receiver lists an Aux1 antenna' : 'NO Aux1 antenna in the receiver\'s capabilities (' + (cap[1] || '') + '): multi-antenna attitude is not possible'); }
    }
    if (offset) {
      var r3 = find('getAttitudeOffset', function (x) { return mEq(x[0], 'AttitudeOffset') && x.length > 1; }), want3 = offset.slice(1).join(', ');
      if (!r3) add('AttitudeOffset', 'MISSING', 'list ' + want3);
      else { var same3 = true; for (var k = 1; k < offset.length; k++) if (k >= r3.length || !mNum(offset[k], r3[k], 0.01)) same3 = false; add('AttitudeOffset', same3 ? 'OK' : 'DIFFERS', 'list ' + want3 + ', receiver ' + r3.slice(1).join(', ')); }
    }
    if (diff) {
      var r4 = find('getDiffCorrUsage', function (x) { return mEq(x[0], 'DiffCorrUsage') && x.length > 1; }), want4 = diff.slice(1).join(', ');
      if (!r4) add('DiffCorrUsage', 'MISSING', 'list ' + want4);
      else { var same4 = true; for (var k4 = 1; k4 < diff.length; k4++) if (k4 >= r4.length || !(mEq(diff[k4], r4[k4]) || mNum(diff[k4], r4[k4], 0.01))) same4 = false; add('DiffCorrUsage', same4 ? 'OK' : 'DIFFERS', 'list ' + want4 + ', receiver ' + r4.slice(1).join(', ')); }
    }
    Object.keys(com).forEach(function (c) {
      var r5 = find('getCOMSettings,all', function (x) { return mEq(x[0], 'COMSettings') && x.length > 2 && mEq(x[1], c); });
      if (!r5) add('COMSettings ' + c, 'MISSING', 'list ' + com[c]); else add('COMSettings ' + c, mEq(r5[2], com[c]) ? 'OK' : 'DIFFERS', 'list ' + com[c] + ', receiver ' + r5[2]);
    });
    Object.keys(nmea).forEach(function (key) {
      var a = nmea[key];
      var r6 = find('getNMEAOutput,all', function (x) { return mEq(x[0], 'NMEAOutput') && x.length > 4 && mEq(x[1], a[1]); }), want6 = a[2] + ', ' + a[3] + ', ' + a[4];
      if (!r6) add('NMEAOutput ' + a[1], 'MISSING', 'list ' + want6);
      else add('NMEAOutput ' + a[1], (mEq(r6[2], a[2]) && mSetEq(r6[3], a[3]) && mEq(r6[4], a[4])) ? 'OK' : 'DIFFERS', 'list ' + want6 + ', receiver ' + r6[2] + ', ' + r6[3] + ', ' + r6[4]);
    });
    return o;
  }
  function verifyMosaic(fromRun) {
    if (lastText === null) { loadInfo(function (m) { lastText = m.defaultText; verifyMosaic(fromRun); }); return; }   // nothing sent yet: check against the default
    var text = lastText;
    busy(true);
    say(lblVer, 'Asking the receiver ...', 'muted');
    var ok = 0, bad = 0, out = [], k = 0, answers = {};
    (fromRun ? function (cb) { cb(); } : applyStartBaud)(function () {
      (function nextRead() {
        if (stopFlag || k >= MOSAIC_READS.length) {
          busy(false);
          var any = MOSAIC_READS.some(function (c) { return mosaicRows(answers[c]).length > 0; });
          var head = 'Verification (' + portName() + '): ', tail = '', warn = bad > 0;
          if (any) {
            var checks = mosaicEvaluate(text, answers), good = 0, diff = 0, miss = 0, lines = [];
            checks.forEach(function (c) {
              if (c.status === 'OK') { good++; lines.push('OK       ' + c.what + '   ' + c.detail); }
              else if (c.status === 'DIFFERS') { diff++; lines.push('DIFFERS  ' + c.what + '   ' + c.detail); }
              else { miss++; lines.push('?        ' + c.what + '   ' + c.detail + "   (no such line in the receiver's answer)"); }
            });
            head += good + ' of ' + checks.length + ' settings as in the list' + (diff ? ', ' + diff + ' differ' : '') + (miss ? ', ' + miss + ' not found in the answer' : '') + (bad ? ', ' + bad + ' read commands failed' : '') + '.';
            out = lines.concat(out);
            if (!checks.length) head = 'Verification (' + portName() + '): the list sets none of the settings that can be read back; the receiver answered ' + ok + ' read commands.';
            warn = warn || diff > 0 || miss > 0;
            tail = '\nThe answer layout is from the Reference Guide and has not been seen on a real receiver: a setting reported as "not found" may be a different layout, not a wrong setting.';
          } else {
            head += ok + ' commands answered, ' + bad + ' not.';
            tail = '\nThe values were not shown: no data lines came back. Firmware kin41 or later passes on a mosaic\'s data lines; kin40 only lines that start with $ or #. '
              + 'What this check shows is that the receiver answers at ' + curBaud + ' baud. The settings are in the receiver\'s boot file if the list ended with "exeCopyConfigFile, Current, Boot" and a restart.';
          }
          if (curBaud !== NORMAL_BAUD) tail += '\nNote: the Teensy talks to the receiver at ' + curBaud + ' baud now, not the normal ' + NORMAL_BAUD + '.';
          say(lblVer, head + '\n' + out.join('\n') + tail, warn ? 'warn' : 'ok');
          return;
        }
        var c = MOSAIC_READS[k++];
        sendWithRecovery(c, 3500, function (r, lines) {
          answers[c] = lines || [];
          if (r === 'ok') ok++;
          else if (r === 'error') { bad++; out.push('ERROR   ' + c + '   (the receiver does not accept it)'); }
          else { bad++; out.push('-       ' + c + '   (no answer)'); }
          wait(200, nextRead);
        });
      })();
    });
  }
  function verify(fromRun) {   // fromRun: right after a list was sent: the baud rate is whatever the list left it at, the chosen start baud no longer applies
    if (running) return;
    if (isF9p()) { verifyF9p(); return; }
    if (isMosaic()) { verifyMosaic(fromRun); return; }
    if (lastText === null) { loadInfo(function (m) { lastText = m.defaultText; verify(fromRun); }); return; }   // nothing sent yet: check against the default
    var list = steps(lastText);
    busy(true);
    say(lblVer, 'Reading CONFIG and MODE from the receiver ...', 'muted');
    (fromRun ? function (cb) { cb(); } : applyStartBaud)(function () { sendWithRecovery('CONFIG', 3500, function (r1, lines1) {
      wait(300, function () {
        sendWithRecovery('MODE', 3000, function (r2, lines2) {
          busy(false);
          if (!lines1.length && !lines2.length) { say(lblVer, 'No answer from the receiver, nothing could be checked.', 'bad'); return; }
          var cfg = [];   // "$CONFIG,COM1,CONFIG COM1 460800*65" -> "CONFIG COM1 460800"
          lines1.forEach(function (l) { var m = /^\$CONFIG,[^,]*,(.*?)(\*[0-9A-F]{2})?$/i.exec(l.trim()); if (m) cfg.push(m[1]); });
          var mode = ''; lines2.forEach(function (l) { var m = /;\s*(MODE[^,*]*)/i.exec(l); if (m) mode = m[1]; });
          var ok = 0, bad = 0, skip = 0, out = [];
          list.forEach(function (l) {
            var u = norm(l);
            if (u.indexOf('CONFIG ') === 0) {
              var hit = cfg.some(function (c) { return sameTokens(l, c); });
              if (hit) { ok++; out.push('OK      ' + l); }
              else {
                bad++;
                // the receiver's line that starts with the most of the same words (at least "CONFIG <item>")
                var near = null, best = 1, ew = u.split(' ');
                cfg.forEach(function (c) {
                  var cw = norm(c).split(' '), n = 0;
                  while (n < ew.length && n < cw.length && ew[n] === cw[n]) n++;
                  if (n > best) { best = n; near = c; }
                });
                out.push('DIFFERS ' + l + (near ? '   (the receiver has: ' + near + ')' : '   (not in the receiver\'s CONFIG answer)'));
              }
            } else if (u.indexOf('MODE ') === 0) {
              if (!mode) { skip++; out.push('-       ' + l + '   (no MODE answer)'); }
              else if (sameTokens(l, mode)) { ok++; out.push('OK      ' + l); }
              else { bad++; out.push('DIFFERS ' + l + '   (the receiver has: ' + mode + ')'); }
            } else { skip++; out.push('-       ' + l + '   (cannot be read back with CONFIG/MODE)'); }
          });
          say(lblVer, 'Verification: ' + ok + ' matched, ' + bad + ' differ, ' + skip + ' not checkable.\n' + out.join('\n'), bad ? 'warn' : 'ok');
        });
      });
    }); });
  }
  bVerify.addEventListener('click', function () { verify(false); });

  // ---- u-blox F9P (UBX through the Teensy, firmware kin39) -----------------------------------------------------------------------------------
  // Page -> host 'f9p|set|<layers>|<CFG-NAME value>' / 'f9p|get|0|<CFG-NAME>'; host -> page {t:'ubx', kind:'ack'|'nak'|'val', cls, id, values:[{key,value}]}.
  var ubxPending = null;
  function ubxWait(ms, accept, done) {
    var p = { finished: false, timer: null, accept: accept };
    p.finish = function (m) { if (p.finished) return; p.finished = true; clearTimeout(p.timer); if (ubxPending === p) ubxPending = null; done(m); };
    p.timer = setTimeout(function () { p.finish(null); }, ms);
    ubxPending = p; return p;
  }
  transport.on('ubx', function (m) { if (ubxPending && ubxPending.accept(m)) ubxPending.finish(m); });
  transport.on('ack', function (m) { if (ubxPending && m.cmd && m.cmd.indexOf('f9p ') === 0 && !m.ok) { logLine('!', 'not sent: ' + m.msg, 'bad'); ubxPending.finish({ kind: 'refused', msg: m.msg }); } });
  function f9Set(layers, line, done) {   // done(result): 'ack' | 'nak' | 'none' | 'refused'
    ubxWait(2500, function (m) { return (m.kind === 'ack' || m.kind === 'nak') && m.cls === 6 && m.id === 0x8A; }, function (m) { done(m ? m.kind : 'none', m); });
    logLine('>', line + '   [' + layers + ']', 'strong');
    if (!transport.send('f9p|set|' + layers + '|' + line)) ubxPending && ubxPending.finish({ kind: 'refused', msg: 'offline' });
  }
  function f9Get(key, done) {            // done(value | null, kind)
    ubxWait(2000, function (m) { return m.kind === 'val' || ((m.kind === 'nak') && m.cls === 6 && m.id === 0x8B); }, function (m) {
      if (!m) { done(null, 'none'); return; }
      if (m.kind === 'val' && m.values && m.values.length) { done(m.values[0].value, 'val', m.values[0].key); return; }
      done(null, m.kind);
    });
    if (!transport.send('f9p|get|0|' + key)) ubxPending && ubxPending.finish({ kind: 'refused', msg: 'offline' });
  }
  // swaps UART1 <-> UART2 in a line (when the Teensy cable sits on UART2)
  function swapUart(l) { return selUart.value === '1' ? l : l.replace(/UART([12])/g, function (m, d) { return 'UART' + (d === '1' ? '2' : '1'); }); }
  // text -> { layers, lines[] }: comments and blank lines dropped, LAYERS line taken out
  function f9Steps(text) {
    var layers = 'RAM BBR', lines = [];
    (text || '').split(/\r?\n/).forEach(function (raw) {
      var t = raw.replace(/\s+/g, ' ').trim();
      if (!t || t.indexOf('//') === 0) return;
      var m = /^LAYERS\s+(.+)$/i.exec(t);
      if (m) { layers = m[1]; return; }
      lines.push(swapUart(t));
    });
    return { layers: layers, lines: lines };
  }
  function f9Check(lines, cb) {          // the host checks names and ranges; cb(result)
    getJson('/api/f9p/check', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(lines) }, cb);
  }
  function teensyBaudKey() { return 'CFG-UART' + selUart.value + '-BAUDRATE'; }
  // tries the Teensy's baud rate towards the receiver until it answers a read of its own UART baud; cb(baud | 0 = no answer)
  function f9Probe(cb) {
    var tries = [], i = 0;
    if (startBaud()) tries.push(startBaud());
    [NORMAL_BAUD, 38400, 115200, 9600, 230400, 921600].forEach(function (b) { if (tries.indexOf(b) < 0) tries.push(b); });
    (function next() {
      if (stopFlag || i >= tries.length) { cb(0); return; }
      var b = tries[i++];
      setBaud(b, function () {
        wait(450, function () {
          f9Get(teensyBaudKey(), function (v, kind) { if (v !== null) cb(b); else next(); });
        });
      });
    })();
  }

  function runF9p(text) {
    var st = f9Steps(text);
    if (!st.lines.length) { say(lblRun, 'The list is empty.', 'warn'); return; }
    var bk = teensyBaudKey().toUpperCase(), fb = 0;
    st.lines.forEach(function (l) { var m = new RegExp('^' + bk + ' (\\d+)', 'i').exec(l); if (m) fb = parseInt(m[1], 10); });
    if (fb && fb !== NORMAL_BAUD) { say(lblRun, 'The list sets ' + bk + ' to ' + fb + ' baud, but the Teensy talks to the receiver at ' + NORMAL_BAUD + '. The connection would be lost. Change the list to ' + NORMAL_BAUD + '.', 'bad'); return; }
    var noUbx = new RegExp('^CFG-UART' + selUart.value + 'OUTPROT-UBX (0|false)$', 'i');
    if (st.lines.some(function (l) { return noUbx.test(l); })) { say(lblRun, 'The list turns UBX output OFF on the Teensy\'s UART. The answers from the receiver come as UBX messages, so nothing could be verified (or read) afterwards. Remove that line.', 'bad'); return; }
    var lay = UBXLAYERS_OK(st.layers);
    if (!lay) { say(lblRun, 'LAYERS must be RAM, BBR and/or FLASH (or a number 1-7).', 'bad'); return; }
    busy(true); stopFlag = false; say(lblVer, '', ''); say(lblRun, 'Checking the list ...', 'muted');
    f9Check(st.lines, function (r) {
      if (!r.ok) { busy(false); say(lblRun, 'The list has errors, nothing was sent:\n' + (r.errors || []).join('\n'), 'bad'); lblRun.style.whiteSpace = 'pre-wrap'; return; }
      lblRun.style.whiteSpace = '';
      lastText = text; lastItems = r.items;
      logLine('=', '--- sending ' + r.items.length + ' settings to ' + selProfile.value + ' (' + st.layers + ') ---', 'strong');
      sendTarget(true);
      wait(500, function () {
        say(lblRun, 'Looking for the receiver (trying baud rates) ...', 'muted');
        f9Probe(function (found) {
          function fail(msg) { setBaud(NORMAL_BAUD); busy(false); say(lblRun, msg, 'bad'); }
          if (!found) { fail('No answer from the receiver at 460800, 38400, 115200, 9600, 230400 or 921600 baud. Check the wiring, that the right UART is chosen, that the profile (position/heading) matches the cable, and that the Teensy has firmware kin39 and the right GNSS mode (single+IMU or dual F9P).'); return; }
          if (found !== NORMAL_BAUD && !fb) { fail('The receiver answers at ' + found + ' baud, but the list does not set ' + bk + ' to ' + NORMAL_BAUD + '. Add that line, otherwise the Teensy cannot talk to it afterwards.'); return; }
          if (found !== NORMAL_BAUD) logLine('!', 'receiver found at ' + found + ' baud', 'muted');
          var i = 0;
          (function next() {
            if (stopFlag) { setBaud(NORMAL_BAUD); busy(false); say(lblRun, 'Stopped by you.', 'warn'); return; }
            if (i >= st.lines.length) { setBaud(NORMAL_BAUD); busy(false); say(lblRun, 'All ' + st.lines.length + ' settings sent. Verifying ...', 'ok'); wait(800, function () { verifyF9p(); }); return; }
            var line = st.lines[i++], isBaud = new RegExp('^' + bk + ' ', 'i').test(line);
            say(lblRun, 'Step ' + i + ' of ' + st.lines.length + ': ' + line, 'muted');
            f9Set(st.layers, line, function (res, m) {
              if (res === 'refused') { fail('Stopped: the setting was not sent (' + (m && m.msg) + ').'); return; }
              if (res === 'nak') { fail('Stopped at step ' + i + ': the receiver rejected "' + line + '" (UBX-ACK-NAK).' + (/FLASH/i.test(st.layers) && i <= 2 ? ' If this is the first setting, the module may have no flash: remove FLASH from the LAYERS line.' : '')); return; }
              if (res === 'none' && !isBaud) { fail('Stopped at step ' + i + ': no answer to "' + line + '".'); return; }
              if (isBaud) {   // the receiver's baud rate changes: follow it (the ACK may or may not have come at the old rate)
                wait(500, function () {
                  setBaud(NORMAL_BAUD);
                  wait(700, function () {
                    f9Get(teensyBaudKey(), function (v) {
                      if (v === null) { fail('Stopped: after changing the baud rate the receiver does not answer at ' + NORMAL_BAUD + '.'); return; }
                      wait(250, next);
                    });
                  });
                });
                return;
              }
              wait(/^CFG-SIGNAL/i.test(line) ? 800 : 250, next);
            });
          })();
        });
      });
    });
  }
  function UBXLAYERS_OK(t) { return t.split(/[\s,+|]+/).filter(Boolean).every(function (w) { return /^(RAM|BBR|FLASH|[1-7])$/i.test(w); }) && t.trim().length > 0; }
  var lastItems = null;

  function verifyF9p() {
    if (running) return;
    if (lastItems === null) {
      loadInfo(function (m) {
        var st = f9Steps(m.defaultText);
        f9Check(st.lines, function (r) { lastItems = r.items || []; lastText = m.defaultText; verifyF9p(); });
      });
      return;
    }
    var items = lastItems; busy(true);
    sendTarget(true);
    say(lblVer, 'Reading ' + items.length + ' settings from the receiver ...', 'muted');
    var i = 0, ok = 0, bad = 0, none = 0, out = [];
    wait(500, function () {
      (function next() {
        if (stopFlag || i >= items.length) {
          busy(false);
          say(lblVer, 'Verification (RAM layer, read back from the receiver): ' + ok + ' matched, ' + bad + ' differ, ' + none + ' without answer.\n' + out.join('\n'), (bad || none) ? 'warn' : 'ok');
          return;
        }
        var it = items[i++];
        f9Get(it.key, function (v, kind) {
          if (v === null) { none++; out.push('-       ' + it.line + '   (' + (kind === 'nak' ? 'the receiver does not know the key' : 'no answer') + ')'); }
          else if (v === it.value) { ok++; out.push('OK      ' + it.line); }
          else { bad++; out.push('DIFFERS ' + it.line + '   (the receiver has: ' + v + ')'); }
          wait(150, next);
        });
      })();
    });
  }

  // one setting by hand
  var txtF9 = el('input', { type: 'text', placeholder: 'e.g. CFG-RATE-MEAS or CFG-RATE-MEAS 100', autocomplete: 'off', spellcheck: 'false' });
  txtF9.style.minWidth = '22em';
  var bF9Read = el('button', { type: 'button', class: 'secondary', text: 'Read' });
  var bF9Set = el('button', { type: 'button', class: 'secondary', text: 'Set (RAM only)' });
  function f9Target() { sendTarget(true); }
  bF9Read.addEventListener('click', function () {
    var k = swapUart(txtF9.value.trim().split(/\s+/)[0] || ''); if (!k) return;
    f9Target(); wait(400, function () { f9Get(k, function (v, kind, key) { logLine('<', v === null ? 'no value (' + kind + ')' : key + ' = ' + v, v === null ? 'bad' : ''); }); });
  });
  bF9Set.addEventListener('click', function () {
    var l = swapUart(txtF9.value.trim()); if (!l) return;
    f9Target(); wait(400, function () { f9Set('RAM', l, function (res) { logLine('<', 'result: ' + res, res === 'ack' ? '' : 'bad'); }); });
  });

  // ---- layout ----------------------------------------------------------------------------------------------------------------------------
  body.appendChild(el('div', { class: 'line strong', text: 'GNSS receiver settings through the Teensy' }));
  var intro = el('div', { class: 'line muted' });
  body.appendChild(intro);
  // ---- Steg 65: 1. AIO receiver configuration: what the AIO tab says about the receiver slots, and which receiver is configured now ----
  var lblSlots = el('div', { class: 'line', id: 'rxSlots', text: 'Waiting for data from the Teensy ...' });
  var bMaster = el('button', { type: 'button', id: 'rxMaster', text: 'Configure master' });
  var bSlave = el('button', { type: 'button', id: 'rxSlave', text: 'Configure slave' });
  var lblSlotHint = el('div', { class: 'line muted', id: 'rxSlotHint' });
  var lblMode = el('div', { class: 'line muted', id: 'rxMode' });
  body.appendChild(el('div', { class: 'line strong', text: '1. AIO receiver configuration' }));
  body.appendChild(lblSlots);
  body.appendChild(el('div', { class: 'line' }, [bMaster, document.createTextNode(' '), bSlave]));
  body.appendChild(lblSlotHint); body.appendChild(lblMode);
  var rest = el('div', { id: 'rxRest' });   // everything below is locked while the AIO slots do not say which receiver there is
  body.appendChild(rest);
  var findNote = el('div', { class: 'line muted', id: 'rxFindNote' });
  function findNoteText() { return 'Find tries ' + (isMosaic() ? 'COM1 and COM2' : 'COM1-COM3') + ' on the receiver and selects the port where the Teensy is connected (the Teensy talks to the receiver at ' + NORMAL_BAUD + ' baud).'; }
  var bQ1 = qBtn('CONFIG'), bQ2 = qBtn('MODE'), bQ3 = qBtn('VERSION');
  var rowPort = el('div', null, [
    el('div', { class: 'line' }, [document.createTextNode('2. Select receiver com port connecting to AIO: '), selPort]),
    el('div', { class: 'line' }, [bFind, lblFind]),
    findNote]);
  var rowUart = el('div', { class: 'line' }, [document.createTextNode('The Teensy cable is on the receiver\'s: '), selUart,
    el('span', { class: 'muted', text: '   (the lists assume UART1 to the Teensy and UART2 between the two receivers; choose UART2 to swap them)' })]);
  var rowUm = el('div', { class: 'line' }, [bQ1, document.createTextNode(' '), bQ2, document.createTextNode(' '), bQ3, document.createTextNode(' '), bLink, document.createTextNode(' '), bAtt, document.createTextNode(' '), bSaveTr, document.createTextNode('   '), txt, document.createTextNode(' '), bSend]);
  var rowF9 = el('div', { class: 'line' }, [txtF9, document.createTextNode(' '), bF9Read, document.createTextNode(' '), bF9Set]);
  var rowBaud = el('div', { class: 'line' }, [document.createTextNode('The receiver is now at (baud): '), selBaud, document.createTextNode(' '), bResetBaud, document.createTextNode('   '), lblBaudNow]);
  bResetBaud.addEventListener('click', function () { if (running) return; setBaud(NORMAL_BAUD); say(lblRun, 'The Teensy talks to the receiver at ' + NORMAL_BAUD + ' baud again.', 'muted'); });
  bResetBaud.title = 'Reset Teensy baud: use it if a run was interrupted or the receiver stopped answering. It puts the Teensy back to the normal 460800 baud at once (it would do so itself within 2 minutes). Nothing changes in the receiver.'; bStop.title = 'Stop: ends the running Load or Verify after the line that is being sent. What was already sent stays in the receiver; run Load again or Verify only to get a known state, and press Reset Teensy baud if it ran at another baud.';   // Steg 94: hover text; the two lines under the buttons say the same
  rest.appendChild(rowPort); rest.appendChild(el('div', { class: 'line' }, [document.createTextNode('3. Receiver: '), selRecv, document.createTextNode('   Select file: '), selProfile])); rest.appendChild(lblWhere); rest.appendChild(el('div', { class: 'line' }, [el('label', null, [chkAdv, document.createTextNode(' Advanced (diagnostic settings lists, link test, attitude log, transcript, raw capture of an upload; off = the normal use)')])])); rest.appendChild(rowUart); rest.appendChild(rowBaud); rest.appendChild(el('div', { class: 'line muted', text: 'Reset Teensy baud: use it if a run was interrupted or the receiver stopped answering. It puts the Teensy back to the normal 460800 baud at once (it would do so itself within 2 minutes). Nothing changes in the receiver.' }));   // Steg 94: a short explanation again (Steg 69 had removed a longer one)
  rest.appendChild(logBox);
  rest.appendChild(el('div', { class: 'line strong', text: 'Settings' }));
  rest.appendChild(el('div', { class: 'line muted', text: '"Load selected" sets the receiver with the file chosen in the list (a default list or one of your own). "Customize selected" only opens that file for editing and loads nothing: a default list can only be kept as a copy with "Save as…" under a name of your own (the default itself is never changed); your own file can be saved over or saved as another file. "Import .txt" copies a settings file of your own into the list. One command per line, lines starting with // are notes. Nothing is changed in the receiver until you press a Load button.' }));
  rest.appendChild(el('div', { class: 'line' }, [bDefault, document.createTextNode(' '), bEdit, document.createTextNode(' '), bSaveAs, fileIn, document.createTextNode(' '), bExp, document.createTextNode('   '), bVerify, document.createTextNode(' '), bStop]));
  rest.appendChild(el('div', { class: 'line muted', text: 'Stop: ends the running Load or Verify after the line that is being sent. What was already sent stays in the receiver; run Load again or Verify only to get a known state, and press Reset Teensy baud if it ran at another baud.' }));
  rest.appendChild(lblRun); rest.appendChild(lblVer); rest.appendChild(lblFile); rest.appendChild(det);
  // Steg 58: the one-line sender sits last (it was at the top): for a single command or a single setting. The answer shows in the log above.
  rest.appendChild(el('div', { class: 'line strong', text: 'Single commands' }));
  var singleHelp = el('div', { class: 'line muted' });
  rest.appendChild(singleHelp);
  rest.appendChild(rowUm); rest.appendChild(rowF9);
  function applyProfile() {
    var f9 = isF9p(), mo = isMosaic(); showPortSel();   // Steg 68
    singleHelp.textContent = f9
      ? 'Read one setting from the receiver, or set one (RAM only, not saved). Example: CFG-RATE-MEAS or CFG-RATE-MEAS 100. The answer shows in the log above.'
      : mo ? 'Send one command to the receiver, for example getFrontendMode or setNMEAOutput, Stream1, COM2, GGA, sec1, or any command from the Septentrio command reference. The receiver\'s "$R:" line (accepted) or "$R?" line (error) shows in the log above; the data lines of a get-command do not come through the Teensy yet.'
      : 'Send one command to the receiver, for example CONFIG, MODE or VERSION, or any command from the receiver manual. The answer shows in the log above.';
    [bQ1, bQ2, bQ3].forEach(function (b) { b.hidden = mo; }); bLink.hidden = !(mo && advanced); bAtt.hidden = !(mo && advanced); bSaveTr.hidden = !advanced;   // Steg 91: the diagnostic buttons are Advanced only
       // Steg 72 (Steg 90: the attitude log is for the mosaic's $PSSN,HRP / SBF): CONFIG / MODE / VERSION are UM982 commands
    selPort.options[2].disabled = mo; findNote.textContent = findNoteText();   // a mosaic has COM1 and COM2 only
    rowPort.hidden = f9; rowUm.hidden = f9; rowUart.hidden = !f9; rowF9.hidden = !f9; bExp.hidden = !f9;
    intro.textContent = f9
      ? 'Trial (firmware kin39). u-blox F9P is set with binary UBX messages, one setting per line (CFG-NAME value); the tool builds the messages and reads every setting back to verify. Steering must be off. The settings are stored in the receiver (the LAYERS line), nothing on the Teensy.'
      : mo ? 'Trial (Steg 72). Septentrio mosaic-G5 P3H with two antennas: the receiver is set up with its own text commands (setNMEAOutput, setCOMSettings, ...) over the Teensy\'s cable, one command per line. Steering must be off. The list ends with a save to the boot file and a restart of the receiver. The Teensy firmware reads the mosaic\'s heading ($PSSN,HRP) from kin41 on; until then only the receiver is set up here. The values cannot be read back yet (the Teensy passes on only lines that start with $ or #).'
      : '';   // Steg 94: the 'Trial. The same text commands as in uPrecise ...' text is removed for the UM982 list
    lastText = null; lastItems = null; say(lblVer, '', ''); say(lblRun, '', '');
    var sv = isSavedId(selProfile.value);   // Steg 71: a saved file: the main button loads that file; there is no separate "customized" file
    bDefault.textContent = 'Load selected';   // Steg 97: the same name for a default list and an own file
    if (typeof showMode === 'function') showMode();
    loadInfo();
  }
  function showPortSel() { var m = /_com([123])$/.exec(baseId(selProfile.value)); if (m) selPort.value = m[1]; }   // Steg 68: the port list follows the profile
  selPort.addEventListener('change', function () { if (!running) selectPort(+selPort.value); });
  var prevProfile = selProfile.value;
  selProfile.addEventListener('change', function (ev) {
    if (edit.dirty && !window.confirm('The box has changes that are not saved. Discard them and change the file?')) { selProfile.value = prevProfile; ev.stopImmediatePropagation(); return; }
    if (edit.dirty) { edit.dirty = false; editShow(); }
    prevProfile = selProfile.value;
  });
  selProfile.addEventListener('change', function () { showPortSel(); if (tgt === 0) { try { localStorage.setItem('rxProfile2', selProfile.value); } catch (e) { } } lastText = null; lastItems = null; applyProfile(); });
  // Steg 91: the receiver choice, and Advanced mode (the Teensy's DIAG switch, firmware kin47: the extra PDIAG fields only while it is on; it is off after a restart, so it is sent again now and then)
  var diagSent = -1, diagAt = 0;
  function sendDiag(force) {
    var want = advanced ? 1 : 0;
    if (!force && !advanced && diagSent !== 1) return;
    if (!force && diagSent === want && Date.now() - diagAt < 20000) return;
    sendCmd('DIAG:' + want); diagSent = want; diagAt = Date.now();
  }
  setInterval(function () { if (advanced) sendDiag(false); }, 5000);
  selRecv.addEventListener('change', function () { if (running) { selRecv.value = receiverOf(selProfile.value); return; } fillProfiles(tgt); selProfile.dispatchEvent(new Event('change')); });
  chkAdv.addEventListener('change', function () {
    if (running) { chkAdv.checked = advanced; return; }
    advanced = chkAdv.checked; try { localStorage.setItem('rxAdv', advanced ? '1' : '0'); } catch (e) { }
    fillProfiles(tgt); sendDiag(true); selProfile.dispatchEvent(new Event('change'));
  });
  selUart.addEventListener('change', function () { try { localStorage.setItem('rxUart', selUart.value); } catch (e) { } lastItems = null; });
  applyProfile();
  // Steg 71: the files saved earlier join the profile list (and the profile chosen last time is restored when it was one of them)
  loadSaved(function () {
    if (!savedFiles.length) return;
    var want = null; try { want = localStorage.getItem('rxProfile2'); } catch (e) { }
    if (tgt === 0 && want && isSavedId(want)) { selRecv.value = receiverOf(want); if (portOfId(want)) selPort.value = String(portOfId(want)); }   // Steg 91: the receiver and port of the saved file
    fillProfiles(tgt);
    if (tgt === 0 && want && isSavedId(want) && Array.prototype.some.call(selProfile.options, function (o) { return o.value === want; })) selProfile.value = want;
    selProfile.dispatchEvent(new Event('change'));
  });

  // ---- the AIO slots: from $PDIAG (BoardSlot1 = Serial7, BoardSlot2 = Serial2; 0 master, 1 slave, 2 TM171, 3 empty / knuckle IMU) ----
  var slotInfo = { known: false, master: false, slave: false };
  function slotName(v, kuart, port) { return v === 0 ? 'Master GNSS' : v === 1 ? 'Slave GNSS' : v === 2 ? 'TM171 (chassis IMU)' : (v === 3 && kuart === port) ? 'Knuckle IMU' : v === 3 ? 'Empty' : '?'; }
  function lit(b, on, can) { b.disabled = !can; b.style.background = on ? '#2e7d32' : ''; b.style.color = on ? '#fff' : ''; b.style.fontWeight = on ? '700' : ''; b.setAttribute('aria-pressed', on ? 'true' : 'false'); }
  function showSlots() {
    var ok = slotInfo.known && (slotInfo.master || slotInfo.slave);
    lit(bMaster, ok && tgt === 0, slotInfo.master && !running);
    lit(bSlave, ok && tgt === 1, slotInfo.slave && !running);
    rest.inert = !ok; rest.style.opacity = ok ? '' : '0.45';
    lblSlotHint.textContent = !slotInfo.known ? 'No slot information yet: it comes with the Teensy\'s data.'
      : !ok ? 'No receiver is set on the AIO tab. Set slot 1 and/or slot 2 to Master GNSS / Slave GNSS there first (it applies after a reboot).'
      : slotInfo.master && slotInfo.slave ? 'Two receivers: one is configured at a time. Master = position receiver, slave = heading receiver. Press the other button to change.'
      : 'One receiver on the board: ' + (slotInfo.master ? 'master' : 'slave') + '. The other button is off.';
  }
  // the GNSS mode the profile is meant for (1 UM982, 2 Single+IMU, 3 Dual) against the Teensy's present mode
  var MODE_NAMES = { 1: 'UM982 (dual antenna)', 2: 'Single+IMU', 3: 'Dual' };
  function wantedMode() { var v = selProfile.value; return (v.indexOf('um982_dual') === 0 || v.indexOf('mosaic_dual') === 0) ? 1 : (v.indexOf('um982_single') === 0 || v.indexOf('um980_single') === 0 || v.indexOf('mosaic_single') === 0 || v === 'f9p_single') ? 2 : (v.indexOf('f9p_dual') === 0 || v.indexOf('um980_dual') === 0) ? 3 : 0; }
  function showMode() {
    var w = wantedMode();
    lblMode.textContent = gnssMode < 0 ? '' : 'Teensy GNSS mode: ' + (MODE_NAMES[gnssMode] || gnssMode) + (!w ? '.' : gnssMode === w ? ' (matches this profile).'
      : '. This profile is meant for ' + MODE_NAMES[w] + ': the receiver can be set up anyway, but set the GNSS mode to match before driving.');
  }
  function setTarget(n) {
    if (running || n === tgt) { showSlots(); return; }
    saved[tgt] = { profile: selProfile.value, baud: selBaud.value };
    tgt = n; portOk = null;
    var sv = saved[n];
    if (sv.profile) { selRecv.value = receiverOf(sv.profile); if (portOfId(sv.profile)) selPort.value = String(portOfId(sv.profile)); }
    fillProfiles(n);
    if (sv.profile && Array.prototype.some.call(selProfile.options, function (o) { return o.value === sv.profile; })) selProfile.value = sv.profile;
    selBaud.value = sv.baud || '0';
    sendTarget(true);                                 // the Teensy puts its baud override back to normal when the target changes
    curBaud = NORMAL_BAUD; lblBaudNow.textContent = 'Teensy talks to the receiver at ' + NORMAL_BAUD + ' baud (normal).';
    lastText = null; lastItems = null; applyProfile(); showSlots();
  }
  bMaster.addEventListener('click', function () { if (slotInfo.master) setTarget(0); });
  bSlave.addEventListener('click', function () { if (slotInfo.slave) setTarget(1); });
  transport.on('pdiag', function (m) {
    var d = m.d || {}, b1 = d.BoardSlot1, b2 = d.BoardSlot2;
    if (d.GnssMode !== undefined && d.GnssMode !== null && d.GnssMode !== gnssMode) { gnssMode = d.GnssMode; showMode(); }
    if (b1 === undefined || b1 === null || b2 === undefined || b2 === null) return;
    var text = 'Slot 1 (Serial7): ' + slotName(b1, d.KinKuart, 7) + '     Slot 2 (Serial2): ' + slotName(b2, d.KinKuart, 2)
      + '     (set on the AIO tab; a change there applies after a reboot)';
    if (lblSlots.textContent !== text) lblSlots.textContent = text;
    slotInfo = { known: true, master: b1 === 0 || b2 === 0, slave: b1 === 1 || b2 === 1 };
    if (tgt === 1 && !slotInfo.slave && slotInfo.master) setTarget(0);        // the slave went away: back to the master
    else if (tgt === 0 && !slotInfo.master && slotInfo.slave) setTarget(1);   // only a slave on the board
    else showSlots();
  });
  showSlots();

  function refresh() {
    body.disabled = !hostStatus.commandsAllowed;
    banner.textContent = hostStatus.commandsAllowed ? '' : 'Commands are off: nothing can be sent to the receiver (the host was started with --read-only).';
    banner.hidden = hostStatus.commandsAllowed;
  }
  transport.on('status', refresh); refresh();
})();

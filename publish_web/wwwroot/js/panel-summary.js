// panel-summary.js — the Files tab (port of MainForm.Summary.cs, Steg 44):
//   TEENSY SETTINGS FILE  save / load / view (TffProfile XML written by the host, same format as the Windows app and the Python tool)
//   LOG FILES             logging runs IN THE HOST (HostLog); the page starts/stops it, lists the files, downloads and analyses them
//   CURRENT TEENSY SETTINGS  read-only live values from the Teensy
(function () {
  var root = document.getElementById('tab-files');
  function has(v) { return v !== null && v !== undefined; }
  function say(lbl, text, cls) { lbl.textContent = text; lbl.className = 'line pre ' + (cls || ''); lbl.hidden = !text; }
  function btn(text, fn) { var b = el('button', { type: 'button', class: 'secondary', text: text }); b.addEventListener('click', fn); return b; }
  function fileInput(accept, onFile) {
    var inp = el('input', { type: 'file', accept: accept }); inp.style.display = 'none';
    inp.addEventListener('change', function () { if (inp.files && inp.files[0]) onFile(inp.files[0]); inp.value = ''; });
    return inp;
  }
  function download(name, text, type) {
    var a = el('a', { href: URL.createObjectURL(new Blob([text], { type: type || 'application/xml' })), download: name });
    document.body.appendChild(a); a.click(); a.remove();
  }
  var last = null;
  var fromMode = function (md) { return md === 1 ? 1 : md === 2 ? -1 : 0; };

  // ---- settings file ---------------------------------------------------------------------------------------------------
  // key, PDIAG property, command, int? - the list comes from the host (GET /api/profile-keys = ProfileKeys.All in TeensyTool.Protocol), so there is no second copy here.
  // It is filled a moment after the page loads; save() and load() run later, on a click.
  var ITEMS = [];
  fetch('/api/profile-keys').then(function (r) { return r.json(); }).then(function (a) { ITEMS = a; }).catch(function () { /* the host is not up yet: the buttons say "nothing to save" anyway */ });
  var lblProfile = el('div', { class: 'line pre' }); lblProfile.hidden = true;
  var viewBox = el('pre', { class: 'pre mono viewBox', id: 'profView' }); viewBox.hidden = true;
  var lastLoaded = null;

  function save() {
    var d = last;
    if (!hostStatus.connected) { say(lblProfile, 'No Teensy connected - nothing to save.', 'warn'); return; }
    if (!d || !has(d.KinMode)) { say(lblProfile, 'No live data from the firmware yet - connect first.', 'warn'); return; }
    var vals = {};
    ITEMS.forEach(function (it) { var v = d[it[1]]; if (has(v)) vals[it[0]] = it[3] ? Math.round(v) : Math.round(v * 10000) / 10000; });
    vals.yaw_sign_mode = fromMode(d.KinYmode);
    vals.steer_sign_mode = fromMode(d.WasSource === 2 ? d.KinKmode : d.KinEmode);
    if (has(d.WasSource)) vals.was_source = d.WasSource;
    fetch('/api/tffprofile/save', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(vals) })
      .then(function (r) { return r.json(); })
      .then(function (j) {
        if (!j.ok) { say(lblProfile, 'Could not save: ' + j.error, 'bad'); return; }
        download(j.name, j.xml);
        say(lblProfile, 'Saved ' + Object.keys(vals).length + ' settings to ' + j.name + ' (downloaded by the browser).', 'ok');
      }).catch(function (e) { say(lblProfile, 'Could not save: ' + e, 'bad'); });
  }

  function readText(file, cb) {
    if (file.size > 1000000) { say(lblProfile, 'The file is too large for a settings file.', 'bad'); return; }
    var fr = new FileReader(); fr.onload = function () { cb(String(fr.result)); }; fr.onerror = function () { say(lblProfile, 'Could not read the file.', 'bad'); }; fr.readAsText(file);
  }

  function load(file) {
    readText(file, function (xml) {
      fetch('/api/tffprofile/parse', { method: 'POST', body: xml }).then(function (r) { return r.json(); }).then(function (j) {
        if (!j.ok) { say(lblProfile, j.error || 'Not a TFF settings file.', 'bad'); return; }
        var vals = j.vals;
        if (!hostStatus.connected) { say(lblProfile, 'No Teensy connected - nothing sent.', 'warn'); return; }
        if (!last || !has(last.KinMode)) { say(lblProfile, 'Firmware does not report kinematic fields - nothing sent.', 'warn'); return; }
        var cmds = [];
        ITEMS.forEach(function (it) {
          var v = vals[it[0]]; if (!has(v)) return;
          cmds.push(it[2] + (it[3] ? String(Math.round(v)) : String(+Number(v).toFixed(4))));
        });
        if (has(vals.yaw_sign_mode) && Math.round(vals.yaw_sign_mode) !== 0) cmds.push('SETKINYAWSIGN:' + Math.round(vals.yaw_sign_mode));
        if (has(vals.steer_sign_mode) && Math.round(vals.steer_sign_mode) !== 0) cmds.push('SETKINSSIGN:' + Math.round(vals.steer_sign_mode));
        if (has(vals.was_source)) cmds.push('SETWASSOURCE:' + Math.round(vals.was_source));
        if (cmds.length === 0) { say(lblProfile, 'The file has no settings.', 'warn'); return; }
        if (!hostStatus.commandsAllowed) { say(lblProfile, 'Commands are off: nothing sent (the host was started with --read-only).', 'warn'); return; }
        if (!window.confirm('Send ' + cmds.length + ' settings from ' + file.name + ' to the controller?\nThis overwrites the stored values (including WAS source and sign modes).')) return;
        sendCmds(cmds, 80);
        say(lblProfile, 'Sending ' + cmds.length + ' settings from ' + file.name + '...', 'muted');
        setTimeout(function () { say(lblProfile, 'Loaded ' + cmds.length + ' settings from ' + file.name + '.' + (has(vals.was_source) ? '  ' + REBOOT_TEXT + ' (the WAS source is read at start-up).' : ''), has(vals.was_source) ? 'warn' : 'ok'); resyncNumSettings(); }, cmds.length * 80 + 300);
      }).catch(function (e) { say(lblProfile, 'Not a TFF settings file.', 'bad'); });
    });
  }

  function view(file) {
    readText(file, function (xml) { viewBox.textContent = file.name + '\n\n' + xml; viewBox.hidden = false; say(lblProfile, '', ''); });
  }

  var inLoad = fileInput('.xml,application/xml,text/xml', load), inView = fileInput('.xml,application/xml,text/xml', view);
  var profBox = el('fieldset', { class: 'group' }, [el('legend', { text: 'TEENSY SETTINGS FILE' }),
    el('div', { class: 'line muted', text: 'A settings file holds the kinematic, geometry, Keya and sign settings, so a vehicle can be set up again in one step. Start-up choices (GNSS source, motor drive, brand, IMU type) are not in it. Saving downloads the file in the browser; loading reads a file from this device.' }),
    el('div', { class: 'btnRow' }, [btn('Generate Teensy settings file...', save), btn('Load Teensy settings file...', function () { inLoad.click(); }), btn('View settings file content...', function () { inView.click(); }), inLoad, inView]),
    lblProfile, viewBox]);

  // ---- log files -----------------------------------------------------------------------------------------------------
  var cbLog = el('input', { type: 'checkbox' });
  var lblLog = el('div', { class: 'line pre muted', text: 'Logging off' });
  var tbl = el('tbody');
  var analysis = el('pre', { class: 'pre mono viewBox', id: 'logAnalysis' }); analysis.hidden = true;
  var lblDir = el('div', { class: 'line muted' });
  var logging = false;
  cbLog.addEventListener('change', function () {
    if (!transport.send(cbLog.checked ? 'log|start' : 'log|stop')) { cbLog.checked = !cbLog.checked; say(lblLog, 'Not connected to the host.', 'warn'); }
  });
  transport.on('logack', function (m) { if (!m.ok) say(lblLog, m.msg, 'bad'); refresh(); });
  function size(b) { return b > 1048576 ? (b / 1048576).toFixed(1) + ' MB' : b > 1024 ? (b / 1024).toFixed(0) + ' kB' : b + ' B'; }
  function onStatus(m) {
    cbLog.checked = !!m.logging;
    if (m.logging) say(lblLog, 'Logging on the host to ' + m.logFile + '  (' + size(m.logBytes || 0) + ')', 'ok');
    else if (m.logError) say(lblLog, m.logError, 'bad');
    else say(lblLog, 'Logging off', 'muted');
    if (logging !== !!m.logging) { logging = !!m.logging; refresh(); }
  }
  transport.on('status', onStatus);

  function analyze(url, init) {
    analysis.textContent = 'Analyzing...'; analysis.hidden = false;
    fetch(url, init).then(function (r) { return r.ok ? r.json() : { ok: false, error: 'HTTP ' + r.status }; })
      .then(function (j) { analysis.textContent = j.ok ? j.text : 'Could not analyze: ' + j.error; })
      .catch(function (e) { analysis.textContent = 'Could not analyze: ' + e; });
  }
  function refresh() {
    fetch('/api/logs').then(function (r) { return r.json(); }).then(function (j) {
      lblDir.textContent = 'Log folder on the host: ' + j.dir;
      tbl.textContent = '';
      if (!j.files.length) { var tr = el('tr'); tr.appendChild(el('td', { colspan: '4', class: 'muted', text: 'No log files on the host yet.' })); tbl.appendChild(tr); return; }
      j.files.forEach(function (f) {
        var a = el('a', { href: '/api/logs/' + encodeURIComponent(f.name), download: f.name, text: 'Download' });
        var an = btn('Analyze', function () { analyze('/api/logs/' + encodeURIComponent(f.name) + '/analysis'); });
        var tr = el('tr', {}, [el('td', { class: 'mono', text: f.name + (f.current ? '  (writing)' : '') }), el('td', { text: f.modified }), el('td', { text: size(f.bytes) }), el('td', {}, [a, document.createTextNode('  '), an])]);
        tbl.appendChild(tr);
      });
    }).catch(function () { });
  }
  var inLog = fileInput('.txt,text/plain', function (file) { analyze('/api/analyzelog', { method: 'POST', body: file }); });
  var logBox = el('fieldset', { class: 'group' }, [el('legend', { text: 'LOG FILES' }),
    el('div', { class: 'line muted', text: 'Log files from this tool (what the Teensy reports while you drive). The host writes them to its own disk, whichever page is open; download them here. Analyze reads any log, also one you have on this device (also from the Python tool).' }),
    el('label', {}, [cbLog, document.createTextNode(' Enable logging (in the host)')]), lblLog, lblDir,
    el('div', { class: 'tableWrap short' }, [el('table', { class: 'can' }, [el('thead', {}, [el('tr', {}, [el('th', { text: 'File' }), el('th', { text: 'Modified' }), el('th', { text: 'Size' }), el('th', { text: '' })])]), tbl])]),
    el('div', { class: 'btnRow' }, [btn('Refresh list', refresh), btn('Analyze Log File from this device...', function () { inLog.click(); }), inLog]),
    analysis]);

  // ---- current settings (read-only) ----------------------------------------------------------------------------------------
  function pick(v, names) { var i = Math.trunc(v); return Array.isArray(names) ? (i >= 0 && i < names.length ? names[i] : '--') : (names.hasOwnProperty(i) ? names[i] : '--'); }
  var f1 = function (v) { return v.toFixed(1); }, f2 = function (v) { return v.toFixed(2); }, f3 = function (v) { return v.toFixed(3); }, f4 = function (v) { return v.toFixed(4); };
  var fi = function (v) { return String(Math.trunc(v)); };
  var sg = function (v) { return pick(v, ['Auto (learn)', '+', '-']); };
  var BRANDS = { 8: 'No CAN', 0: 'Claas', 1: 'Valtra / Massey Ferguson', 2: 'Case IH / New Holland', 3: 'Fendt', 4: 'JCB', 5: 'FendtOne', 6: 'Lindner', 7: 'AgOpenGPS PWM / external valve' };
  function R(label, get, fmt, desc) { return { label: label, get: get, fmt: fmt, desc: desc }; }
  var I = function (v) { return has(v) ? v : null; };
  var GROUPS = [
    ['VEHICLE GEOMETRY', true, [
      R('Wheelbase L [m]', function (d) { return I(d.KinWheelbase); }, f2, 'Distance between front and rear axle. Must equal the AgOpenGPS value.'),
      R('Track width [m]', function (d) { return I(d.CalTrack); }, f2, 'Distance between the front wheels. Lets the kinematic angle be compared with a knuckle IMU on one wheel (Ackermann). 0 = off.'),
      R('Antenna ahead a [m]', function (d) { return I(d.CalAnta); }, f2, 'Antenna position ahead of the rear axle.'),
      R('Antenna height h [m]', function (d) { return I(d.RmAntH); }, f2, 'Height of the antenna above the ground (as in AgOpenGPS). Used by the roll check in the Temporary tab. 0 = not set.'),
      R('Antenna sideways b [m]', function (d) { return I(d.CalAntb); }, function (v) { return (v < 0 ? '-' : '+') + Math.abs(v).toFixed(2); }, 'Antenna position sideways. + = right of the centre line.'),
      R('Knuckle IMU side', function (d) { return I(d.CalSide); }, function (v) { return pick(v, ['Centre / unknown', 'Left wheel', 'Right wheel']); }, 'Which wheel the knuckle IMU sits on.')]],
    ['STEERING SENSOR AND SIGNS', true, [
      R('WAS source', function (d) { return I(d.WasSource); }, function (v) { return pick(v, ['Potentiometer / CAN', 'Keya encoder', 'Knuckle IMU']); }, 'Which sensor gives the steering angle sent to AgOpenGPS. Needs a restart to change, but is stored in a Teensy profile.'),
      R('Chassis yaw sign', function (d) { return I(d.KinYmode); }, sg, 'Direction of the chassis IMU yaw, as used by the kinematic model only. Auto = learned while driving.'),
      R('Steering sensor sign', function (d) { return d.WasSource === 2 ? I(d.KinKmode) : I(d.KinEmode); }, sg, 'Direction of the steering sensor (Keya encoder or knuckle IMU, whichever is the WAS source). Auto = learned while driving.')]],
    ['KEYA', true, [
      R('Keya soft engage', function (d) { return I(d.CalSoft); }, function (v) { return pick(v, ['Off', '1 soft (0.5°)', '2 (1°)', '3 (2°)', '4 very soft (3°)']); }, "Ramps the 'Min to move' in over a small angle error. Stops the ±Min flipping."),
      R('Backlash b [deg]', function (d) { return I(d.KinBacklash); }, f2, 'Play in the steering linkage. 0 = off. The kinematic model applies ±b/2 by movement direction.')]],
    ['KINEMATIC MODEL', true, [
      R('Roll limit [deg]', function (d) { return I(d.KinRollMax); }, f1, 'Slow trimming pauses while the roll is above this (released after 60 s). 0 = off.'),
      R('Max lat. accel [m/s2]', function (d) { return I(d.KinAlatMax); }, f2, 'Observations are ignored above this lateral acceleration (hard turns).'),
      R('Slow EMA gain a_slow', function (d) { return I(d.KinASlow); }, f4, 'Minimum learning rate per observation. Lower = slower and steadier.'),
      R('Innovation limit [deg]', function (d) { return I(d.KinInnovLim); }, f1, 'An observation that differs from the current zero by more than this is rejected.'),
      R('Max total drift [deg]', function (d) { return I(d.KinMaxDrift); }, f1, 'Largest total change of the zero allowed after reaching slow drift compensation.'),
      R('Max offset rate [deg/s]', function (d) { return I(d.KinMaxRate); }, f2, 'Largest speed of change of the zero during slow trimming.'),
      R('Speed floor [m/s]', function (d) { return I(d.KinVFloor); }, f2, 'Below this speed nothing is learned.'),
      R('Weight for slow drift compensation', function (d) { return I(d.KinWValid); }, f1, 'Collected weight needed for slow drift compensation: the zero is trusted and only trimmed slowly from here.'),
      R('Weight for Established', function (d) { return I(d.KinWCoarse); }, f2, 'Collected weight needed for Established (fast drift compensation): a rough zero exists and steering is released.'),
      R('Weight decay at stop [min]', function (d) { return I(d.KinStandTau); }, f1, 'Collected weight fades during long stops, with this time constant. 0 = off.'),
      R('Fast zero on straight [s]', function (d) { return I(d.CalStau); }, f1, 'While in slow drift compensation and driving straight above 3 km/h the zero follows sensor drift with this time constant. 0 = off.')]],
    ['KNUCKLE IMU', true, [
      R('Knuckle IMU port', function (d) { return I(d.KinKuart); }, fi, 'Serial port the knuckle IMU TX wire goes to (4 = RX 16, 5 = RX 21, 6 = RX 25, 3 = RX 15). 0 = no knuckle IMU.'),
      R('Knuckle IMU type', function (d) { return I(d.KinKtype); }, function (v) { return pick(v, ['BNO085 (UART-RVC)', 'TM171']); }, 'Which sensor sits on the knuckle.'),
      R('Knuckle angle scale', function (d) { return I(d.KinKscale); }, f3, 'Scale correction of the knuckle angle, if it reads too large or too small.'),
      R('BNO085 RST pin', function (d) { return I(d.KinKrst); }, fi, 'Teensy pin wired to the BNO085 RST pin, so it can be restarted if it hangs. -1 = not wired.'),
      R('Time pairing', function (d) { return I(d.KinKsync); }, function (v) { return Math.trunc(v) !== 0 ? 'On' : 'Off'; }, 'Pairs each knuckle sample with the nearest chassis sample in time. Reduces error in turns.'),
      R('Pairing window [ms]', function (d) { return I(d.KinKsyncms); }, fi, 'Largest time difference allowed between the two samples of a pair.')]],
    ['SET AT START-UP  -  not in a Teensy profile, changing them needs a restart', false, [
      R('GNSS source', function (d) { return I(d.GnssMode); }, function (v) { return pick(v, { 1: 'UM982 dual antenna', 2: 'Single + IMU', 3: '2 x F9P' }); }, 'Receiver Configuration tab.'),
      R('Motor / valve drive', function (d) { return d.MotorDriveType === 0 && has(d.Brand) && d.Brand !== 8 ? 1 : I(d.MotorDriveType); }, function (v) { return pick(v, { 0: 'PWM', 1: 'CAN valve', 2: 'Keya motor' }); }, 'Vehicle tab.'),
      R('CAN brand', function (d) { return I(d.Brand); }, function (v) { return pick(v, BRANDS); }, 'CAN tab.'),
      R('Chassis IMU type', function (d) { return I(d.ImuType); }, function (v) { return pick(v, ['BNO08x (I2C)', 'TM171 (UART)', 'Empty (dual only)']); }, 'IMU tab.')]]
  ];
  var lblSum = el('div', { class: 'line muted', text: 'Waiting for data from the Teensy...' });
  var sumRows = [];
  var curBox = el('fieldset', { class: 'group' }, [el('legend', { text: 'CURRENT TEENSY SETTINGS  -  read-only, live values from the Teensy' }), lblSum]);
  GROUPS.forEach(function (g) {
    curBox.appendChild(el('div', { class: 'line strong ' + (g[1] ? 'inProfile' : 'warn'), text: g[0] }));
    var t = el('tbody');
    g[2].forEach(function (r) {
      var val = el('td', { class: 'sumVal muted', text: '--' });
      t.appendChild(el('tr', {}, [el('td', { text: r.label }), val, el('td', { class: 'muted', text: r.desc })]));
      sumRows.push({ def: r, cell: val });
    });
    curBox.appendChild(el('table', { class: 'sum' }, [t]));
  });
  function updateSum(d) {
    var shown = 0;
    sumRows.forEach(function (r) {
      var v = null; try { v = r.def.get(d); } catch (e) { }
      if (v === null || v === undefined) { r.cell.textContent = '--'; r.cell.className = 'sumVal muted'; return; }
      var t; try { t = r.def.fmt(v); } catch (e) { t = String(v); }
      r.cell.textContent = t; r.cell.className = 'sumVal'; shown++;
    });
    say(lblSum, shown > 0 ? 'Live values from the Teensy.' : 'The firmware does not report these fields yet.', shown > 0 ? 'ok' : 'warn');
  }

  [profBox, logBox, curBox].forEach(function (n) { root.appendChild(n); });
  transport.on('pdiag', function (m) { last = m.d; updateSum(m.d); });
  transport.on('status', function (m) { if (!m.connected) say(lblSum, 'No Teensy connected.', 'warn'); });
  transport.onState(function (s) { if (s === 'open') refresh(); });
  setInterval(function () { if (!root.hidden) refresh(); }, 10000);
})();

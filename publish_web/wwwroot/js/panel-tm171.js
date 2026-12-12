// panel-tm171.js - the TM171 tab (Steg 95, firmware kin48): the SYD Dynamics TM171 IMU is set up through the Teensy, in the same way as the GNSS receivers:
// a default list (ACC_GAIN 3.50 and ODR_HZ 25), "Customize selected" opens the chosen file in the box (a default only as a copy that "Save as…" keeps), "Import .txt" copies one in, "Load selected" reads the sensor's
// settings, changes the ones the file names, saves them in the sensor and reads them back. The run itself is in the host (Protocol's Tm171Runner, shared with the
// Windows app); this page starts it (POST /api/tm171/run) and shows what the host broadcasts ({t:'tm171', ev: log | status | ver | busy | cur}).
// The tab is shown when the Teensy says the chassis IMU is a TM171 (PDIAG imu_type 1) or the knuckle IMU is set to TM171 (kin_ktype 1).
// Steg 96 (firmware kin49): two sensors, like master / slave on the receiver tab: "Configure chassis TM171" / "Configure knuckle TM171". Each has its own default and own files
// (TM171_... / TM171knuckle_...). Which sensor is available and on which port comes from $PDIAG (the same rules as Protocol's Tm171Targets - keep them in step).
(function () {
  var root = document.getElementById('tab-tm171');
  if (!root) return;
  function has(v) { return v !== null && v !== undefined; }
  function say(lbl, text, cls) { lbl.textContent = text; lbl.className = 'line pre ' + (cls || ''); lbl.hidden = !text; }
  function getJson(url, opt, cb) { fetch(url, opt).then(function (r) { return r.json(); }).then(cb, function (e) { cb({ ok: false, error: String(e) }); }); }
  var LEVEL = { ok: 'ok', warn: 'warn', bad: 'bad', muted: 'muted' };

  var banner = el('div', { class: 'banner muted' });
  var body = el('fieldset');
  root.appendChild(banner); root.appendChild(body);
  body.appendChild(el('div', { class: 'line muted', text: 'TM171 (SYD Dynamics TransducerM). The settings are written to the sensor through the Teensy, the same way as for a GNSS receiver. This needs the sensor\'s RX wired to the Teensy TX as well as its TX to the Teensy RX, firmware kin49 or later (kin48 for the chassis sensor only), and steering off. The sensor is chosen with the two buttons below; the ports are set on the AIO tab (a change needs a reboot). The tool never changes the sensor\'s baud rate (115200).' }));

  var info = { dir: '', defaultText: '', own: [] }, running = false, target = 0, avail = [null, null], picked = false;
  var bChassis = el('button', { type: 'button', id: 'tmChassis', text: 'Configure chassis TM171' });
  var bKnuckle = el('button', { type: 'button', id: 'tmKnuckle', text: 'Configure knuckle TM171' });
  var lblHint = el('div', { id: 'tmHint', class: 'line muted' });
  body.appendChild(el('div', { class: 'line' }, [bChassis, document.createTextNode(' '), bKnuckle]));
  body.appendChild(lblHint);
  function defLabel() { return target === 1 ? 'TM171 knuckle default' : 'TM171 default'; }
  function tq() { return 'target=' + target; }
  var selProfile = el('select', { id: 'tmProfile' });
  var bLoad = el('button', { type: 'button', id: 'tmLoad', text: 'Load selected' });   // Steg 97: the same name for the default list and an own file
  var bCustomize = el('button', { type: 'button', class: 'secondary', id: 'tmCustomize', text: 'Customize selected' });   // Steg 97: opens the selected file in the box, loads nothing
  var bImport = el('button', { type: 'button', class: 'secondary', id: 'tmImport', text: 'Import .txt' });
  var fileIn = el('input', { type: 'file', id: 'tmImportFile', accept: '.txt,text/plain' }); fileIn.hidden = true;
  var bVerify = el('button', { type: 'button', class: 'secondary', id: 'tmVerify', text: 'Verify only' });
  var bRead = el('button', { type: 'button', class: 'secondary', id: 'tmRead', text: 'Read from sensor' });
  var bStop = el('button', { type: 'button', class: 'secondary', id: 'tmStop', text: 'Stop' });
  // Steg 98: CalibB, the sensor's boot calibration (SYD ImuAssistant: Calibration panel > Gyro > New Install Calibration)
  var bCalib = el('button', { type: 'button', class: 'secondary', id: 'tmCalib', text: 'Calibrate (CalibB)' });
  var lblRun = el('div', { id: 'tmRun', class: 'line pre' }); lblRun.hidden = true;
  var lblVer = el('div', { id: 'tmVer', class: 'line pre' }); lblVer.hidden = true;
  var lblFile = el('div', { id: 'tmFile', class: 'line muted' }); lblFile.hidden = true;
  var lblWhere = el('div', { id: 'tmWhere', class: 'line muted' });   // Steg 97: where the selected file is, and what kind it is
  var logBox = el('pre', { class: 'rxlog', id: 'tmLog', tabindex: '0' });
  var area = el('textarea', { id: 'tmArea', rows: '14', cols: '90', spellcheck: 'false' });
  var bSave = el('button', { type: 'button', class: 'secondary', id: 'tmSave', text: 'Save' });
  var bSaveNew = el('button', { type: 'button', class: 'secondary', id: 'tmSaveAs', text: 'Save as…' });
  var lblEdit = el('div', { id: 'tmEditing', class: 'line muted' });
  // Steg 97: what the box holds: kind 'default' = a copy of the default list, 'own' = an own file (name), 'sensor' = values read from the sensor; the last two kinds of copy can only be kept with "Save as…"
  var edit = { open: false, kind: '', name: '', dirty: false };
  var bFromDef = el('button', { type: 'button', class: 'secondary', text: 'Fill with default' });
  var bReload = el('button', { type: 'button', class: 'secondary', text: 'Reload file' });
  var det = el('details', { id: 'tmDetails' });
  det.appendChild(el('summary', { text: 'Edit settings here' }));
  det.appendChild(el('div', { class: 'line muted', text: 'The box edits the file chosen with "Customize selected". A default list is never changed: a copy of it (or the values of "Read from sensor") can only be kept with "Save as…" under a name of your own. For an own file "Save" overwrites it and "Save as…" makes another one. Nothing in the box is sent to the sensor: "Load selected" sends the chosen file as it is saved.' }));
  det.appendChild(lblEdit);
  det.appendChild(area);
  det.appendChild(el('div', { class: 'line' }, [bFromDef, document.createTextNode(' '), bReload, document.createTextNode(' '), bSave, document.createTextNode(' '), bSaveNew]));

  body.appendChild(el('fieldset', { class: 'group' }, [el('legend', { text: 'SETTINGS' }),
    el('div', { class: 'line' }, [el('label', { text: 'Select file: ' }), selProfile]),
    lblWhere,
    el('div', { class: 'line' }, [bLoad, document.createTextNode(' '), bCustomize, document.createTextNode(' '), bImport, fileIn, document.createTextNode(' '), bVerify, document.createTextNode(' '), bRead, document.createTextNode(' '), bStop]),
    el('div', { class: 'line muted', text: '"Load selected" sends the file chosen in the list. The default list sets ACC_GAIN 3.50 and, for the chassis sensor, ODR_HZ 25 (the Output Data Rate box of SYD Dynamic; the knuckle default leaves it out, because the Teensy pairs knuckle and chassis samples within 10 ms), keeps every other setting of the sensor, saves in the sensor and reads it back. "Customize selected" only opens the chosen file in the box and loads nothing: a default can be kept as a copy with "Save as…" (the default itself is never changed), your own file can be saved over or saved as another; "Import .txt" copies a settings file of your own into the list. "Verify only" and "Read from sensor" change nothing. "Stop" ends a run after the step that is going.' }),
    el('div', { class: 'line strong', text: 'Calibration (CalibB, boot calibration)' }),
    el('div', { class: 'line muted', id: 'tmCalibHelp', text: 'Run this once after the TM171 is mounted (and again if its surroundings change a lot, for example the temperature): it measures the gyro bias and saves the result PERMANENTLY in the sensor\'s flash. Before you press the button: 1. the sensor is fixed in its final place and has been powered for a few minutes (warmed up); 2. the vehicle stands still on level ground with the engine off or idling at rest, and nobody touches or leans on it; 3. the power is stable (do not switch it off or start the engine while it runs: a power cut during the 20 seconds can damage the sensor); 4. steering is off. It takes about 20 seconds; the tool shows the sensor\'s report (successful / failed). The Teensy firmware must be kin50 or later. It is the same as the CalibB button in ImuAssistant.' }),
    el('div', { class: 'line' }, [bCalib]),
    lblRun, lblVer, lblFile, logBox, det]));

  function isOwn() { return !!selProfile.value; }
  function currentName() { return selProfile.value; }
  function fillList(keep) {
    while (selProfile.firstChild) selProfile.removeChild(selProfile.firstChild);
    selProfile.appendChild(el('option', { value: '', text: defLabel() }));
    info.own.forEach(function (n) { selProfile.appendChild(el('option', { value: n, text: defLabel() + ' - ' + n })); });
    selProfile.value = keep && info.own.indexOf(keep) >= 0 ? keep : '';
    refreshButtons();
  }
  function editShow() {
    prevProfile = selProfile.value;   // the guard must remember a choice made by the program too (Save as selects the new file)
    var own = edit.open && edit.kind === 'own';
    lblEdit.textContent = !edit.open ? 'Nothing is open: press "Customize selected" to edit the file chosen in the list.'
      : (own ? 'Editing your own file "' + edit.name + '".' : edit.kind === 'sensor' ? 'The values read from the sensor - not saved yet. Only "Save as…" keeps them.' : 'Editing a copy of the default list - not saved yet. Only "Save as…" keeps it.') + (edit.dirty ? '  ● changed, not saved' : '');
    lblEdit.className = 'line' + (edit.dirty ? ' warn' : ' muted');
    bSave.disabled = !own || running;
    bSaveNew.disabled = !edit.open || running;
    bReload.disabled = !edit.open || edit.kind === 'sensor';
    bFromDef.disabled = !edit.open;
  }
  function setEdit(kind, name, text) {
    edit.open = true; edit.kind = kind; edit.name = name || ''; edit.dirty = false;
    if (text !== null && text !== undefined) area.value = text;
    det.open = true; editShow();
  }
  function discardOk() { return !edit.dirty || window.confirm('The box has changes that are not saved. Discard them?'); }
  area.addEventListener('input', function () { if (edit.open) { edit.dirty = true; editShow(); } });
  function showWhere() {
    var own = isOwn(), i = info.own.indexOf(currentName());
    lblWhere.textContent = own ? (i >= 0 && info.ownPaths && info.ownPaths[i] ? 'File: ' + info.ownPaths[i] + '   (your own file: Customize selected, Save, Save as…)' : '')
      : (info.defaultPath ? 'File: ' + info.defaultPath + '   (default list: written by the program, read-only, never changed here)' : '');
  }
  function refreshButtons() {
    showWhere();
    bLoad.textContent = 'Load selected';
    editShow();
    var off = running || !hostStatus.commandsAllowed || !(avail[target] && avail[target].ok);
    [bLoad, bCustomize, bImport, bVerify, bRead, bCalib, selProfile].forEach(function (b) { b.disabled = off; });
    lit(bChassis, target === 0, !!(avail[0] && avail[0].ok) && !running);
    lit(bKnuckle, target === 1, !!(avail[1] && avail[1].ok) && !running);
    bStop.disabled = !running;
  }
  function loadInfo(cb, keep) {
    var forTarget = target;
    getJson('/api/tm171/files?' + tq(), null, function (m) {
      if (forTarget !== target) return;   // the other sensor was chosen meanwhile: this answer is for the old one
      info.defaultPath = m.defaultPath || ''; info.ownPaths = m.ownPaths || [];
      info.dir = m.dir || ''; info.defaultText = m.defaultText || ''; info.own = m.own || [];
      if (m.ok === false) say(lblFile, 'Could not read/write the settings folder ' + info.dir + ': ' + m.error, 'warn'); else say(lblFile, 'Settings files: ' + info.dir, 'muted');
      fillList(keep === undefined ? currentName() : keep);
      if (has(m.running) && m.running !== running) { running = !!m.running; refreshButtons(); }
      if (cb) cb();
    });
  }
  function currentText(cb) {
    if (!isOwn()) { cb(info.defaultText); return; }
    var forTarget = target;
    getJson('/api/tm171/read?' + tq() + '&name=' + encodeURIComponent(currentName()), null, function (m) {
      if (forTarget !== target) return;
      if (!m.ok) { say(lblRun, 'Could not read the file: ' + m.error, 'bad'); return; }
      cb(m.text);
    });
  }
  function logLine(text, cls) {
    var d = el('div', { text: text }); if (cls) d.className = cls;
    logBox.appendChild(d);
    while (logBox.childNodes.length > 300) logBox.removeChild(logBox.firstChild);
    logBox.scrollTop = logBox.scrollHeight;
  }
  var busySeq = 0;
  function start(op, text) {
    say(lblVer, '', ''); say(lblRun, '', '');
    var seq0 = busySeq;   // Steg 98: a run that ends at once (refused) may broadcast "not busy" BEFORE this answer arrives: then the buttons must not be locked again
    fetch('/api/tm171/run?' + tq() + '&op=' + op, { method: 'POST', headers: { 'Content-Type': 'text/plain' }, body: text || '' }).then(function (r) { return r.json(); }).then(function (m) {
      if (!m.ok) say(lblRun, 'Not started: ' + m.error, 'bad'); else if (busySeq === seq0) { running = true; refreshButtons(); }
    }, function (e) { say(lblRun, 'Not started: ' + e, 'bad'); });
  }
  bLoad.addEventListener('click', function () { if (!running) currentText(function (t) { start('load', t); }); });
  bVerify.addEventListener('click', function () { if (!running) currentText(function (t) { start('verify', t); }); });
  bRead.addEventListener('click', function () { if (!running && discardOk()) start('read', ''); });
  bCalib.addEventListener('click', function () {
    if (running) return;
    if (!window.confirm('Start CalibB on the ' + (target === 1 ? 'knuckle' : 'chassis') + ' TM171?\n\nThe sensor must be warm, completely still and on stable power. The result is saved permanently in the sensor\'s flash. It takes about 20 seconds: do not touch the vehicle and do not switch the power off.')) return;
    start('calib', '');
  });
  bStop.addEventListener('click', function () { fetch('/api/tm171/stop', { method: 'POST' }); say(lblRun, 'Stopping after the step that is going ...', 'warn'); });

  // an own file: made from the default (Customize) or copied in (Import); the name may not be the default's and may not exist
  function createOwn(name, text, done) {
    fetch('/api/tm171/write?' + tq() + '&name=' + encodeURIComponent(name), { method: 'POST', headers: { 'Content-Type': 'text/plain' }, body: text }).then(function (r) { return r.json(); }).then(function (m) {
      if (!m.ok) { say(lblRun, m.error + ' Nothing was written.', 'bad'); return; }
      loadInfo(function () { selProfile.value = m.name; refreshButtons(); done(m); }, m.name);
    }, function (e) { say(lblRun, 'Could not save: ' + e, 'bad'); });
  }
  // Customize selected (Steg 97): opens the chosen file in the box and loads nothing. A default list opens as a copy that only "Save as…" can keep; an own file opens as itself ("Save" overwrites, "Save as…" makes another).
  bCustomize.addEventListener('click', function () {
    if (running || !discardOk()) return;
    if (isOwn()) {
      var n = currentName();
      currentText(function (t) { setEdit('own', n, t); say(lblRun, 'Your own file is open in the box below. "Save" overwrites it, "Save as…" makes another file. Nothing was loaded into the sensor.', 'ok'); });
      return;
    }
    setEdit('default', '', info.defaultText);
    say(lblRun, 'A copy of the default list is open in the box below. The default list is never changed: press "Save as…" to keep your changes under a name of your own. Nothing was loaded into the sensor.', 'ok');
  });
  // Save as…: a new own file from the box; an existing own file of that name is overwritten only after a question
  function saveNamed(name, overwrite) {
    fetch('/api/tm171/write?' + tq() + (overwrite ? '&overwrite=1' : '') + '&name=' + encodeURIComponent(name), { method: 'POST', headers: { 'Content-Type': 'text/plain' }, body: area.value }).then(function (r) { return r.json(); }).then(function (m) {
      if (!m.ok) {
        if (!overwrite && /already exists/.test(m.error || '') && window.confirm('A file named "' + name + '" already exists. Overwrite it with the text in the box?')) { saveNamed(name, true); return; }
        say(lblRun, m.error + ' Nothing was written.', 'bad'); return;
      }
      var keep = area.value;
      edit.dirty = false;
      loadInfo(function () { selProfile.value = m.name; refreshButtons(); setEdit('own', m.name, keep); say(lblRun, 'Saved as ' + m.path + '. It is in the list and chosen: "Load selected" sends it.', 'ok'); }, m.name);
    }, function (e) { say(lblRun, 'Could not save: ' + e, 'bad'); });
  }
  bSaveNew.addEventListener('click', function () {
    if (running || !edit.open) return;
    var name = window.prompt('Save as: the name of your own file (letters, digits, space, - and _; not the name of a default list):', edit.kind === 'own' ? edit.name + ' copy' : (target === 1 ? 'TM171 knuckle mine' : 'TM171 mine'));
    if (name === null) return;
    name = name.trim();
    if (!name) { say(lblRun, 'No name given: nothing saved.', 'warn'); return; }
    saveNamed(name, false);
  });
  bImport.addEventListener('click', function () { if (running) return; fileIn.value = ''; fileIn.click(); });
  fileIn.addEventListener('change', function () {
    var f = fileIn.files && fileIn.files[0]; if (!f) return;
    var rd = new FileReader();
    rd.onload = function () {
      var guess = f.name.replace(/\.[^.]*$/, '').replace(/[^A-Za-z0-9 _-]/g, ' ').replace(/\s+/g, ' ').trim().slice(0, 40);
      var name = window.prompt('Import: the name of the file in the list (letters, digits, space, - and _; not the name of the default list):', guess);
      if (name === null) return;
      name = name.trim();
      if (!name) { say(lblRun, 'No name given: nothing imported.', 'warn'); return; }
      createOwn(name, String(rd.result), function (m) { say(lblRun, 'Imported ' + f.name + ' as ' + m.path + '. It is in the list: "Load selected" sends it.', 'ok'); });
    };
    rd.readAsText(f);
  });
  bSave.addEventListener('click', function () {
    if (!edit.open || edit.kind !== 'own') { say(lblFile, 'A default list is never changed. Use "Save as…" to keep the text under a name of your own.', 'warn'); return; }
    fetch('/api/tm171/write?' + tq() + '&overwrite=1&name=' + encodeURIComponent(edit.name), { method: 'POST', headers: { 'Content-Type': 'text/plain' }, body: area.value }).then(function (r) { return r.json(); }).then(function (m) {
      say(lblFile, m.ok ? 'Saved ' + m.path : 'Could not save: ' + m.error, m.ok ? 'ok' : 'bad');
      if (m.ok) { edit.dirty = false; editShow(); }
    });
  });
  bFromDef.addEventListener('click', function () { if (!edit.open) return; area.value = info.defaultText; edit.dirty = true; editShow(); });
  bReload.addEventListener('click', function () {
    if (!edit.open) return;
    if (edit.kind !== 'own') { area.value = info.defaultText; edit.dirty = false; editShow(); return; }
    fetch('/api/tm171/read?' + tq() + '&name=' + encodeURIComponent(edit.name)).then(function (r) { return r.json(); }).then(function (m) { if (m.ok) { area.value = m.text; edit.dirty = false; editShow(); } else say(lblRun, 'Could not read the file: ' + m.error, 'bad'); });
  });
  var prevProfile = selProfile.value;
  selProfile.addEventListener('change', function (ev) {
    if (edit.dirty && !window.confirm('The box has changes that are not saved. Discard them and change the file?')) { selProfile.value = prevProfile; ev.stopImmediatePropagation(); return; }
    if (edit.dirty) { edit.dirty = false; editShow(); }
    prevProfile = selProfile.value; refreshButtons(); say(lblRun, '', ''); say(lblVer, '', '');
  });

  transport.on('tm171', function (m) {
    if (m.ev === 'log') logLine(m.text, m.level || '');
    else if (m.ev === 'status') say(lblRun, m.text, LEVEL[m.level] || '');
    else if (m.ev === 'ver') say(lblVer, m.text, LEVEL[m.level] || '');
    else if (m.ev === 'busy') { busySeq++; running = m.text === '1'; refreshButtons(); }
    else if (m.ev === 'cur') { setEdit('sensor', '', m.text); }
  });

  function gate() {
    body.disabled = !hostStatus.commandsAllowed;
    banner.textContent = hostStatus.commandsAllowed ? '' : 'Commands are off: nothing can be sent to the sensor (the host was started with --read-only).';
    banner.hidden = hostStatus.commandsAllowed;
    refreshButtons();
  }
  transport.on('status', gate);
  // ---- which sensors exist (the same rules as Protocol's Tm171Targets) ----
  function chassisPort(d) {
    if (d.ImuType !== 1) return 0;
    if (d.BoardSlot1 === 2) return 7;
    if (d.BoardSlot2 === 2) return 2;
    if (d.Tm171RadioEff === 1) return 3;
    return 5;
  }
  function chassisInfo(d) {
    var port = chassisPort(d);
    if (!port) return { ok: false, port: 0, text: 'The chassis IMU is not a TM171 (choose it on the IMU / AIO tab).' };
    return { ok: true, port: port, text: 'Chassis TM171 on Serial' + port + (d.BoardSlot1 === 2 ? ' (AIO slot 1)' : d.BoardSlot2 === 2 ? ' (AIO slot 2)' : port === 3 ? ' (the radio port)' : '') + '.' };
  }
  function knuckleInfo(d) {
    var u = has(d.KinKuart) ? d.KinKuart : 0;
    if (d.KinKtype !== 1) return { ok: false, port: u, text: 'The knuckle IMU is not set to TM171 (AIO tab: Knuckle IMU panel).' };
    if (u < 2 || u > 7) return { ok: false, port: u, text: 'No serial port is chosen for the knuckle IMU (AIO tab).' };
    if (u === 7 && d.BoardSlot1 !== 3) return { ok: false, port: u, text: 'The knuckle IMU is on Serial7, but AIO slot 1 uses that port. Set slot 1 to Empty on the AIO tab, or choose another port, then reboot.' };
    if (u === 2 && d.BoardSlot2 !== 3) return { ok: false, port: u, text: 'The knuckle IMU is on Serial2, but AIO slot 2 uses that port. Set slot 2 to Empty on the AIO tab, or choose another port, then reboot.' };
    var cp = chassisPort(d);
    if (cp && cp === u && (u === 5 || u === 3)) return { ok: false, port: u, text: 'The knuckle IMU is on Serial' + u + ', where the chassis TM171 already is. Choose another port, then reboot.' };
    return { ok: true, port: u, text: 'Knuckle TM171 on Serial' + u + '. (Its TX must also go to the sensor\'s RX; a change of port or type needs a reboot.)' };
  }
  function lit(b, on, can) { b.disabled = !can; b.style.background = on ? '#2e7d32' : ''; b.style.color = on ? '#fff' : ''; b.style.fontWeight = on ? '700' : ''; b.setAttribute('aria-pressed', on ? 'true' : 'false'); }
  function setTarget(t, force) {
    if (t === target) return false;
    if (!force && !discardOk()) return false;
    target = t; edit.open = false; edit.dirty = false; editShow(); say(lblRun, '', ''); say(lblVer, '', ''); area.value = ''; det.open = false;
    fillList(''); loadInfo(null, '');
  }
  bChassis.addEventListener('click', function () { if (!running && avail[0] && avail[0].ok) { picked = true; setTarget(0, false); showHint(); } });
  bKnuckle.addEventListener('click', function () { if (!running && avail[1] && avail[1].ok) { picked = true; setTarget(1, false); showHint(); } });
  function showHint() {
    var a = avail[target];
    lblHint.textContent = !a ? 'No sensor information yet: it comes with the Teensy\'s data.' : (target === 1 ? 'Knuckle: ' : 'Chassis: ') + a.text + ((avail[0] && avail[0].ok && avail[1] && avail[1].ok) ? ' Two TM171 sensors: one is set up at a time; press the other button to change.' : '');
    refreshButtons();
  }
  transport.on('pdiag', function (m) {
    var d = m.d;
    gate();
    if (!has(d.ImuType) && !has(d.KinKtype)) return;
    avail = [chassisInfo(d), knuckleInfo(d)];
    tabs.setVisible('tm171', d.ImuType === 1 || d.KinKtype === 1);
    if (!(avail[target] && avail[target].ok) && avail[1 - target] && avail[1 - target].ok && !running) setTarget(1 - target, true);   // the chosen one is gone: take the one that exists
    showHint();
  });
  fillList('');
  loadInfo();
})();

// panel-vehicle.js — the Vehicle tab (port of BuildVehicleConfigurationTab + the geometry panel of MainForm.Geometry.cs).
// Motor/valve drive, WAS source, vehicle geometry with "Get data from AgOpenGPS profile" and "Verify and store".
// The Steering Brand group is on the CAN tab (panel-can.js), as in the Windows app.
(function () {
  var root = document.getElementById('tab-vehicle');
  var banner = el('div', { class: 'banner muted' });
  var body = el('fieldset');
  root.appendChild(banner); root.appendChild(body);
  function has(v) { return v !== null && v !== undefined; }
  var st = { canTab: false, brand: null, kuart: 0, canPicked: false, motorSel: -1, wasSel: -1, motorIsKeya: true, ptLocked: false, wasSynced: false };

  // --- Motor / valve drive (0 = PWM, 1 = Keya, 2 = CAN valve; the firmware has no motor-drive value 1: Keya = 2, CAN valve = PWM + a CAN brand) ---
  function wasKeyaChecked() { return st.wasSel === 1; }
  window.vehicleState = st;   // read by panel-can.js (motor drive choice, CAN tab check box)
  // The optional tabs follow the radio buttons AT ONCE, not only the next $PDIAG (ShowOptionalTabs in MainForm.Aio.cs):
  // Keya tab = Keya motor (or none chosen and the firmware says Keya), Incremental WAS = WAS source Keya encoder / Knuckle IMU, CAN tab (panel-can.js).
  function updateOptionalTabs() {
    var keyaMotor = st.motorSel === 1 || (st.motorSel !== 0 && st.motorSel !== 2 && st.motorIsKeya);
    tabs.setVisible('keya', keyaMotor);
    tabs.setVisible('incwas', st.wasSel === 1 || st.wasSel === 2);
    if (window.updateCanTab) window.updateCanTab();
  }
  st.updateOptionalTabs = updateOptionalTabs;
  var motor = RadioGroup('Motor/Valve Drive', ['PWM (default)', 'Keya (CAN)', 'CAN valve (see CAN tab)'], function (i) {
    st.motorSel = i;
    // Steg 74: while Keya auto-detect is on, the Teensy selects Keya again as soon as the motor's heartbeat is on CAN3 (the reason Derek had to unplug CAN).
    // Choosing PWM / CAN valve therefore turns auto-detect off FIRST (the setting is on the Keya tab; turn it on again there).
    if (i !== 1 && st.k10Auto === 1) { sendCmd('SETKCAUTO:0'); st.autoOffByPick = true; st.k10Auto = 0; }
    // ... and choosing Keya turns it on again (auto-detect is the wanted default; it is what finds the Keya motor when nothing is chosen)
    if (i === 1 && st.k10Auto === 0) { sendCmd('SETKCAUTO:1'); st.autoOffByPick = false; st.k10Auto = 1; }
    if (i === 0) {
      st.canPicked = false; sendCmd('SETMOTORDRIVETYPE:0');
      if (has(st.brand) && st.brand !== 8) sendCmd('SETBRAND:8');          // SendMotorDrive: a CAN brand is removed again
      dropKeyaWas();
    } else if (i === 1) {
      st.canPicked = false; sendCmd('SETMOTORDRIVETYPE:2');
      if (has(st.brand) && st.brand !== 8) sendCmd('SETBRAND:8');
    } else { st.canPicked = true; sendCmd('SETMOTORDRIVETYPE:0'); dropKeyaWas(); }
    updateEnable(); updateOptionalTabs();
  });
  function dropKeyaWas() { if (wasKeyaChecked()) { sendCmd('SETWASSOURCE:0'); st.wasSel = 0; was.check(0); } }

  // --- WAS source (0 normal, 1 Keya encoder, 2 knuckle IMU) ------------------------------------------------------
  var was = RadioGroup('WAS Source', ['Normal (default)', 'Keya encoder', 'Knuckle IMU'], function (i) {
    st.wasSel = i; sendCmd('SETWASSOURCE:' + i);
    if (i !== 2 && st.kuart > 0) sendCmd('SETKINKUART:0');   // ClearKnuckleSetup: a WAS source other than the knuckle IMU frees the port
    updateEnable(); updateOptionalTabs();
  });
  var autoLine = el('div', { class: 'line muted' }); autoLine.hidden = true; motor.root.appendChild(autoLine);
  motor.setRevertReason(function (want, got) {
    return (want !== 1 && got === 1 && st.k10Autosw) ? 'Keya was selected automatically (its heartbeat is on CAN3). Auto-detect is switched off when you choose PWM / CAN valve; if this persists the Teensy may not have taken it yet - check the Keya tab.' : '';
  });
  motor.tagReboot(0); motor.tagReboot(1); motor.tagReboot(2); was.tagReboot(0); was.tagReboot(1);   // Steg 67: motor drive type and WAS source (normal / Keya encoder) are read at start-up; the knuckle IMU option is not
  function updateEnable() {
    var keyaMotor = st.motorSel === 1 || (st.motorSel === -1 && st.motorIsKeya);
    was.setEnabled(1, !st.ptLocked && (keyaMotor || st.wasSel === 1));
    was.setEnabled(2, !st.ptLocked);
  }

  // --- Vehicle geometry -----------------------------------------------------------------------------------------------
  var R = { wb: [0.5, 6.0], tr: [0.0, 4.0], a: [-3.0, 5.0], b: [-3.0, 3.0], h: [0.0, 6.0] };
  var numWb = NumSetting({ label: 'Wheelbase L [m] (= AOG)', lo: R.wb[0], hi: R.wb[1], dec: 4, command: 'SETKINWHEELBASE:' });
  var numTr = NumSetting({ label: 'Track width [m]', lo: R.tr[0], hi: R.tr[1], dec: 4, command: 'SETKINTRACK:' });
  var numA = NumSetting({ label: 'Antenna ahead a [m]', lo: R.a[0], hi: R.a[1], dec: 4, command: 'SETKINANTA:' });
  var numB = NumSetting({ label: 'Antenna sideways b [m] (+ = right)', lo: R.b[0], hi: R.b[1], dec: 4, command: 'SETKINANTB:' });
  var numH = NumSetting({ label: 'Antenna height h [m] (= AOG)', lo: R.h[0], hi: R.h[1], dec: 4, command: 'SETKINANTH:' });
  var geo = { avail: false, side: null, sideSynced: false };
  var side = RadioGroup('Knuckle IMU sits on', ['Centre / unknown', 'Left wheel', 'Right wheel'], function (i) {
    if (!geo.avail) { say(lblAll, 'No data from the Teensy (not connected, or not reported by the firmware)', 'warn'); return; }
    geo.sideSynced = true; sendCmd('SETKINSIDE:' + i);
  });
  var lblProfile = el('div', { class: 'line' }), lblAll = el('div', { class: 'line' });
  function say(lbl, text, cls) { lbl.textContent = text; lbl.className = 'line ' + (cls || ''); lbl.hidden = !text; }
  lblProfile.hidden = true; lblAll.hidden = true;

  var file = el('input', { type: 'file', accept: '.xml,.json,text/xml,application/xml,application/json' }); file.hidden = true;
  var bProfile = el('button', { type: 'button', class: 'secondary', text: 'Get data from AgOpenGPS / AgOpenWeb profile...' });
  bProfile.addEventListener('click', function () { file.value = ''; file.click(); });
  function f2(v) { return Number(v).toFixed(2); }
  file.addEventListener('change', function () {
    var f = file.files && file.files[0]; if (!f) return;
    var rd = new FileReader();
    rd.onerror = function () { say(lblProfile, 'Could not read the profile.', 'bad'); };
    rd.onload = function () {
      fetch('/api/aogprofile', { method: 'POST', headers: { 'Content-Type': 'text/plain' }, body: rd.result })
        .then(function (r) { return r.json(); })
        .then(function (j) {
          if (!j.ok) { say(lblProfile, 'Could not read the profile: ' + j.error, 'bad'); return; }
          var p = j.p, names = [];
          if (Object.keys(p).length === 0) { say(lblProfile, 'No vehicle settings found in that file.', 'bad'); return; }
          if (has(p.wheelbase)) { numWb.load(p.wheelbase); names.push('wheelbase ' + f2(p.wheelbase)); }
          if (has(p.track)) { numTr.load(p.track); names.push('track ' + f2(p.track)); }
          if (has(p.ant_a)) { numA.load(p.ant_a); names.push('antenna a ' + f2(p.ant_a)); }
          if (has(p.ant_b)) { numB.load(p.ant_b); names.push('antenna b ' + (p.ant_b > 0 ? '+' : '') + f2(p.ant_b) + ' (+ = right)'); }
          if (has(p.ant_h)) { numH.load(p.ant_h); names.push('antenna height ' + f2(p.ant_h)); }
          var txt = names.length ? 'Filled in (not sent yet): ' + names.join(', ') + '.  ' : 'No geometry in this file (steer settings only).  ', refs = [];
          [['cpd', 'counts/deg'], ['ackerman', 'Ackerman'], ['kp', 'Kp'], ['min_pwm', 'min PWM'], ['high_pwm', 'max PWM']].forEach(function (k) {
            if (has(p[k[0]])) refs.push(k[1] + ' ' + Math.round(p[k[0]]));
          });
          if (refs.length) txt += 'For reference (AOG): ' + refs.join(', ') + '.  ';
          if (names.length) txt += 'Check the values, pick the knuckle IMU side, then press Verify and store geometry on Teensy (EEPROM).';
          say(lblProfile, txt, '');
          if (has(p.ackerman) && p.ackerman !== 100 && has(p.track))
            window.alert('The AOG profile has Ackerman = ' + Math.round(p.ackerman) + ' (not 100). The geometry here does the Ackermann conversion itself, so keep AOG\'s Ackerman at 100 while testing, or the corrections add up twice.');
        })
        .catch(function (e) { say(lblProfile, 'Could not read the profile: ' + e.message, 'bad'); });
    };
    rd.readAsText(f);
  });

  function near(cur, want) { return has(cur) && Math.abs(cur - want) <= 0.006; }
  var bAll = el('button', { type: 'button', text: 'Verify and store geometry on Teensy (EEPROM)' });
  bAll.addEventListener('click', function () {
    if (!geo.avail) { say(lblAll, 'No data from the Teensy (not connected, or not reported by the firmware)', 'warn'); return; }
    var fields = [['Wheelbase', numWb, R.wb, 'SETKINWHEELBASE:'], ['Track', numTr, R.tr, 'SETKINTRACK:'], ['Antenna a', numA, R.a, 'SETKINANTA:'],
                  ['Antenna b', numB, R.b, 'SETKINANTB:'], ['Antenna height', numH, R.h, 'SETKINANTH:']], vals = [];
    for (var i = 0; i < fields.length; i++) {
      var t = fields[i][1].entry().trim().replace(',', '.'), v = parseFloat(t);
      if (t === '' || isNaN(v)) { say(lblAll, fields[i][0] + ': not a number.', 'bad'); return; }
      if (v < fields[i][2][0] || v > fields[i][2][1]) { say(lblAll, fields[i][0] + ': must be between ' + fields[i][2][0] + ' and ' + fields[i][2][1] + '.', 'bad'); return; }
      vals.push(v);
    }
    var sideIdx = side.selected(); if (sideIdx < 0) sideIdx = 0;
    var cmds = fields.map(function (f, i) { return f[3] + String(+vals[i].toFixed(4)); });
    cmds.push('SETKINSIDE:' + sideIdx);
    geo.sideSynced = true;
    sendCmds(cmds, 80);
    say(lblAll, 'Sent - verifying...', 'warn');
    setTimeout(function () {   // the Teensy confirms in its next $PDIAG
      var d = pdiag || {}, bad = [];
      if (!near(d.KinWheelbase, vals[0])) bad.push('wheelbase');
      if (!near(d.CalTrack, vals[1])) bad.push('track');
      if (!near(d.CalAnta, vals[2])) bad.push('antenna a');
      if (!near(d.CalAntb, vals[3])) bad.push('antenna b');
      if (has(d.RmAntH) && !near(d.RmAntH, vals[4])) bad.push('antenna height');   // old firmware (before kin35) does not report it
      if (d.CalSide !== sideIdx) bad.push('side');
      if (bad.length) say(lblAll, 'NOT confirmed by Teensy: ' + bad.join(', '), 'bad');
      else say(lblAll, 'Verified - stored in Teensy EEPROM', 'ok');
    }, 2500 + 80 * 6);
  });

  var geoGroup = el('fieldset', { class: 'group' }, [el('legend', { text: 'VEHICLE GEOMETRY (used for incremental WAS)' }),
    el('div', { class: 'line muted', text: 'Wheelbase is also used by the Keya/AOG scaling; the rest only by the kinematic estimate (0 = off). Antenna: metres AHEAD of the rear axle (a) and sideways (b, + = RIGHT of the centre line); height h above the ground (as in AOG), used by the roll check in the Temporary tab. Leave 0 / Centre when unknown; nothing changes then.' }),
    el('div', { class: 'btnRow' }, [bProfile, file]), lblProfile,
    numWb.root, numTr.root, numA.root, numB.root, numH.root, side.root,
    el('div', { class: 'btnRow' }, [bAll]), lblAll]);

  var cbCan = el('input', { type: 'checkbox' });
  cbCan.addEventListener('change', function () { st.canTab = cbCan.checked; if (window.updateCanTab) window.updateCanTab(); });
  st.setCanTab = function (on) { cbCan.checked = on; st.canTab = on; };
  var canRow = el('label', null, [cbCan, document.createTextNode(' CAN engage button (shows CAN tab)')]);
  // Steg 100 (kin51): WAS disengage from the WAS error (virtual turn sensor). The tick is the firmware's own setting (SETWDET); the WAS disengage tab shows while it is on.
  var cbWd = el('input', { type: 'checkbox' }), lblWd = el('span', { class: 'warn' }), wdHold = 0;
  cbWd.addEventListener('change', function () {
    if (!has(st.wdOn)) { cbWd.checked = false; lblWd.textContent = ' No data from the Teensy (not connected, or firmware older than kin51)'; return; }
    lblWd.textContent = ''; wdHold = Date.now() + 3000; st.wdOn = cbWd.checked ? 1 : 0;
    sendCmd('SETWDET:' + (cbWd.checked ? '1' : '0')); tabs.setVisible('wasdet', cbWd.checked);
  });
  var wdRow = el('label', null, [cbWd, document.createTextNode(' Detect manual steering from the WAS error (shows the WAS disengage tab; off by default, not tested on a vehicle)'), lblWd]);
  // Reference: what the tick is and where it comes from (links open the AOG forum threads)
  function link(href, text) { return el('a', { href: href, target: '_blank', rel: 'noopener noreferrer', text: text }); }
  var wdRef = el('div', { class: 'line muted' }, [
    document.createTextNode('Software "virtual turn sensor" (needs no Keya encoder, pressure or turn sensor). Reference: bricbric, '),
    link('https://discourse.agopengps.com/t/virtual-turn-sensor-for-electric-motor/15265', 'Virtual turn sensor for electric motor'),
    document.createTextNode('; CQuick, '),
    link('https://discourse.agopengps.com/t/fight-detection-in-software/9898', 'Fight detection in software'),
    document.createTextNode('.')]);
  wdRef.style.marginLeft = '22px';
  // the WAS disengage tick is a small panel of its own under Motor/Valve Drive and WAS Source, above the vehicle geometry (Steg 100)
  var wdGroup = el('fieldset', { class: 'group' }, [el('legend', { text: 'WAS DISENGAGE' }), wdRow, wdRef]);
  [el('div', { class: 'groups' }, [motor.root, was.root]), canRow, wdGroup, geoGroup].forEach(function (n) { body.appendChild(n); });

  function gate() {
    st.ptLocked = pdiag && pdiag.GnssPassthrough === 1;
    body.disabled = !hostStatus.commandsAllowed;
    geoGroup.disabled = st.ptLocked;
    banner.textContent = !hostStatus.commandsAllowed ? 'Commands are off: values are shown, nothing can be changed (the host was started with --read-only).'
      : st.ptLocked ? 'GNSS passthrough is on: the vehicle geometry and the WAS sources Keya encoder / Knuckle IMU are disabled.' : '';
    banner.hidden = banner.textContent === '';
    updateEnable();
  }
  transport.on('status', gate);
  transport.on('pdiag', function (m) {
    var d = m.d;
    st.brand = has(d.Brand) ? d.Brand : null; st.kuart = has(d.KinKuart) ? d.KinKuart : 0;
    st.k10Auto = has(d.K10Auto) ? d.K10Auto : null; st.k10Autosw = has(d.K10Autosw) && d.K10Autosw !== 0;
    var autoMsg = '';
    if (st.k10Autosw) autoMsg = 'Keya was selected automatically (heartbeat on CAN3, this session only, not saved). Choosing PWM or CAN valve turns Keya auto-detect off; choosing Keya turns it on.';
    else if (st.autoOffByPick && st.k10Auto === 0) autoMsg = 'Keya auto-detect (CAN3) was switched off so that your choice stays. It comes on again when you choose Keya (or on the Keya tab).';
    else if (st.k10Auto === 1) st.autoOffByPick = false;
    autoLine.textContent = autoMsg; autoLine.hidden = autoMsg === '';
    if (has(d.MotorDriveType)) {
      // Keya -> Keya; otherwise a CAN brand (not 8 = none) means CAN valve; else PWM. A CAN pick made here is kept until a brand arrives.
      var br = has(d.Brand) ? d.Brand : 8;
      if (br !== 8) st.canPicked = false;
      st.motorSel = d.MotorDriveType === 2 ? 1 : (br !== 8 || st.canPicked) ? 2 : 0;
      motor.check(st.motorSel);
    }
    st.motorIsKeya = !has(d.MotorDriveType) || d.MotorDriveType === 2;
    if (has(d.WasSource) && d.WasSource >= 0 && d.WasSource <= 2) { st.wasSel = d.WasSource; was.check(d.WasSource); }
    updateOptionalTabs();
    if (has(d.WdOn)) { st.wdOn = d.WdOn; if (Date.now() > wdHold) { cbWd.checked = d.WdOn === 1; lblWd.textContent = ''; tabs.setVisible('wasdet', d.WdOn === 1); } }

    geo.avail = has(d.CalTrack);
    if (has(d.KinWheelbase)) { numWb.update(d.KinWheelbase); numWb.syncOnce(d.KinWheelbase); }
    if (has(d.CalTrack)) { numTr.update(d.CalTrack); numTr.syncOnce(d.CalTrack); }
    if (has(d.CalAnta)) { numA.update(d.CalAnta); numA.syncOnce(d.CalAnta); }
    if (has(d.CalAntb)) { numB.update(d.CalAntb); numB.syncOnce(d.CalAntb); }
    if (has(d.RmAntH)) { numH.update(d.RmAntH); numH.syncOnce(d.RmAntH); }
    if (has(d.CalSide) && !geo.sideSynced && d.CalSide >= 0 && d.CalSide <= 2) { side.check(d.CalSide); geo.sideSynced = true; }
    gate();
  });
  gate();
})();

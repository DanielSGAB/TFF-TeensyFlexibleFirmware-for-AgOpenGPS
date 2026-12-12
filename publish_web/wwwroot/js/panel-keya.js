// panel-keya.js — the Keya tab (port of MainForm.Keya.cs): soft engage, backlash, override cutout.
// The tab is shown only with the Keya motor (Vehicle tab); its panels are disabled otherwise, as in WinForms.
(function () {
  var root = document.getElementById('tab-keya');
  var banner = el('div', { class: 'banner muted' });
  var body = el('fieldset');
  root.appendChild(banner); root.appendChild(body);
  function has(v) { return v !== null && v !== undefined; }
  function say(lbl, text, cls) { lbl.textContent = text; lbl.className = 'line ' + (cls || ''); lbl.hidden = !text; }
  var BACKLASH_DEFAULT = 0.15;
  var avail = { soft: false, kc: false, k10: false }, softSynced = false;
  var REASONS = { 0: 'none', 1: 'motor current', 2: 'motor turned against command', 3: 'motor turned without command', 4: 'motor heartbeat lost', 5: 'Keya hard fault' };
  function reason(r) { return has(r) && REASONS[r] !== undefined ? REASONS[r] : '?'; }

  // --- soft engage ---------------------------------------------------------------------------------------------
  var lblSoft = el('div', { class: 'line' }); lblSoft.hidden = true;
  var soft = RadioGroup('KEYA SOFT ENGAGE', ['Off', '1 soft (0.5°)', '2 (1°)', '3 (2°)', '4 very soft (3°)'], function (i) {
    if (!avail.soft) { say(lblSoft, 'No data from the Teensy (not connected, or not reported by the firmware)', 'warn'); return; }
    softSynced = true; sendCmd('SETKINKEYASOFT:' + i);
  });
  var softDefStatus = el('div', { class: 'line' }); softDefStatus.hidden = true;
  var softPanel = el('fieldset', { class: 'group' }, [el('legend', { text: 'KEYA SOFT ENGAGE' }),
    el('div', { class: 'line muted', text: 'Keya soft engage - ramps the \'Min to move\' in over a small angle error (stops the ±Min flipping).' }),
    soft.root, lblSoft,
    DefaultButtons(function () { return [{ ctl: null, value: 0, cmd: 'SETKINKEYASOFT:0' }]; }, 'Set Keya soft engage to the default (Off)?\nThis overwrites the stored value.', softDefStatus, false), softDefStatus]);
  soft.root.querySelector('legend').remove(); soft.root.style.border = '0'; soft.root.style.padding = '0';   // the panel's legend is enough

  // --- backlash --------------------------------------------------------------------------------------------------
  var numBl = NumSetting({ label: 'Backlash b [deg]', lo: 0, hi: 5, dec: 4, command: 'SETKINBACKLASH:' });
  numBl.showStartDefault(0.15);
  window.keyaBacklashCtl = numBl;   // the Incremental WAS defaults fill this entry too (as in WinForms)
  var blStatus = el('div', { class: 'line' }); blStatus.hidden = true;
  var blPanel = el('fieldset', { class: 'group' }, [el('legend', { text: 'KEYA BACKLASH  -  play in the steering linkage, applied by the kinematic model' }),
    el('div', { class: 'line muted', text: 'Play in the steering linkage. 0 = off. The firmware applies ±b/2 by movement direction.' }), numBl.root,
    DefaultButtons(function () { return [{ ctl: numBl, value: BACKLASH_DEFAULT, cmd: 'SETKINBACKLASH:' + BACKLASH_DEFAULT }]; },
      'Send the default Keya backlash (' + BACKLASH_DEFAULT + ' deg) to the Teensy?\nThis overwrites the stored value.', blStatus), blStatus]);

  // --- override cutout ------------------------------------------------------------------------------------------------
  var lblAvail = el('div', { class: 'line' });
  var lblCur = el('div', { class: 'line pre', text: 'Motor current reading: --' }), lblMotion = el('div', { class: 'line pre', text: 'Motor speed (raw): --    Last command: --' });
  var lblLast = el('div', { class: 'line pre', text: 'Releases so far: --    Last reason: --' }), lblWould = el('div', { class: 'line', text: 'Encoder detector: --' });
  var cbEnc = el('input', { type: 'checkbox' }), lblEnc = el('span', { class: 'ok' });
  cbEnc.addEventListener('change', function () {
    if (!avail.kc) { say(lblEnc, 'No data from the Teensy', 'warn'); return; }
    sendCmd('SETKCENC:' + (cbEnc.checked ? '1' : '0'));
  });
  function flagBox(text, cmd) {
    var cb = el('input', { type: 'checkbox' }), st = el('span');
    cb.addEventListener('change', function () {
      if (!avail.k10) { say(st, 'No data from the Teensy (not connected, or not reported by the firmware)', 'warn'); return; }
      sendCmd(cmd + (cb.checked ? '1' : '0'));
    });
    return { cb: cb, row: el('label', null, [cb, document.createTextNode(' ' + text), st]) };
  }
  var hbl = flagBox('Release steering when the motor heartbeat is lost (while engaged)', 'SETKCHBL:');
  var flt = flagBox('Release steering on a Keya hard fault (over-current, voltage, hall, ...)', 'SETKCFLT:');
  var lblTrips = el('div', { class: 'line muted' });
  function kcParam(label, lo, hi, cmd) {
    return NumSetting({ label: label, lo: lo, hi: hi, dec: 0, command: cmd, guard: function () { if (!avail.kc) { say(lblAvail, 'No data from the Teensy - setting not sent.', 'warn'); return false; } return true; } });
  }
  var numSpd = kcParam('Speed threshold (raw)', 10, 3000, 'SETKCSPD:'), numMs = kcParam('Hold time [ms]', 50, 2000, 'SETKCMS:'), numMin = kcParam('No-command level', 0, 100, 'SETKCMIN:');
  numSpd.showStartDefault(100); numMs.showStartDefault(250); numMin.showStartDefault(20);
  var kcStatus = el('div', { class: 'line' }); kcStatus.hidden = true;
  var kcPanel = el('fieldset', { class: 'group' }, [el('legend', { text: 'KEYA OVERRIDE CUTOUT  -  release steering when the driver pulls the wheel' }), lblAvail,
    el('div', { class: 'line muted', text: 'Current method (the proven one): tick "Current sensor" in AgOpenGPS and set "Pulse count max" to a value above the normal reading while steering but below the reading you get when pulling the wheel. The threshold is set in AgOpenGPS, not here. Encoder method (optional, off by default): releases when the motor is turned against the command or turns without a command. NOT tested on hardware - watch the numbers below first.' }),
    lblCur, lblMotion, lblLast, lblWould,
    el('label', null, [cbEnc, document.createTextNode(' Active encoder disengage support '), lblEnc]), hbl.row, flt.row, lblTrips,
    numSpd.root, numMs.root, numMin.root,
    el('div', { class: 'line muted', text: 'Speed threshold: how fast the motor shaft must turn (raw heartbeat units) before the encoder method reacts. Hold time: how long the condition must hold before release (shorter = quicker but easier to trigger by mistake). No-command level: steering command (0-255) at or below this counts as \'no command\'.' }),
    DefaultButtons(function () {
      return [{ ctl: numSpd, value: 100, cmd: 'SETKCSPD:100' }, { ctl: numMs, value: 250, cmd: 'SETKCMS:250' }, { ctl: numMin, value: 20, cmd: 'SETKCMIN:20' },
              { ctl: null, cmd: 'SETKCENC:0' }, { ctl: null, cmd: 'SETKCHBL:1' }, { ctl: null, cmd: 'SETKCFLT:1' }];
    }, 'Send the default override cutout settings to the Teensy?\n\nSpeed threshold 100, hold time 250 ms, no-command level 20, encoder method OFF, release on lost heartbeat ON, release on hard fault ON.\nThis overwrites the stored values. The current threshold (Pulse count max) is set in AgOpenGPS and is not touched.', kcStatus), kcStatus]);

  // Steg 92: what is normally left at its default goes into the Advanced box; the cutout readings stay visible
  var advKc = el('fieldset', { class: 'group' }, [el('legend', { text: 'ENCODER METHOD, HEARTBEAT / FAULT RELEASE AND THRESHOLDS' })]);
  (function () { var kids = Array.prototype.slice.call(kcPanel.childNodes); kids.slice(kids.indexOf(lblWould)).forEach(function (n) { advKc.appendChild(n); }); })();
  var advBox = AdvancedBox([softPanel, blPanel, advKc], 'keya');
  var panels = [softPanel, blPanel, kcPanel, advKc];
  var note = el('div', { class: 'line muted', text: 'KEYA  -  motor settings. This tab is active only when Motor / valve drive = Keya motor on the Vehicle tab.' });
  [note, kcPanel, advBox].forEach(function (n) { body.appendChild(n); });

  function gate() {
    body.disabled = !hostStatus.commandsAllowed;
    banner.textContent = hostStatus.commandsAllowed ? '' : 'Commands are off: values are shown, nothing can be changed (the host was started with --read-only).';
    banner.hidden = banner.textContent === '';
  }
  transport.on('status', gate);
  transport.on('pdiag', function (m) {
    var d = m.d; gate();
    var keya = !has(d.MotorDriveType) || d.MotorDriveType === 2;
    panels.forEach(function (p) { p.disabled = !keya; });

    avail.soft = has(d.CalSoft);
    if (avail.soft && !softSynced && d.CalSoft >= 0 && d.CalSoft <= 4) { soft.check(d.CalSoft); softSynced = true; }
    if (has(d.KinBacklash)) { numBl.update(d.KinBacklash); numBl.syncOnce(d.KinBacklash); }

    avail.kc = has(d.KcEnc);
    if (!avail.kc) say(lblAvail, 'No data from the Teensy (not connected, or not reported by the firmware) - settings are not sent.', 'warn');
    else {
      say(lblAvail, 'Firmware reports the cutout fields.', 'ok');
      cbEnc.checked = d.KcEnc !== 0;
      lblCur.textContent = 'Motor current reading: ' + d.KcCur + '   (same scale as AgOpenGPS "Pulse count max")';
      lblMotion.textContent = 'Motor speed (raw): ' + d.KcSpeed + '    Last command: ' + d.KcCmd;
      lblLast.textContent = 'Releases so far: ' + d.KcTrips + '    Last reason: ' + reason(d.KcReason);
      var sgn = d.KcRelsign === 1 ? 'same sign as command' : d.KcRelsign === -1 ? 'opposite sign to command' : d.KcRelsign === 0 ? 'not learned yet (drive with steering engaged)' : '--';
      lblWould.textContent = 'Encoder detector would have released ' + d.KcWould + ' times (last: ' + reason(d.KcWouldReason) + ').  Speed vs command: ' + sgn + '.';
      [[numSpd, d.KcSpd], [numMs, d.KcMs], [numMin, d.KcMin]].forEach(function (p) { if (has(p[1])) { p[0].update(p[1]); p[0].syncOnce(p[1]); } });
    }
    avail.k10 = has(d.K10Auto);
    if (avail.k10) {
      hbl.cb.checked = (d.K10Hbl || 0) !== 0; flt.cb.checked = (d.K10Flt || 0) !== 0;
      lblTrips.textContent = 'Releases because of lost heartbeat: ' + d.K10HblTrips + '    because of Keya fault: ' + d.K10FltTrips;
    } else lblTrips.textContent = '';
  });
  gate();
})();

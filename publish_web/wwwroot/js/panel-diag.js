// panel-diag.js — STEERING DIAGNOSTICS on the Incremental WAS tab (port of MainForm.Diagnostics.cs, Steg 44):
// why does the motor not move (steering state + checks), Keya auto-detect, and the calibration suggestions
// (counts per degree, knuckle angle scale, Ackerman). Nothing is changed automatically.
(function () {
  var root = document.getElementById('tab-incwas');
  function has(v) { return v !== null && v !== undefined; }
  function say(lbl, text, cls) { lbl.textContent = text; lbl.className = 'line pre ' + (cls || ''); lbl.hidden = !text; }
  function f(v, n) { return Number(v).toFixed(n); }
  function sgn(v, n) { return (v < 0 ? '-' : '+') + Math.abs(v).toFixed(n); }
  function L(cls) { return el('div', { class: 'line pre ' + (cls || '') }); }

  // Steg 94: the texts come from the host (GET /api/diag-texts = DiagTexts in TeensyTool.Protocol), one copy for the Windows app and this page.
  var HOLD = {}, FAULTS = [];
  fetch('/api/diag-texts').then(function (r) { return r.json(); }).then(function (j) { HOLD = j.hold; FAULTS = j.faults; }).catch(function () { /* host not up yet: the state shows "Unknown state." until the next load */ });

  var lblAvail = L('warn'), lblAutoSt = L('ok'), lblAutoSw = L('warn');
  var cbAuto = el('input', { type: 'checkbox' });
  var autoRow = el('label', {}, [cbAuto, document.createTextNode(' Auto-detect Keya motor on CAN3 (starts CAN at boot, selects Keya when its heartbeat is seen)'), RebootTag()]);
  var k10Avail = false, updating = false;
  cbAuto.addEventListener('change', function () {
    if (updating) return;
    if (!k10Avail) { say(lblAutoSt, 'No data from the Teensy (not connected, or not reported by the firmware)', 'warn'); cbAuto.checked = !cbAuto.checked; return; }
    sendCmd('SETKCAUTO:' + (cbAuto.checked ? '1' : '0'));
    say(lblAutoSt, 'RESTART TEENSY to apply!', 'warn');
  });

  var lblCalState = L(), lblCalNow = L(), lblCpd = L('muted'), lblKs = L('muted'), lblAck = L('muted'), lblCalSt = L('ok');
  var bKs = el('button', { type: 'button', class: 'secondary', text: 'Use as Knuckle angle scale' });
  bKs.disabled = true;
  var calKs = null, prevUptime = null, tkMin = null, tkMax = null;
  bKs.addEventListener('click', function () {
    if (calKs === null) return;
    var v = Math.max(0.8, Math.min(1.2, calKs)).toFixed(3);
    sendCmd('SETKINKSCALE:' + v);    // the host logs "CAL knuckle scale ... sent to the Teensy" itself
    say(lblCalSt, 'Knuckle angle scale = ' + v, 'ok');
  });

  var lblState = el('div', { class: 'line pre strong', text: 'Steering state: --' });
  var rows = {};
  ['run', 'adc', 'can', 'aog', 'speed', 'hb', 'fault', 'tx'].forEach(function (k) { rows[k] = L(); });
  function put(k, ok, text) { say(rows[k], (ok ? '✓ ' : '✗ ') + text, ok ? 'ok' : 'bad'); }
  function plain(k, text, cls) { say(rows[k], text, cls || ''); }

  var box = el('fieldset', { class: 'group' }, [el('legend', { text: 'STEERING DIAGNOSTICS  -  why does the motor not move?' }),
    lblAvail, autoRow, lblAutoSt,
    el('div', { class: 'line muted', text: 'Quick start (above) uses the angle since power-up and ASSUMES THE WHEELS ARE STRAIGHT AT POWER-UP. Needs knuckle/chassis yaw signs (or the Keya encoder sign) set manually. Releases steering if the angle error stays above 20 deg for 1 s. Keep the tractor slow and be ready to take over.' }),
    lblAutoSw,
    el('div', { class: 'line strong', text: 'CALIBRATION SUGGESTIONS' }),
    el('div', { class: 'line muted', text: 'Start with the wheels straight, drive and make a few good turns both ways (a figure of eight is enough, at least about 5 km/h) until the state is Established (slow drift compensation). The Teensy measures how the sensor angle compares with the angle the vehicle really turns (kinematic model) and suggests values. Nothing is changed automatically: type the values into AgOpenGPS yourself (counts per degree, Ackerman) and repeat; when the settings are right the suggestion comes out the same as the value you set. The wheelbase must be the same as in AgOpenGPS, otherwise the suggestion is wrong by the same factor.' }),
    lblCalState, lblCalNow, lblCpd, lblKs, lblAck, el('div', { class: 'btnRow' }, [bKs]), lblCalSt, lblState,
    rows.run, rows.adc, rows.can, rows.aog, rows.speed, rows.hb, rows.fault, rows.tx]);
  root.appendChild(box);

  function updateDg(d) {
    if (has(d.K10Auto)) cbAuto.checked = d.K10Auto !== 0;
    if (!has(d.DgRun)) {
      say(lblAvail, 'No data from the Teensy (not connected, or not reported by the firmware).', 'warn');
      lblState.textContent = 'Steering state: --'; lblState.className = 'line pre strong';
      Object.keys(rows).forEach(function (k) { say(rows[k], '', ''); });
      return;
    }
    say(lblAvail, '', '');
    var keya = d.MotorDriveType === 2;
    var h = HOLD[has(d.DgHold) ? d.DgHold : -1] || ['Unknown state.', 'warn'];
    var spd = (d.DgSpeed10 || 0) / 10;
    var txt = h[0] + (d.DgHold === 5 ? ' The module sees ' + f(spd, 1) + ' km/h.' : '');
    lblState.textContent = 'Steering state: ' + txt; lblState.className = 'line pre strong ' + h[1];

    put('run', d.DgRun === 1, 'Autosteer in the Teensy: ' + (d.DgRun === 1 ? 'running' : 'NOT running'));
    if (d.DgAdc === 1) put('adc', true, 'ADS1115 (WAS chip): found');
    else if (d.DgRun === 1) plain('adc', '• ADS1115 (WAS chip): not found - not needed, WAS source is Keya encoder / knuckle IMU');
    else put('adc', false, 'ADS1115 (WAS chip): NOT found - autosteer is switched off when it is missing (unless WAS source is Keya encoder / knuckle IMU)');
    var a = has(d.DgAogAge) ? d.DgAogAge : -1;
    put('aog', a >= 0 && a < 1000, 'Steer data from AgOpenGPS: ' + (a < 0 ? 'never received' : 'last ' + a + ' ms ago'));
    plain('speed', '• Speed seen by the module: ' + f(spd, 1) + ' km/h');
    if (keya) {
      put('can', d.DgCan === 1, 'CAN started at boot: ' + (d.DgCan === 1 ? 'yes' : 'NO - restart the Teensy after choosing Keya'));
      var hb = has(d.DgHbAge) ? d.DgHbAge : -1;
      put('hb', hb >= 0 && hb < 1000, 'Keya heartbeat: ' + (hb < 0 ? 'never received' : 'last ' + hb + ' ms ago'));
      var fb = d.DgFault || 0;
      var names = FAULTS.filter(function (x) { return (fb & x[0]) !== 0; }).map(function (x) { return x[1]; }).join(', ') || 'none';
      plain('fault', '• Keya fault bits: 0x' + ('0000' + fb.toString(16).toUpperCase()).slice(-4) + ' (' + names + ')', fb === 0 ? '' : 'warn');
      plain('tx', '• Keya commands sent: ' + (has(d.DgTx) ? d.DgTx : 0) + '   last command: ' + (has(d.KcCmd) ? d.KcCmd : '--'));
    } else {
      plain('can', '• CAN / Keya: not selected as motor drive', 'muted');
      plain('hb', ''); plain('fault', ''); plain('tx', '');
    }
    if (!has(d.K10Auto)) say(lblAutoSw, 'No data from the Teensy (not connected, or not reported by the firmware).', 'warn');
    else if ((d.K10Autosw || 0) !== 0) say(lblAutoSw, 'Keya was detected automatically and selected for this session only (not saved). Set motor drive = Keya on the Vehicle tab to keep it.', 'warn');
    else if ((d.K10Busseen || 0) !== 0) say(lblAutoSw, 'Keya heartbeat seen on CAN3.', 'ok');
    else say(lblAutoSw, '', '');
  }

  var HCPD = 'COUNTS PER DEGREE (Keya encoder, set in AgOpenGPS):  ';
  var HKS = 'KNUCKLE ANGLE SCALE (knuckle IMU, set here):  ';
  var HACK = 'ACKERMAN (set in AgOpenGPS):  ';
  function updateCal(d) {
    if (!has(d.CalPrior)) {
      say(lblCalState, 'No data from the Teensy (not connected, or not reported by the firmware).', 'warn');
      say(lblCalNow, '', '');
      say(lblCpd, HCPD + 'now --   suggested --', 'muted'); say(lblKs, HKS + 'now --   suggested --', 'muted'); say(lblAck, HACK + 'now --   suggested --', 'muted');
      bKs.disabled = true; calKs = null;
      return;
    }
    if (has(d.CalUptime)) {
      if (prevUptime !== null && d.CalUptime + 2 < prevUptime) { tkMin = tkMax = null; }   // the host writes the log line
      prevUptime = d.CalUptime;
    }
    var names = ['Initiating', 'Established - fast drift compensation (adjusting)', 'Established - slow drift compensation'];
    var pri = ['no prior', 'prior not judged yet', 'started straight (confirmed)', 'did NOT start straight (start with the wheels straight next time)'];
    var st = has(d.KinState) ? d.KinState : -1;
    var extra = (d.CalDemoted || 0) !== 0 ? ' - demoted, re-adjusting' : '';
    if ((d.CalStay || 0) !== 0) extra += '  [TEST MODE: stay in Established - fast drift compensation]';
    var pr = d.CalPrior;
    var stateTxt = 'State ' + (st >= 0 && st < 3 ? names[st] : '?') + extra + '.  Power-up: ' + (pr >= 0 && pr < 4 ? pri[pr] : '?') + '.  Agreement '
      + f((d.CalInnovRms || 0) / 100, 2) + '° RMS, offset steady ' + (d.CalStableS || 0) + ' s, driving ' + (d.CalMovingS || 0) + ' s.';

    var cpd = d.CalCpd || 0, ack = has(d.CalAck) ? d.CalAck : 1, wasoff = d.CalWasoff || 0;
    var now = 'Steer Angle Sensor Zero in AgOpenGPS: ' + wasoff + ' counts.' + (has(d.KinWheelbase) ? '  Wheelbase used here: ' + f(d.KinWheelbase, 2) + ' m (must equal AgOpenGPS).' : '');
    var warn = false, red = false;
    if (Math.abs(wasoff) > 5) { now += '\n!! With kinematics on the zero is learned automatically: set Steer Angle Sensor Zero to 0 in AgOpenGPS (a value here is added on top as an error).'; warn = true; }
    if (!(ack >= 0.6 && ack <= 1.4)) { now += '\n!! Ackerman ' + f(ack * 100, 0) + ' % is far from 100 %: leave it at 100 % until the state is Established (slow drift compensation) and a suggestion is shown.'; warn = true; }
    if ((d.CalSconf || 0) !== 0) {
      now += '\n!! SIGN OR DIRECTION CONFLICT: the kinematic angle runs against the sensor angle (correlation ' + sgn((d.CalCorr || 0) / 100, 2)
        + '). Auto-learned signs are forgotten and learned again by the firmware (' + (d.CalSfix || 0) + " time(s) so far). With manual signs: flip 'Steering sensor sign', restart, check that a right turn shows a positive angle.";
      red = true;
    }
    if ((d.CalHunt || 0) >= 4) {
      now += '\n!! STEERING LOOP HUNTING: the motor command changed sign ' + d.CalHunt + ' times in 10 s at a small angle error. First make sure counts per degree (Keya) is right and Ackerman is 100 %, then lower P gain and Min PWM in AgOpenGPS (one at a time).';
      warn = true;
    }
    say(lblCalNow, now, red ? 'bad' : warn ? 'warn' : '');

    if (d.WasSource === 1 && has(d.CalTicks)) {
      tkMin = tkMin === null ? d.CalTicks : Math.min(tkMin, d.CalTicks);
      tkMax = tkMax === null ? d.CalTicks : Math.max(tkMax, d.CalTicks);
    }
    if (has(d.CalInnovMean) && st === 2) {
      var bias = d.CalInnovMean / 100;
      var tail = Math.abs(bias) > 0.3 ? '  Bias ' + sgn(bias, 2) + '° (the kinematics disagree with the learned zero; at >1° for 60 s the state drops back to fast drift compensation and re-learns; now ' + (d.CalBiasT || 0) + ' s)' : '';
      if ((d.CalRollT || 0) > 0) tail += '  Roll above the limit for ' + d.CalRollT + ' s.';
      stateTxt += tail;
    }
    say(lblCalState, stateTxt, st === 2 ? 'ok' : 'warn');

    var sAll = (d.CalSAll || 0) / 1000, nAll = d.CalNAll || 0, spAll = (d.CalSpanAll || 0) / 10;
    var src = has(d.WasSource) ? d.WasSource : -1, ksn = d.KinKscale || 0;
    bKs.disabled = true; calKs = null;
    var cpdTxt = HCPD + 'now ' + f(cpd, 1) + '   suggested --';
    var ksTxt = HKS + (ksn !== 0 ? 'now ' + f(ksn, 3) + '   suggested --' : 'now --   suggested --');
    var cpdCol = 'muted', ksCol = 'muted';
    if (sAll <= 0) {
      var why = 'not enough turning data yet (' + nAll + ' samples, ' + f(spAll, 0) + '° range; needs ~50 samples and 3°+)';
      if (src === 1) { cpdTxt += '   (' + why + ')'; cpdCol = 'warn'; }
      else if (src === 2) { ksTxt += '   (' + why + ')'; ksCol = 'warn'; }
    } else {
      var conf = nAll >= 200 && spAll >= 8;
      var tl = 'scale ' + f(sAll, 3) + ', ' + nAll + ' samples, ' + f(spAll, 0) + '° range' + (conf ? '' : '  - LOW CONFIDENCE: turn more and wider');
      var col = conf ? 'ok' : 'warn';
      var wr = (d.CalSuspect || 0) !== 0 ? '   !! scale more than 20 % off: fix it first, until then the state stays in fast drift compensation' : '';
      if (src === 1 && cpd > 0) { cpdTxt = HCPD + 'now ' + f(cpd, 1) + '   SUGGESTED ' + f(cpd / sAll, 1) + '   (' + tl + ')' + wr; cpdCol = col; }
      else if (src === 2 && ksn !== 0) {
        var sug = ksn * sAll;
        ksTxt = HKS + 'now ' + f(ksn, 3) + '   SUGGESTED ' + f(sug, 3) + '   (' + tl + ')' + wr; ksCol = col;
        if (sug >= 0.8 && sug <= 1.2) { calKs = sug; bKs.disabled = !hostStatus.commandsAllowed; }
        else { ksTxt += '  (outside 0.8-1.2: check the wheelbase)'; ksCol = 'warn'; }
      }
    }
    if (src === 1 && cpd > 0 && tkMin !== null && (tkMax - tkMin) >= 200) {
      var trav = tkMax - tkMin;
      cpdTxt += '\n   Encoder travel seen: ' + trav + ' ticks = +/-' + f(trav / 2 / cpd, 0) + '° at the CPD set now';
      if (sAll > 0 && cpd / sAll > 0) cpdTxt += ', +/-' + f(trav / 2 / (cpd / sAll), 0) + '° at the suggested CPD (travel only counts if the wheels were turned lock to lock)';
    }
    if (src === 2) cpdTxt += '   (not used with the knuckle IMU)';
    if (src === 1) ksTxt += '   (not used with the Keya encoder)';
    say(lblCpd, cpdTxt, cpdCol); say(lblKs, ksTxt, ksCol);

    var sR = (d.CalSR || 0) / 1000, sL = (d.CalSL || 0) / 1000;
    if (sR > 0 && sL > 0 && (d.CalNR || 0) >= 100 && (d.CalNL || 0) >= 100) {
      var sg2 = sL / sR;
      var cf = d.CalNR >= 200 && d.CalNL >= 200 && d.CalSpanR >= 60 && d.CalSpanL >= 60;
      say(lblAck, HACK + 'now ' + f(ack * 100, 1) + ' %   SUGGESTED ' + f(sg2 * 100, 1) + ' %   (right scale ' + f(sR, 3) + ' from ' + d.CalNR + ', left scale ' + f(sL, 3) + ' from ' + d.CalNL + ')'
        + (cf ? '' : '  - LOW CONFIDENCE: more turns both ways'), cf ? 'ok' : 'warn');
    } else {
      say(lblAck, HACK + 'now ' + f(ack * 100, 1) + ' %   suggested --   (needs state slow drift compensation and turns both ways: left ' + (d.CalNL || 0) + ', right ' + (d.CalNR || 0) + ' samples)', 'muted');
    }
  }

  transport.on('pdiag', function (m) {
    var d = m.d;
    updating = true;
    try { k10Avail = has(d.K10Auto); updateDg(d); updateCal(d); } finally { updating = false; }
    cbAuto.disabled = !hostStatus.commandsAllowed;
  });
})();

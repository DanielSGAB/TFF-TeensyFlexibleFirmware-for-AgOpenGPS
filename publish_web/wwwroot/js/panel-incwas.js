// panel-incwas.js — the Incremental WAS tab (port of MainForm.Research.cs + MainForm.SignTest.cs + the kinematic defaults).
// Shown only with Keya encoder / Knuckle IMU as WAS source. The sign test runs in the host (SignTest, the same C# class as the
// Windows app) and reports through 'signtest' messages. NOT in this tab yet: the Diagnostics panel.
(function () {
  var root = document.getElementById('tab-incwas');
  var banner = el('div', { class: 'banner muted' });
  var body = el('fieldset');
  root.appendChild(banner); root.appendChild(body);
  function has(v) { return v !== null && v !== undefined; }
  function say(lbl, text, cls) { lbl.textContent = text; lbl.className = 'line ' + (cls || ''); lbl.hidden = !text; }
  function sg(v) { return v === 1 ? '+' : v === -1 ? '-' : '?'; }
  var kinAvail = false, last = null, kinModeSent = 0, done = { stay: false, quick: false, freeze: false };

  // parameters of the kinematic model: key, title, command, range, int?, PDIAG property, hint
  var P = [
    ['roll_max', 'Roll limit, slow EMA [deg]', 'SETKINROLLMAX:', 0.0, 15.0, false, 'KinRollMax', 'Slow trimming pauses while the roll is above this (released after 60 s). 0 = off.'],
    ['alat_max', 'Max lateral accel [m/s2]', 'SETKINALATMAX:', 0.3, 4.0, false, 'KinAlatMax', 'Observations are ignored above this lateral acceleration (hard turns).'],
    ['a_slow', 'Slow EMA gain a_slow', 'SETKINASLOW:', 0.0005, 0.02, false, 'KinASlow', 'Minimum learning rate per observation. Lower = slower and steadier.'],
    ['innov_lim', 'Innovation limit [deg]', 'SETKININNOV:', 1.0, 10.0, false, 'KinInnovLim', 'An observation that differs from the current zero by more than this is rejected.'],
    ['max_drift', 'Max total drift [deg]', 'SETKINMAXDRIFT:', 1.0, 10.0, false, 'KinMaxDrift', 'Largest total change of the zero allowed after reaching slow drift compensation.'],
    ['st_tau', 'Fast zero on straight [s] (0=off)', 'SETKINSTRAIGHTTAU:', 0.0, 60.0, false, 'CalStau', 'While in slow drift compensation and driving straight above 3 km/h the zero follows sensor drift with this time constant. 0 = off.'],
    ['max_rate', 'Max offset rate [deg/s]', 'SETKINMAXRATE:', 0.02, 1.0, false, 'KinMaxRate', 'Largest speed of change of the zero during slow trimming.'],
    ['v_floor', 'Speed floor v_floor [m/s]', 'SETKINVFLOOR:', 0.1, 2.0, false, 'KinVFloor', 'Below this speed nothing is learned.'],
    ['w_valid', 'Weight for slow drift compensation W_valid', 'SETKINWVALID:', 1.0, 50.0, false, 'KinWValid', 'Collected weight needed for slow drift compensation: the zero is trusted and only trimmed slowly from here.'],
    ['w_coarse', 'Weight for Established W_coarse', 'SETKINWCOARSE:', 0.02, 2.0, false, 'KinWCoarse', 'Collected weight needed for Established (fast drift compensation): a rough zero exists and steering is released.'],
    ['stand_tau', 'Weight decay at stop [min]', 'SETKINSTANDTAU:', 0.0, 120.0, false, 'KinStandTau', 'Collected weight fades during long stops, with this time constant. 0 = off.'],
    ['k_uart', 'Knuckle IMU port', 'SETKINKUART:', 0, 8, true, 'KinKuart', 'Serial port the knuckle IMU TX wire goes to: 4 = RX pin 16, 5 = RX 21, 6 = RX 25; 3 = RX 15 (only with NTRIP and no RTK radio); 2 or 7 only if that board slot is empty. 0 = no knuckle IMU.'],
    ['k_scale', 'Knuckle angle scale', 'SETKINKSCALE:', 0.8, 1.2, false, 'KinKscale', 'Scale correction of the knuckle angle, if it reads too large or too small.'],
    ['k_type', 'Knuckle IMU type', 'SETKINKTYPE:', 0, 1, true, 'KinKtype', '0 = BNO085 in UART-RVC mode, 1 = TM171. Which sensor sits on the knuckle.'],
    ['k_rst', 'BNO085 RST pin', 'SETKINKRST:', -1, 41, true, 'KinKrst', 'Teensy pin wired to the BNO085 RST pin, so it can be restarted if it hangs. -1 = not wired.'],
    ['k_sync', 'Time pairing (0/1)', 'SETKINSYNC:', 0, 1, true, 'KinKsync', '0 = off, 1 = on. Pairs each knuckle sample with the nearest chassis sample in time. Reduces error in turns.'],
    ['k_syncms', 'Pairing window [ms]', 'SETKINSYNCMS:', 3, 40, true, 'KinKsyncms', 'Time window for the pairing above.']
  ];
  var ctl = {};

  var note = el('div', { class: 'line muted', text: 'INCREMENTAL WAS  -  this tab applies when the steering angle is measured with an incremental WAS instead of an absolute WAS (like a potentiometer). An incremental sensor only knows how the angle changes, so its offset (zero point) is calculated with a kinematic model. Supported so far: knuckle IMU (BNO085 and TM171) and the built-in Keya encoder. Choose the WAS source on the Vehicle tab. The knuckle IMU connection is on the AIO tab.' });
  var lblMode = el('div', { class: 'line warn' }); lblMode.hidden = true;

  // --- steer state ------------------------------------------------------------------------------------------------------
  var lblMisc = el('div', { class: 'line pre', text: '--' });
  var statePanel = el('fieldset', { class: 'group' }, [el('legend', { text: 'STEER STATE' }),
    el('div', { class: 'line muted', text: 'Initiating: no usable zero yet, steering is held. Established, fast drift compensation: the zero is good enough, steering is released and the offset follows quickly. Established, slow drift compensation: the offset has been stable and verified, so it follows slowly (falls back to fast if a bias stays).' }), lblMisc]);

  // --- signs ----------------------------------------------------------------------------------------------------------------
  var lblSignStatus = el('div', { class: 'line ok' }), lblSignInfo = el('div', { class: 'line pre', text: 'Learned: --' });
  function signRow(title, cmd) {
    var vals = [0, 1, -1], g = RadioGroup(title, ['Auto', '+1', '-1'], function (i) {
      if (!kinAvail) { say(lblSignStatus, 'No data from the Teensy', 'warn'); return; }
      sendCmd(cmd + vals[i]);
    });
    g.setSign = function (v) { g.check(v === 0 ? 0 : v === 1 ? 1 : v === -1 ? 2 : -1); };
    return g;
  }
  var yawSign = signRow('1. Chassis IMU yaw sign', 'SETKINYAWSIGN:'), steerSign = signRow('Steering sensor sign', 'SETKINSSIGN:');
  function btn(text, fn) { var b = el('button', { type: 'button', class: 'secondary', text: text }); b.addEventListener('click', fn); return b; }
  var bAuto = btn('Auto-learn both', function () {
    if (!kinAvail) { say(lblSignStatus, 'No data from the Teensy', 'warn'); return; }
    sendCmds(['SETKINRESETSIGN:1', 'SETKINYAWSIGN:0', 'SETKINSSIGN:0'], 80);
    say(lblSignStatus, 'Auto-learning started. Drive forward and make some turns.', 'ok');
  });
  var bLock = btn('Lock learned value', function () {
    var d = last;
    if (!d || !has(d.KinMode)) { say(lblSignStatus, 'No live data from the firmware yet - connect first.', 'warn'); return; }
    var ys = d.KinYawSign, ss = d.WasSource === 2 ? d.KinKSign : (d.WasSource === 1 ? d.KinEsign : null), cmds = [];
    if (ys === 1 || ys === -1) cmds.push('SETKINYAWSIGN:' + ys);
    if (ss === 1 || ss === -1) cmds.push('SETKINSSIGN:' + ss);
    if (!cmds.length) { window.alert('No sign has been learned yet. Drive straight ahead and make some gentle turns first, or set the signs by hand.'); return; }
    if (!window.confirm('Set as manual:\nchassis yaw sign ' + sg(ys) + '\nsteering sensor sign ' + sg(ss) + '\n\nOnly do this when the steering angle in AgOpenGPS moves the right way.')) return;
    sendCmds(cmds, 80);
    say(lblSignStatus, 'Learned signs locked as manual.', 'ok');
  });
  var bForget = btn('Forget learned', function () {
    if (!kinAvail) { say(lblSignStatus, 'No data from the Teensy', 'warn'); return; }
    sendCmd('SETKINRESETSIGN:1'); say(lblSignStatus, 'Drive and turn a few times to learn them again.', 'ok');
  });

  // sign test (runs in the host)
  var lblTest = el('div', { class: 'line muted', text: 'Not started.' }), lblResY = el('div', { class: 'line' }), lblResS = el('div', { class: 'line' });
  var bFixY = el('button', { type: 'button', class: 'fix' }), bFixS = el('button', { type: 'button', class: 'fix' });
  bFixY.hidden = true; bFixS.hidden = true; lblResY.hidden = true; lblResS.hidden = true;
  var fixY = null, fixS = null;
  function applyFix(yaw) {
    var v = yaw ? fixY : fixS; if (v === null) return;
    sendCmd((yaw ? 'SETKINYAWSIGN:' : 'SETKINSSIGN:') + v);
    var name = v > 0 ? '+' : '-';
    if (yaw) { say(lblResY, 'Chassis IMU yaw sign set to ' + name + '. Run the test again to check the steering sensor.', 'ok'); bFixY.hidden = true; }
    else { say(lblResS, 'Steering sensor sign set to ' + name + '. Run the test again to confirm.', 'ok'); bFixS.hidden = true; }
    transport.send('signtest|stop');
  }
  bFixY.addEventListener('click', function () { applyFix(true); }); bFixS.addEventListener('click', function () { applyFix(false); });
  var vcls = { Correct: 'ok', Wrong: 'bad', NotTested: 'muted' };
  function verdict(lbl, bfix, v) {
    if (!v) return;
    say(lbl, v.text, vcls[v.verdict] || 'warn');
    bfix.hidden = !has(v.fix);
    if (has(v.fix)) bfix.textContent = 'Set to ' + (v.fix > 0 ? '+' : '-');
    return has(v.fix) ? v.fix : null;
  }
  transport.on('signtest', function (m) {
    say(lblTest, m.message, m.level);
    if (m.state === 'running' && !m.yaw) { lblResY.hidden = true; lblResS.hidden = true; bFixY.hidden = true; bFixS.hidden = true; }
    if (m.yaw) { fixY = verdict(lblResY, bFixY, m.yaw); fixS = verdict(lblResS, bFixS, m.steer); }
  });
  var signsPanel = el('fieldset', { class: 'group' }, [el('legend', { text: 'STEERING SENSOR AND SIGNS  -  chassis yaw sign and steering sensor sign (0 = auto-learn)' }),
    el('div', { class: 'groups' }, [yawSign.root, steerSign.root]), lblSignInfo,
    el('div', { class: 'btnRow' }, [bAuto, bLock, bForget]), lblSignStatus,
    el('div', { class: 'line strong', text: 'Sign test (fast)' }),
    el('div', { class: 'line muted', text: 'Press Start, then drive FORWARD at walking pace or faster (at least 5 km/h) and make a clear turn of about 20° or more (right or left). The test compares the turn seen by GNSS with the chassis IMU and with the steering sensor, and says correct or wrong for each sign. Forward only: when reversing the steering sensor result would be mirrored.' }),
    el('div', { class: 'btnRow' }, [btn('Start sign test', function () { if (!kinAvail) { say(lblTest, 'No data from the Teensy.', 'warn'); return; } transport.send('signtest|start'); }),
                                    btn('Stop', function () { transport.send('signtest|stop'); })]),
    lblTest, lblResY, bFixY, lblResS, bFixS]);

  // --- kinematic settings (advanced) ----------------------------------------------------------------------------------------------
  var lblKinAvail = el('div', { class: 'line' });
  function chk(text, cmd, key) {
    var cb = el('input', { type: 'checkbox' });
    cb.addEventListener('change', function () {
      if (!kinAvail) { say(lblKinAvail, 'No data from the Teensy - setting not sent.', 'warn'); return; }
      sendCmd(cmd + (cb.checked ? '1' : '0'));
    });
    return { cb: cb, row: el('label', null, [cb, document.createTextNode(' ' + text)]) };
  }
  var cStay = chk('Stay in Established - fast drift compensation (never slow); the estimate restarts from Initiating when changed', 'SETKINSTAYCOARSE:');
  var cQuick = chk('Quick start: allow steering in Initiating from the relative angle since power-up', 'SETKINQUICK:');
  var cFreeze = chk('Freeze when standing', 'SETKINFREEZE:');
  var kinNodes = [lblKinAvail, cStay.row, cQuick.row, cFreeze.row];
  P.forEach(function (p) {
    var n = NumSetting({ label: p[1], lo: p[3], hi: p[4], dec: p[5] ? 0 : 4, command: p[2],
      guard: function () { if (!kinAvail) { say(lblKinAvail, 'No data from the Teensy - setting not sent.', 'warn'); return false; } return true; } });
    var sd = { roll_max: 12, alat_max: 1.5, innov_lim: 4, max_drift: 10, max_rate: 0.1, v_floor: 0.2, w_valid: 10, w_coarse: 0.1, st_tau: 5, stand_tau: 0 };
    if (sd.hasOwnProperty(p[0])) n.showStartDefault(sd[p[0]]);   // firmware start values (MainForm.StartDefaults.cs)
    ctl[p[0]] = n; kinNodes.push(n.root, el('div', { class: 'line muted', text: p[7] }));
  });
  var lblProf = el('div', { class: 'line' }); lblProf.hidden = true;
  function kinDefaults() {
    var src = last && has(last.WasSource) ? last.WasSource : 0;
    if (!kinAvail) { say(lblProf, 'No data from the Teensy (not connected, or not reported by the firmware) - nothing to fill.', 'warn'); return null; }
    if (src !== 1 && src !== 2) { say(lblProf, 'Select WAS source Keya encoder or Knuckle IMU on the Vehicle tab first.', 'warn'); return null; }
    var L = [['roll_max', 12.0, 'SETKINROLLMAX:'], ['alat_max', 1.5, 'SETKINALATMAX:'], ['innov_lim', 4.0, 'SETKININNOV:'], ['max_drift', 10.0, 'SETKINMAXDRIFT:'],
      ['max_rate', 0.1, 'SETKINMAXRATE:'], ['v_floor', 0.2, 'SETKINVFLOOR:'], ['w_valid', 10.0, 'SETKINWVALID:'], ['w_coarse', 0.1, 'SETKINWCOARSE:'],
      ['st_tau', 5.0, 'SETKINSTRAIGHTTAU:'], ['stand_tau', 0.0, 'SETKINSTANDTAU:'], ['a_slow', src === 1 ? 0.002 : 0.005, 'SETKINASLOW:']]
      .map(function (r) { return { ctl: ctl[r[0]], value: r[1], cmd: r[2] + r[1] }; });
    if (!kc.disabled) L.push({ ctl: kc.num, value: 0.15, cmd: 'SETKINBACKLASH:0.15' });
    if (src === 2) L.push({ ctl: ctl.k_uart, value: 3, cmd: 'SETKINKUART:3' });
    L.push({ ctl: null, value: 0, cmd: 'SETKINFREEZE:' + (src === 1 ? '0' : '1') });   // knuckle: on until the drift is measured
    return L;
  }
  // The backlash entry lives on the Keya tab; its disabled state is reported through this small hand-over
  var kc = { disabled: false, num: null };
  kinNodes.push(DefaultButtons(kinDefaults,
    'This fills in the default values for the selected WAS source AND sends them to the Teensy (stored in EEPROM), replacing the current kinematic settings and the Keya backlash.\n\nGeometry, signs and the motor/WAS selection are not touched.\n\nWith the knuckle IMU as source the port is set to 3 (RX3). Port 3 is also the RTK radio port: RTK radio forwarding is switched off while 3 is the knuckle port.', lblProf), lblProf);
  var kinBody = el('fieldset', { class: 'group' }, [el('legend', { text: 'KINEMATIC MODEL SETTINGS  -  zero, drift and knuckle IMU parameters' }),
    el('div', { class: 'line muted', text: 'The default values are the recommended ones. Change them only if you know why; the Defaults buttons at the bottom restore them.' })]);
  kinNodes.forEach(function (n) { kinBody.appendChild(n); });
  var advKin = AdvancedBox([kinBody], 'incwas', 'Advanced settings: kinematic model');   // Steg 92: the same box as on the other tabs (it was a button before)

  [note, lblMode, statePanel, signsPanel, advKin].forEach(function (n) { body.appendChild(n); });

  function gate() {
    var locked = pdiag && pdiag.GnssPassthrough === 1;
    body.disabled = !hostStatus.commandsAllowed || locked;
    banner.textContent = locked ? 'GNSS passthrough is on: the incremental WAS functions are disabled.'
      : !hostStatus.commandsAllowed ? 'Commands are off: values are shown, nothing can be changed (the host was started with --read-only).' : '';
    banner.hidden = banner.textContent === '';
  }
  transport.on('status', gate);
  transport.on('pdiag', function (m) {
    var d = m.d; gate(); last = d;
    // visible only with Keya encoder / Knuckle IMU as WAS source (hidden with Normal, or before the source is known)
    kc.disabled = has(d.MotorDriveType) && d.MotorDriveType !== 2;
    kc.num = window.keyaBacklashCtl || null;
    kinAvail = has(d.KinMode);
    // the firmware must run in kinematic mode 1; ask for it, at most every 10 s (the Windows app does the same)
    if (kinAvail && d.KinMode !== 1 && hostStatus.commandsAllowed && Date.now() - kinModeSent > 10000) { kinModeSent = Date.now(); sendCmd('SETKINMODE:1'); }
    say(lblMode, d.WasSource === 0 ? 'WAS source is Normal (absolute WAS): this tab is not in use. Choose Keya encoder or Knuckle IMU on the Vehicle tab to use incremental WAS.' : '', 'warn');
    if (!kinAvail) { say(lblKinAvail, 'Firmware does not report kinematic fields - settings below are not sent.', 'warn'); return; }
    say(lblKinAvail, 'Firmware reports kinematic fields.', 'ok');
    P.forEach(function (p) { var v = d[p[6]]; if (has(v)) { ctl[p[0]].update(v); ctl[p[0]].syncOnce(v); } });
    if (has(d.CalStay) && !done.stay) { cStay.cb.checked = d.CalStay !== 0; done.stay = true; }
    if (has(d.QOn) && !done.quick) { cQuick.cb.checked = d.QOn !== 0; done.quick = true; }
    if (has(d.KinFreeze) && !done.freeze) { cFreeze.cb.checked = d.KinFreeze !== 0; done.freeze = true; }
    var fromMode = function (md) { return md === 1 ? 1 : md === 2 ? -1 : 0; };
    yawSign.setSign(fromMode(d.KinYmode));
    steerSign.setSign(fromMode(d.WasSource === 2 ? d.KinKmode : d.KinEmode));
    lblSignInfo.textContent = 'Learned / active:  chassis yaw ' + sg(d.KinYawSign) + '   steering sensor ' + sg(d.WasSource === 2 ? d.KinKSign : d.KinEsign);
    var names = ['Initiating', 'Established - fast drift compensation', 'Established - slow drift compensation', 'NO STRAIGHT START'];
    var st = has(d.KinState) ? d.KinState : -1;
    lblMisc.textContent = 'Kinematic state: ' + (st >= 0 && st < 4 ? names[st] : '?') + ((d.QOn || 0) !== 0 ? '    Quick-start guard releases: ' + d.QTrips : '');
  });
  gate();
})();

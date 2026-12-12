// panel-fusion.js — the "DUAL/IMU fusion" tab (port of BuildOperationTab + AddHeadingBiasPanel + the Operation part of UpdateLabels).
// The heading-bias SUGGESTION (a measurement over $PKINX) is on the Temporary tab, as in the Windows app.
(function () {
  var root = document.getElementById('tab-fusion');
  var banner = el('div', { class: 'banner muted' });
  var body = el('fieldset');
  root.appendChild(banner); root.appendChild(body);
  function has(v) { return v !== null && v !== undefined; }
  function sgn(v, dec) { var s = Number(v).toFixed(dec); return (v >= 0 && s.charAt(0) !== '-' ? '+' : '') + s; }

  // --- split bar: 0 = all Single+IMU ... 100 = all DUAL (centre = 50/50) ---------------------------------
  var barFill = el('div', { class: 'splitFill' }), barText = el('div', { class: 'splitText', text: '–' });
  var splitBar = el('div', { class: 'splitBar' }, [barText, el('div', { class: 'splitTrack' }, [barFill, el('div', { class: 'splitMid' })]),
    el('div', { class: 'splitLabels' }, [el('span', { text: 'Single+IMU' }), el('span', { text: 'DUAL' })])]);
  function setBar(dualPct) {
    dualPct = Math.max(0, Math.min(100, dualPct));
    var off = (dualPct - 50) / 50 * 50;      // % of the track, from the centre
    barFill.style.left = (off >= 0 ? 50 : 50 + off) + '%';
    barFill.style.width = Math.abs(off) + '%';
    barText.textContent = (100 - dualPct) + '% / ' + dualPct + '%';
  }

  var lblSatsM = el('span', { text: 'Master sats (GGA): --' }), lblSatsS = el('span', { text: 'Slave sats (GPGGAH): --' });
  var lblSol = el('div', { class: 'line', text: 'HPR solution: ---' }), lblHprSats = el('div', { class: 'line', text: 'HPR heading sats: --' });
  var lblHprAge = el('div', { class: 'line', text: 'Last HPR: --' }), lblOffset = el('div', { class: 'line', text: 'IMU → HPR heading offset: --- °' });

  var numHA = NumSetting({ label: 'Heading Alpha (initial value)', lo: 0, hi: 1, dec: 4, command: 'SETHEADINGALPHA:' });
  var numRA = NumSetting({ label: 'Roll Alpha (initial value)', lo: 0, hi: 1, dec: 4, command: 'SETROLLALPHA:' });
  var numSats = NumSetting({ label: 'Sats Full (HPR sats threshold)', lo: 1, hi: 40, dec: 0, command: 'SETSATSFULL:' });
  var numUT = NumSetting({ label: 'U-Turn Strength (1-100)', lo: 1, hi: 100, dec: 0, command: 'SETUTURNSTRENGTH:' });
  numHA.showStartDefault(0.8); numRA.showStartDefault(0.8); numSats.showStartDefault(7); numUT.showStartDefault(1);   // firmware start values, grey until the Teensy answers
  var numHold = NumSetting({ label: 'Dual Reconnect: Stabilization [s]', lo: 0, hi: 30, dec: 1, command: 'SETDUALHOLD:' });
  var numRamp = NumSetting({ label: 'Dual Reconnect: Transition fusion [s]', lo: 0, hi: 30, dec: 1, command: 'SETDUALRAMP:' });
  numHold.showStartDefault(3.0); numRamp.showStartDefault(5.0);

  // --- U-turn dual boost ----------------------------------------------------------------------------
  var lblWasR = el('span', { text: 'WAS right: --' }), lblWasL = el('span', { text: 'WAS left: --' }), lblSteer = el('div', { class: 'line', text: 'Steer angle: --' });
  var bR = el('button', { type: 'button', text: 'Set current' }); bR.addEventListener('click', function () { sendCmd('SETWASCURRENT:R'); });
  var bL = el('button', { type: 'button', text: 'Set current' }); bL.addEventListener('click', function () { sendCmd('SETWASCURRENT:L'); });
  var uturn = el('fieldset', { class: 'group' }, [el('legend', { text: 'U-Turn Dual Boost' }),
    el('div', { class: 'line muted', text: 'Turn wheel full lock right and set value' }), el('div', { class: 'numRow' }, [lblWasR, bR]),
    el('div', { class: 'line muted', text: 'Turn wheel full lock left and set value' }), el('div', { class: 'numRow' }, [lblWasL, bL]), lblSteer]);
  var diagram = el('img', { src: '/img/uturn_boost_diagram.svg', alt: 'U-turn boost diagram', class: 'diagram' });

  // --- defaults (alpha 0.8 / 0.8 is the value recommended after the field tests; the rest are the firmware's first-boot values) ---
  var defs = [{ ctl: numHA, v: 0.8 }, { ctl: numRA, v: 0.8 }, { ctl: numSats, v: 7 }, { ctl: numHold, v: 3 }, { ctl: numRamp, v: 5 }];
  var defStatus = el('div', { class: 'line' });
  var bFill = el('button', { type: 'button', class: 'secondary', text: 'Load default values (fields only)' });
  bFill.addEventListener('click', function () {
    defs.forEach(function (d) { d.ctl.load(d.v); });
    defStatus.className = 'line'; defStatus.textContent = 'Default values filled in (' + defs.length + ' fields). Press Set per row.';
  });
  var bSet = el('button', { type: 'button', class: 'secondary', text: 'Load and set default values' });
  bSet.addEventListener('click', function () {
    if (!hostStatus.connected) { defStatus.className = 'line warn'; defStatus.textContent = 'No Teensy connected - nothing sent.'; return; }
    if (!window.confirm('Send the default blend values to the Teensy?\n\nHeading Alpha 0.8, Roll Alpha 0.8, Sats Full 7, Stabilization 3.0 s, Transition fusion 5.0 s.\nThis overwrites the stored values.\n\nContinue?')) return;
    defs.forEach(function (d) { d.ctl.load(d.v); });
    sendCmds(defs.map(function (d) { return d.ctl.command(d.v); }), 80);
    defStatus.className = 'line'; defStatus.textContent = 'Default values filled in and sent (' + defs.length + ' settings).';
  });

  // --- heading bias (PANDA mode) ---------------------------------------------------------------------------
  var paSynced = false;
  var paGroup = RadioGroup('HEADING BIAS', ['Off',
    'Hybrid: learn a small bias b and add it to the heading (Recommended according to initial tests)',
    'PANDA-copy: anchor the IMU to the course, as AgOpenGPS does for PANDA'],
    function (i) { paSynced = true; sendCmd('SETPANDAMODE:' + i); });
  var paStatus = el('div', { class: 'line' }), paB = el('span', { class: 'bigB', text: '--' }), paBTxt = el('div', { class: 'line' }), paLive = el('div', { class: 'line' });
  var bResetB = el('button', { type: 'button', class: 'secondary', text: 'Reset b' }); bResetB.addEventListener('click', function () { sendCmd('SETPANDARESETB:1'); });
  var paBox = el('fieldset', { class: 'group' }, [el('legend', { text: 'HEADING BIAS' }),
    el('div', { class: 'line muted', text: 'Corrects the dual heading against the direction of travel.' })]);
  // the RadioGroup already brings a fieldset with a legend; reuse its labels inside our box
  Array.prototype.slice.call(paGroup.root.querySelectorAll('label')).forEach(function (l) { paBox.appendChild(l); });
  [paStatus, el('div', { class: 'numRow' }, [el('span', { text: 'b =' }), paB, bResetB]), paBTxt, paLive,
   el('div', { class: 'line muted', text: 'WHAT IS b?  The dual antennas rarely point exactly the way the tractor drives: a mounting angle or a small receiver error makes the dual heading a few tenths of a degree off the direction of travel, the same all the time. That is b = course over ground minus dual heading (average over straight driving). It is the same thing you could type into Dual Hdg Offset in AgOpenGPS, but learned by the Teensy. Normal size: a few tenths of a degree, limited to ±1.5°. Negative b: the dual heading points to the right of the direction of travel; positive: to the left. b starts at 0 at every power-up and settles within a few minutes of straight driving. Hybrid adds b to the heading sent to AgOpenGPS; turns, stand-still and the IMU blend are unchanged. Set Dual Hdg Offset in AgOpenGPS to 0 when this is used. Not used in Single antenna + IMU (AgOpenGPS does it itself there).' })
  ].forEach(function (n) { paBox.appendChild(n); });
  // the radios of paGroup live in paBox now: keep a handle
  var paInputs = Array.prototype.slice.call(paBox.querySelectorAll('input[type=radio]'));
  function paCheck(i) { paInputs.forEach(function (inp, k) { inp.checked = (k === i); }); }

  [splitBar, el('div', { class: 'live' }, [lblSatsM, lblSatsS]), lblSol, lblHprSats, lblHprAge, lblOffset,
   numHA.root, numRA.root, uturn, numUT.root, diagram,
   el('div', { class: 'btnRow' }, [bFill, bSet]), defStatus,
   // Steg 94: Advanced = Sats Full, the two Dual Reconnect times and the HEADING BIAS box (same as the Windows app); U-Turn Strength and the picture are visible again
   AdvancedBox([numSats.root, numHold.root, numRamp.root, paBox], 'fusion')].forEach(function (n) { body.appendChild(n); });

  function gate() {
    var locked = pdiag && pdiag.GnssPassthrough === 1;
    body.disabled = !hostStatus.commandsAllowed || locked;
    banner.textContent = locked ? 'GNSS passthrough is on: the fusion functions have no effect and are disabled (as in the WinForms app).'
      : !hostStatus.commandsAllowed ? 'Commands are off: values are shown, nothing can be changed (the host was started with --read-only).' : '';
    banner.hidden = banner.textContent === '';
  }

  function updatePa(d) {
    if (!has(d.PaMode)) {
      paStatus.className = 'line warn'; paStatus.textContent = 'No data from the Teensy (not connected, or not reported by the firmware).';
      paLive.textContent = ''; paB.textContent = '--'; paBTxt.textContent = ''; return;
    }
    var mode = d.PaMode;
    if (!paSynced && mode >= 0 && mode <= 2) { paCheck(mode); paSynced = true; }
    if (d.GnssMode === 2) {
      paStatus.className = 'line warn'; paStatus.textContent = 'Not used in Single antenna + IMU: AgOpenGPS does this itself for PANDA.';
      paLive.textContent = ''; paB.textContent = '--'; paBTxt.textContent = ''; return;
    }
    if (mode === 1) {
      paStatus.className = 'line ok'; paStatus.textContent = 'Hybrid is on.';
      var b = d.PaB || 0, bn = d.PaBn || 0;
      if (bn > 0) {
        paB.className = 'bigB ok'; paB.textContent = sgn(b, 2) + '°';
        var side = b < -0.005 ? 'the dual heading points to the RIGHT of the direction of travel by ' + Math.abs(b).toFixed(2) + '°'
          : b > 0.005 ? 'the dual heading points to the LEFT of the direction of travel by ' + Math.abs(b).toFixed(2) + '°'
          : 'the dual heading and the direction of travel agree';
        paBTxt.textContent = 'Learned from ' + bn + ' updates (about ' + Math.floor(bn / 10) + ' s of straight driving): ' + side + '. The Teensy adds ' + sgn(b, 2) + '° to the heading sent to AgOpenGPS.';
      } else { paB.className = 'bigB muted'; paB.textContent = '0.00°'; paBTxt.textContent = 'Nothing learned yet (b = 0).'; }
      var why = ['learning now', 'waiting: no good dual solution', 'waiting: drive faster than 1.5 m/s (5.4 km/h)', 'paused: turning',
        'paused: reversing or the course disagrees with the dual heading by more than 10°', 'waiting for a course (about 1 m of travel)'][has(d.PaGate) ? d.PaGate : -1] || '--';
      paLive.className = 'line ' + (d.PaGate === 0 ? 'ok' : 'warn'); paLive.textContent = 'Learning status: ' + why;
    } else if (mode === 2) {
      paB.className = 'bigB muted'; paB.textContent = '--'; paBTxt.textContent = 'b is not used in PANDA-copy mode.';
      if (d.PaState === 2) {
        paStatus.className = 'line ok'; paStatus.textContent = 'PANDA-copy is on - anchored to the course.';
        paLive.className = 'line muted';
        paLive.textContent = 'Last fix-to-fix heading ' + Number(d.PaCourse || 0).toFixed(1) + '°, course minus IMU ' + sgn(d.PaDelta || 0, 2) + '°, updates ' + d.PaN + (d.PaRev ? '   REVERSING' : '');
      } else {
        paStatus.className = 'line warn'; paStatus.textContent = 'PANDA-copy is on - waiting for the vehicle to move (about 1 m of travel).'; paLive.textContent = '';
      }
    } else {
      paStatus.className = 'line muted'; paStatus.textContent = 'Off - nothing changed compared with before.';
      paB.className = 'bigB muted'; paB.textContent = '--'; paBTxt.textContent = ''; paLive.textContent = '';
    }
  }

  transport.on('status', gate);
  transport.on('pdiag', function (m) {
    var d = m.d; gate();
    lblSatsM.textContent = 'Master sats (GGA): ' + d.SatsMaster; lblSatsS.textContent = 'Slave sats (GPGGAH): ' + d.SatsSlave;
    // the bar is "how much towards DUAL": 100 minus the IMU share, the IMU share is the mean of the two alphas
    setBar(100 - Math.round(((d.HeadingAlpha || 0) + (d.RollAlpha || 0)) / 2 * 100));
    // -1 means "not applicable in this mode" (exactly -1: SolQuality 0 is a real value)
    lblSol.textContent = 'HPR solution: ' + (d.SolQuality === -1 ? 'N/A' : d.SolQuality);
    lblHprSats.textContent = 'HPR heading sats: ' + (d.HprSats === -1 ? 'N/A' : d.HprSats);
    lblHprAge.textContent = !has(d.HprAgeSeconds) ? 'Last HPR: --' : d.HprAgeSeconds < 0 ? 'Last HPR: never' : 'Last HPR: ' + Number(d.HprAgeSeconds).toFixed(1) + 's ago';
    lblOffset.textContent = 'IMU → HPR heading offset: ' + sgn(d.HeadingOffsetDeg || 0, 1) + ' °';
    numHA.update(d.InitialHeadingAlpha); numHA.syncOnce(d.InitialHeadingAlpha);
    numRA.update(d.InitialRollAlpha); numRA.syncOnce(d.InitialRollAlpha);
    numSats.update(d.SatsFullThreshold); numSats.syncOnce(d.SatsFullThreshold);
    lblWasL.textContent = 'WAS left: ' + Number(d.WasLeftDeg).toFixed(1) + '°'; lblWasR.textContent = 'WAS right: ' + Number(d.WasRightDeg).toFixed(1) + '°';
    lblSteer.textContent = 'Steer angle: ' + Number(d.SteerAngleActualDeg).toFixed(1) + '°';
    numUT.update(d.UTurnStrength); numUT.syncOnce(d.UTurnStrength);
    numHold.update(d.DualHoldSeconds); numHold.syncOnce(d.DualHoldSeconds);
    numRamp.update(d.DualRampSeconds); numRamp.syncOnce(d.DualRampSeconds);
    // the alphas are meaningless to edit in Single+IMU: the firmware forces both to 1.0 there (the bar stays: it is a status display)
    var single = d.GnssMode === 2;
    [numHA, numRA].forEach(function (n) { n.setEnabled(!single); });
    updatePa(d);
  });
  gate();
})();

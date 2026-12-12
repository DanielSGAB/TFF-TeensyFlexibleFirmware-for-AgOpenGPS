// panel-imu.js — the IMU tab (port of BuildImuTab / the IMU part of UpdateLabels in the WinForms app).
// Commands and rules are the same; every value shown follows the last $PDIAG.
(function () {
  var root = document.getElementById('tab-imu');
  var banner = el('div', { class: 'banner muted' });
  var body = el('fieldset');           // disabled as a whole: commands off, or GNSS passthrough on
  root.appendChild(banner); root.appendChild(body);

  // --- IMU type --------------------------------------------------------------------------
  var types = [0, 1, 2];
  var typeGroup = RadioGroup('IMU Type',
    ['BNO08x (I2C)', 'TM171 (UART, SYD Dynamics TransducerM)', 'Empty (dual-only, no IMU)'],
    function (i) { sendCmd('SETIMUTYPE:' + types[i]); });
  var typeWarn = el('div', { class: 'line warn', text: '⚠ Requires Teensy restart to take effect (I2C/UART only init at boot)' });

  // --- Dual roll vs IMU roll ---------------------------------------------------------------
  var lblDual = el('span', { text: 'Dual Roll (HPR): --.-°' });
  var lblImu = el('span', { text: 'IMU Roll: --.-°' });
  var compare = el('fieldset', { class: 'group' }, [el('legend', { text: 'Dual Roll vs IMU Roll (live comparison)' }),
    el('div', { class: 'live' }, [lblDual, lblImu])]);

  // --- Roll offset + Align -------------------------------------------------------------------
  var numRollZero = NumSetting({ label: 'IMU Roll Offset (matches IMU to Dual)', lo: -30, hi: 30, dec: 2, command: 'SETROLLZERO:' });
  numRollZero.showStartDefault(0.0);
  var btnAlign = el('button', { type: 'button', text: 'Align' });
  // Align asks the firmware to compute the offset from its own freshest values (not from the
  // up to 2 s old $PDIAG), exactly like the WinForms app.
  btnAlign.addEventListener('click', function () { sendCmd('SETROLLALIGN:1'); });

  // --- Auto Roll Adjust ------------------------------------------------------------------------
  var cbAuto = el('input', { type: 'checkbox' });
  cbAuto.addEventListener('change', function () { sendCmd('SETAUTOROLLADJUST:' + (cbAuto.checked ? '1' : '0')); });
  var lblAuto = el('div', { class: 'line muted' });
  var numDead = NumSetting({ label: 'Min angle diff to adjust [deg]', lo: 0.02, hi: 2.0, dec: 3, command: 'SETROLLAUTODEADBAND:' });
  var numAlpha = NumSetting({ label: 'Adjustment speed', lo: 0.0001, hi: 0.1, dec: 4, command: 'SETROLLAUTOALPHA:' });
  numDead.showStartDefault(0.2); numAlpha.showStartDefault(0.0005);
  var defStatus = el('div', { class: 'line' });
  var defs = [{ ctl: numDead, v: 0.2 }, { ctl: numAlpha, v: 0.0005 }];
  var btnFill = el('button', { type: 'button', class: 'secondary', text: 'Load default values (fields only)' });
  btnFill.addEventListener('click', function () {
    defs.forEach(function (d) { d.ctl.load(d.v); });
    defStatus.className = 'line'; defStatus.textContent = 'Default values filled in (' + defs.length + ' fields). Press Set per row.';
  });
  var btnSet = el('button', { type: 'button', class: 'secondary', text: 'Load and set default values' });
  btnSet.addEventListener('click', function () {
    if (!hostStatus.connected) { defStatus.className = 'line warn'; defStatus.textContent = 'No Teensy connected - nothing sent.'; return; }
    if (!window.confirm('Send the default roll auto-adjust values to the Teensy?\n\nMin angle diff 0.2 deg, adjustment speed 0.0005.\nThis overwrites the stored values.\n\nContinue?')) return;
    defs.forEach(function (d) { d.ctl.load(d.v); });
    sendCmds(defs.map(function (d) { return d.ctl.command(d.v); }), 80);   // spaced out so no UDP packet is lost
    defStatus.className = 'line'; defStatus.textContent = 'Default values filled in and sent (' + defs.length + ' settings).';
  });
  var autoGroup = el('fieldset', { class: 'group' }, [el('legend', { text: 'Auto Roll Adjust' }),
    el('div', { class: 'line muted', text: 'Continuously nudges the roll offset above to correct for slow sensor drift over time — not a one-time calibration. Only active with a dual RTK-fixed signal.' }),
    el('label', null, [cbAuto, document.createTextNode(' Auto Roll Adjust')]), lblAuto,
    AdvancedBox([numDead.root, numAlpha.root, el('div', { class: 'btnRow' }, [btnFill, btnSet]), defStatus], 'imu')]);

  // --- Roll axis and inversion ---------------------------------------------------------------------
  var numAxis = NumSetting({ label: 'Roll Axis (0=X 1=Y 2=Z)', lo: 0, hi: 2, dec: 0, command: 'SETIMUAXIS:' });
  numAxis.showStartDefault(0);
  var cbInv = el('input', { type: 'checkbox' });
  // unchecked = -1 (X forward, normal mounting), checked = 1: NOT 0/1, the firmware expects a signed value.
  cbInv.addEventListener('change', function () { sendCmd('SETROLLINVERT:' + (cbInv.checked ? '1' : '-1')); });

  [typeGroup.root, typeWarn, compare, numRollZero.root, el('div', { class: 'btnRow' }, [btnAlign]), autoGroup,
   numAxis.root, el('div', { class: 'line muted', text: 'Note: for TM171, only X/Y are meaningful — Z falls back to X.' }),
   el('label', null, [cbInv, document.createTextNode(' Invert Roll')])].forEach(function (n) { body.appendChild(n); });

  // --- follow the Teensy ------------------------------------------------------------------------------
  function gate() {
    var locked = pdiag && pdiag.GnssPassthrough === 1;
    body.disabled = !hostStatus.commandsAllowed || locked;
    banner.hidden = false;
    banner.textContent = locked ? 'GNSS passthrough is on: the IMU functions have no effect and are disabled (as in the WinForms app).'
      : !hostStatus.commandsAllowed ? 'Commands are off: values are shown, nothing can be changed (the host was started with --read-only).'
      : '';
    banner.hidden = banner.textContent === '';
  }
  function f1(v) { return Number(v).toFixed(1); }

  transport.on('status', gate);
  transport.on('pdiag', function (m) {
    var d = m.d;
    gate();
    if (d.ImuType !== null && d.ImuType !== undefined) typeGroup.check(types.indexOf(d.ImuType));
    // DualRollRaw only means something while RollValid == 1: the firmware keeps the old value otherwise
    if (d.DualRollRaw !== null && d.DualRollRaw !== undefined)
      lblDual.textContent = 'Dual Roll (HPR): ' + (d.RollValid === 1 ? f1(d.DualRollRaw) + '°' : '--.-°');
    if (d.ImuRollRaw !== null && d.ImuRollRaw !== undefined) lblImu.textContent = 'IMU Roll: ' + f1(d.ImuRollRaw) + '°';
    numRollZero.update(d.RollZeroOffsetDeg); numRollZero.syncOnce(d.RollZeroOffsetDeg);
    numAxis.update(d.ImuAxis); numAxis.syncOnce(d.ImuAxis);
    if (d.AutoRollAdjust !== null && d.AutoRollAdjust !== undefined) {
      cbAuto.checked = (d.AutoRollAdjust === 1);
      lblAuto.textContent = d.AutoRollAdjust === 1 ? 'Active — correcting live' : 'Off — manual control';
    }
    if (d.RollAutoDeadband !== null && d.RollAutoDeadband !== undefined) { numDead.update(d.RollAutoDeadband); numDead.syncOnce(d.RollAutoDeadband); }
    if (d.RollAutoAlpha !== null && d.RollAutoAlpha !== undefined) { numAlpha.update(d.RollAutoAlpha); numAlpha.syncOnce(d.RollAutoAlpha); }
    cbInv.checked = (d.RollInvert === 1);
  });
  gate();
})();

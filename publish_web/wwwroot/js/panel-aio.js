// panel-aio.js — the AIO tab: how the board is equipped (port of MainForm.Aio.cs and the slot groups of
// BuildBoardConfigurationTab). Click handlers send the same command sequences as the WinForms app,
// and the state shown is derived from $PDIAG with the same rules (UpdateAioCore).
// Steg 40: also the GNSS receiver configuration (mode, single-receiver type) and the GNSS passthrough switch.
(function () {
  var root = document.getElementById('tab-aio');
  var banner = el('div', { class: 'banner muted' });
  var body = el('fieldset');
  root.appendChild(banner); root.appendChild(body);

  var KNUCKLE = 4;                       // pseudo value for "Knuckle IMU" in the slot groups (a slot value 4 does not exist)
  var KN_PORTS = [0, 4, 6];              // knuckle panel: none, Serial4, Serial6 (the others are chosen in the port panels)
  var st = { kuart: -1, ktype: -1, imuT: -1, tm171Radio: 0, wasSource: null, ptLocked: false, radioEmpty: false, extraKnOk: true };

  // --- receiver slots 1 and 2 ------------------------------------------------------------------------
  function slotGroup(title, cmdPrefix, options, uart, pins) {
    var g = DropGroup(title, options.map(function (o) { return o[1]; }), function (i) {
      var value = options[i][0];
      if (value === KNUCKLE) { sendCmd(cmdPrefix + '3'); sendCmd('SETKINKUART:' + uart); }   // slot Empty + the knuckle IMU on this port
      else { if (st.kuart === uart) sendCmd('SETKINKUART:0'); sendCmd(cmdPrefix + value); }   // the port is freed again
    }, pins);
    g.values = options.map(function (o) { return o[0]; });
    return g;
  }
  var slot1 = slotGroup('Serial7 (slot 1)', 'SETBOARDSLOT1:',
    [[0, 'Master GNSS (default)'], [2, 'TM171 (chassis IMU)'], [1, 'Slave GNSS'], [3, 'Empty'], [KNUCKLE, 'Knuckle IMU']], 7, 'RX 28 / TX 29');
  var slot2 = slotGroup('Serial2 (slot 2)', 'SETBOARDSLOT2:',
    [[1, 'Slave GNSS (default)'], [2, 'TM171 (chassis IMU)'], [0, 'Master GNSS'], [3, 'Empty'], [KNUCKLE, 'Knuckle IMU']], 2, 'RX 7 / TX 8');
  [[slot1, 4], [slot2, 4]].forEach(function (g) { for (var k = 0; k < g[1]; k++) g[0].tagReboot(k); });   // Steg 67: slot values apply after a restart; the knuckle IMU option (last) does not

  // --- Serial3 (radio), I2C, Serial5 ------------------------------------------------------------------------
  var radio = DropGroup('Serial3 (radio / knuckle)', ['Radio (default)', 'Empty', 'Knuckle IMU', 'TM171 (chassis IMU)'], function (idx) {
    st.radioEmpty = (idx === 1);
    if (idx === 3) {
      // the chassis TM171 on the radio position: a knuckle IMU on this port moves away first (the firmware refuses both)
      if (st.kuart === 3) sendCmd('SETKINKUART:0');
      sendCmd('SETTM171RADIO:1'); sendCmd('SETIMUTYPE:1');
      return;
    }
    if (st.tm171Radio === 1) sendCmd('SETIMUTYPE:0');   // another type clears the radio flag: back to the I2C BNO085
    if (idx === 2) sendCmd('SETKINKUART:3');
    else if (st.kuart === 3) sendCmd('SETKINKUART:0');   // release the port: radio again / empty
  }, 'RX 15 / TX 14');
  var i2cTypes = [0, 2];
  var i2c = DropGroup('I2C (IMU)', ['BNO085', 'Empty (dual-only)'], function (i) { sendCmd('SETIMUTYPE:' + i2cTypes[i]); }, 'SDA 18 / SCL 19');
  var extra = DropGroup('Serial5 (extra UART)', ['Empty', 'TM171 (chassis IMU)', 'Knuckle IMU'], function (idx) {
    if (idx === 2) { if (st.imuT === 1) sendCmd('SETIMUTYPE:0'); sendCmd('SETKINKUART:5'); return; }   // a chassis TM171 here moves away first
    if (st.kuart === 5) sendCmd('SETKINKUART:0');                                                       // the port changes owner
    if (idx === 1) { if (st.tm171Radio === 1) sendCmd('SETTM171RADIO:0'); sendCmd('SETIMUTYPE:1'); }
    else if (st.imuT === 1) sendCmd('SETIMUTYPE:0');   // "Empty" only matters when the TM171 sat here; I2C "Empty (dual-only)" is left alone
  }, 'RX 21 / TX 20');
  radio.tagReboot(3); i2c.tagReboot(); extra.tagReboot(0); extra.tagReboot(1);   // Steg 67: TM171 / IMU type and the Serial3 radio flag are read at start-up; the knuckle IMU port is live
  var lblRadio = el('div', { class: 'line' }), lblImu = el('div', { class: 'line' }), lblExtra = el('div', { class: 'line' });
  radio.root.appendChild(lblRadio); i2c.root.appendChild(lblImu); extra.root.appendChild(lblExtra);   // Steg 73: the notes sit inside the port's own box
  var portsNote = el('div', { class: 'line muted', text:
    'Ports: Serial7 (slot 1) = RX 28 / TX 29, Serial2 (slot 2) = RX 7 / TX 8, Serial3 (radio) = RX 15 / TX 14, RTCM in (or a TM171 / knuckle IMU: TM171 TX to RX 15; the XBee socket is 3.3 V, a TM171 needs 4.5 - 5.5 V from elsewhere), ' +
    'I2C (IMU) = SDA 18 / SCL 19, Serial5 (extra UART) = RX 21 / TX 20, only for a TM171 cabled outside the four board positions. ' +
    'Per the AIO v4.5 Micro schematic: Serial4 (RX 16 / TX 17) shares its pins with the ADS1115 (WAS ADC) I2C lines; Serial6 (RX 25) and Serial5 TX (pin 20) are not wired on the board (solder to the Teensy); ' +
    'the IMU socket supplies 3.3 V while a TM171 needs 4.5 - 5.5 V. Receiver slot and IMU changes take effect after a reboot.' });

  // --- knuckle IMU (WAS): a second IMU, in addition to the chassis IMU ---------------------------------------------
  var knPort = RadioGroup('Port', ['Empty (no knuckle IMU)', 'Serial4 (RX 16, ADC pins)', 'Serial6 (RX 25, not wired)'], function (i) { sendCmd('SETKINKUART:' + KN_PORTS[i]); });
  var knType = RadioGroup('Type', ['BNO085 (UART-RVC)', 'TM171'], function (i) { sendCmd('SETKINKTYPE:' + i); });
  var lblKnPort = el('div', { class: 'line muted' }), lblKn = el('div', { class: 'line muted' });
  var knGroup = el('fieldset', { class: 'group' }, [el('legend', { text: 'Knuckle IMU (WAS) - a second IMU, in addition to the chassis IMU' }),
    el('div', { class: 'groups' }, [knPort.root, knType.root]), lblKnPort, lblKn]);

  // --- GNSS receiver configuration (was its own tab in the Windows app) -------------------------------------------
  var gnssBody = el('fieldset');   // disabled while GNSS passthrough is on
  var modeGroup = RadioGroup('GNSS Mode', ['UM982 / Mosaic G5 P3H (dual antenna, one receiver)', 'Single + IMU', 'Dual (two receivers, F9P/UM980)'],
    function (i) { sendCmd('SETGNSSMODE:' + (i + 1)); });
  // SETRECEIVERTYPE has no field in $PDIAG: the group only sends, it cannot follow the Teensy. Only 0 and 1 are implemented in the firmware.
  var recvGroup = RadioGroup('Dual Single-Receiver Type (SETRECEIVERTYPE)', ['2 x u-blox F9P', '2 x UnicoreComm UM980 (not verified)',
    '2 x u-blox X20P (not implemented yet)', '2 x Septentrio Mosaic-X5 (not implemented yet)'], function (i) { if (i < 2) sendCmd('SETRECEIVERTYPE:' + i); });
  recvGroup.setEnabled(2, false); recvGroup.setEnabled(3, false);
  modeGroup.tagReboot(); recvGroup.tagReboot();   // Steg 67
  gnssBody.appendChild(el('div', { class: 'groups' }, [modeGroup.root, recvGroup.root]));

  // --- GNSS passthrough ($KSXT), last on the tab; never locked itself (it is the switch) ------------------------------
  var cbPt = el('input', { type: 'checkbox' });
  cbPt.addEventListener('change', function () { sendCmd('SETGNSSPASSTHROUGH:' + (cbPt.checked ? '1' : '0')); });
  var lblPtWarn = el('div', { class: 'line bad' });
  var ptGroup = el('fieldset', { class: 'group' }, [el('legend', { text: 'GNSS PASSTHROUGH ($KSXT)' }),
    el('label', null, [cbPt, document.createTextNode(' GNSS Passthrough (bypasses all TFF processing)'), RebootTag()]),
    el('div', { class: 'line warn', text: '⚠ Requires Teensy restart to take effect' }),
    el('div', { class: 'line muted', text: 'Passthrough works like traditional PAOGI dual without IMU: TFF forwards every sentence from the position receiver unchanged to AgOpenGPS (for example $KSXT, which the receiver sends as a finished solution). No GNSS mode, IMU fusion, heading bias or fallback. Incremental WAS with the kinematic model (Keya encoder or knuckle IMU) is a separate development branch that has not been tested together with passthrough. While passthrough is on the following are therefore disabled: the DUAL/IMU fusion tab, the IMU tab, the Incremental WAS tab, the kinematic settings on the Temporary tab, GNSS mode settings, the vehicle geometry, the knuckle IMU panel and the WAS sources Keya encoder and Knuckle IMU. The receiver must be set up to send the sentence (for example KSXT COM2 1). Takes effect after a restart of the Teensy.' }),
    lblPtWarn]);

  var boardBox = el('fieldset', { class: 'group', id: 'aioBoard' }, [el('legend', { text: 'AIO board - what is connected to each port' }),
    el('div', { class: 'groups' }, [slot1.root, slot2.root, radio.root, extra.root, i2c.root])]);
  [gnssBody, boardBox, portsNote, knGroup, AdvancedBox([ptGroup], 'aio')]
    .forEach(function (n) { body.appendChild(n); });

  function say(lbl, text, cls) { lbl.textContent = text; lbl.className = 'line ' + (cls || ''); lbl.hidden = !text; }

  // Everything that sets up a knuckle IMU is usable only when WAS source = Knuckle IMU, and not with passthrough on.
  function updateKnuckleEnable() {
    var kn = (st.wasSource === null || st.wasSource === 2) && !st.ptLocked;
    knGroup.disabled = !kn;
    var knWhy = st.ptLocked ? 'Knuckle IMU is not available with GNSS passthrough on.' : 'Knuckle IMU: set WAS source on the Vehicle tab.';
    radio.setEnabled(2, kn, knWhy); slot1.setEnabled(4, kn, knWhy); slot2.setEnabled(4, kn, knWhy);
    extra.setEnabled(2, kn && st.extraKnOk, !kn ? knWhy : 'Knuckle IMU is not available here while the chassis TM171 uses Serial5.');
  }

  function update(d) {
    // GNSS mode / passthrough (SETRECEIVERTYPE has no field to follow)
    if (d.GnssMode >= 1 && d.GnssMode <= 3) modeGroup.check(d.GnssMode - 1);
    if (d.GnssPassthrough !== null && d.GnssPassthrough !== undefined) cbPt.checked = (d.GnssPassthrough === 1);
    gnssBody.disabled = d.GnssPassthrough === 1;
    lblPtWarn.textContent = (d.GnssPassthrough === 1 && (d.WasSource === 1 || d.WasSource === 2))
      ? 'WAS source is ' + (d.WasSource === 1 ? 'Keya encoder' : 'Knuckle IMU') + ': not supported together with passthrough. Set it to Normal on the Vehicle tab.' : '';
    st.kuart = (d.KinKuart === null || d.KinKuart === undefined) ? -1 : d.KinKuart;
    st.ktype = (d.KinKtype === null || d.KinKtype === undefined) ? -1 : d.KinKtype;
    st.wasSource = (d.WasSource === undefined) ? null : d.WasSource;
    st.tm171Radio = d.Tm171Radio || 0;
    st.ptLocked = d.GnssPassthrough === 1;
    var has = function (v) { return v !== null && v !== undefined; };

    // receiver slots (a slot that is Empty with the knuckle IMU on its port shows as "Knuckle IMU")
    if (has(d.BoardSlot1)) slot1.check(slot1.values.indexOf((d.BoardSlot1 === 3 && d.KinKuart === 7) ? KNUCKLE : d.BoardSlot1));
    if (has(d.BoardSlot2)) slot2.check(slot2.values.indexOf((d.BoardSlot2 === 3 && d.KinKuart === 2) ? KNUCKLE : d.BoardSlot2));

    // the two receiver slots must differ and at least one must be Master or Slave: not enforced live, the firmware checks it (and resets to the AIO default) at the next reboot
    var slotBad = has(d.BoardSlot1) && has(d.BoardSlot2) && (d.BoardSlot1 === d.BoardSlot2 || (d.BoardSlot1 > 1 && d.BoardSlot2 > 1));
    var slotMsg = 'The two slots must be different and at least one must be Master or Slave. The Teensy resets both to the AIO default at the next restart.';
    slot1.setWarn(slotBad ? slotMsg : ''); slot2.setWarn(slotBad ? slotMsg : '');

    // Serial3: radio, empty, the chassis TM171, or a knuckle IMU
    if (d.Tm171Radio === 1) {
      radio.check(3);
      say(lblRadio, d.Tm171RadioEff === 1
        ? 'TM171 chassis IMU (TM171 TX to RX 15, 5 V from elsewhere). The RTK radio is OFF while it is.'
        : 'TM171 chassis IMU selected - reboot the Teensy to apply. If this stays after the reboot, a receiver slot or a knuckle IMU has the port or the TM171.',
        d.Tm171RadioEff === 1 ? 'warn' : 'bad');
    } else if (!has(d.KinKuart)) {
      say(lblRadio, 'No data from the firmware yet.', 'muted');
    } else if (d.KinKuart === 3) {
      radio.check(2);
      say(lblRadio, (d.KinKtype === 1 ? 'TM171' : 'BNO085') + ' KNUCKLE IMU (type: Knuckle IMU panel below; not the chassis IMU). RTK radio forwarding is OFF while it is.', 'warn');
    } else {
      radio.check(st.radioEmpty ? 1 : 0);   // the firmware cannot tell "Empty" from "Radio": remembered for this page only
      say(lblRadio, st.radioEmpty ? 'Empty. The firmware treats it like the radio port with nothing connected.' : '', 'muted');
    }

    // knuckle panel
    if (has(d.KinKuart)) {
      knPort.check(KN_PORTS.indexOf(d.KinKuart));
      var kp = d.KinKuart;
      say(lblKnPort, (kp === 2 || kp === 3 || kp === 5 || kp === 7)
        ? 'Knuckle IMU port: ' + (kp === 7 ? 'Serial7 (slot 1)' : kp === 2 ? 'Serial2 (slot 2)' : kp === 3 ? 'Serial3 (radio)' : 'Serial5 (extra UART)') + ' - chosen in that panel above.'
        : 'Serial3, Serial5, Serial2 and Serial7 are chosen as "Knuckle IMU" in the Serial3 / Serial5 / slot panels above.', 'muted');
      say(lblKn, (has(d.WasSource) && d.WasSource !== 2)
        ? 'Not used: WAS source is not Knuckle IMU. Choose Knuckle IMU as WAS source on the Vehicle tab to set up a knuckle IMU.'
        : kp === 0 ? 'Empty - no knuckle IMU. Used when WAS source = Knuckle IMU (Vehicle tab).'
        : 'Wire the knuckle IMU TX to the RX pin shown. Used when WAS source = Knuckle IMU (Vehicle tab).', 'muted');
    }
    if (has(d.KinKtype)) knType.check(d.KinKtype === 1 ? 1 : 0);
    updateKnuckleEnable();

    // IMU and Serial5: ImuType is ONE value, so the two rows share it. A TM171 claimed by a receiver slot sits on that slot's port.
    var slotTm = d.BoardSlot1 === 2 || d.BoardSlot2 === 2;
    radio.setEnabled(3, !slotTm, 'TM171 is not available here: a receiver slot has the TM171.');   // a receiver slot with the TM171 wins in the firmware
    var radioTmOn = d.Tm171RadioEff === 1;
    if (!has(d.ImuType)) {
      say(lblImu, 'No data from the firmware yet.', 'muted'); say(lblExtra, '', ''); return;
    }
    var t = d.ImuType; st.imuT = t;
    i2c.check(t === 0 ? 0 : t === 2 ? 1 : -1);
    if (slotTm || radioTmOn) {
      extra.check(d.KinKuart === 5 ? 2 : 0); extra.setAllEnabled(false);   // the note below says why
      say(lblExtra, slotTm
        ? 'Not used - the TM171 sits on receiver Slot ' + (d.BoardSlot1 === 2 ? '1 (Serial7)' : '2 (Serial2)') + '.'
        : 'Not used - the TM171 sits on the radio position (Serial3).', 'muted');
    } else {
      extra.setAllEnabled(true);
      var knOn5 = d.KinKuart === 5 && t !== 1;
      extra.check(knOn5 ? 2 : (t === 1 ? 1 : 0));
      st.extraKnOk = t !== 1 || knOn5;   // not while the chassis TM171 uses the port
      updateKnuckleEnable();
      say(lblExtra, knOn5 ? (d.KinKtype === 1 ? 'TM171' : 'BNO085') + ' knuckle IMU (type: Knuckle IMU panel below), not the chassis IMU.' : '', 'muted');
    }
    say(lblImu, t === 2 ? 'Empty: no IMU, dual antenna only.' : t !== 0 ? 'Not used - the chassis IMU is a TM171 (UART).' : '', 'muted');
  }

  function gate() {
    body.disabled = !hostStatus.commandsAllowed;
    banner.textContent = hostStatus.commandsAllowed ? '' : 'Commands are off: values are shown, nothing can be changed (the host was started with --read-only).';
    banner.hidden = banner.textContent === '';
  }
  transport.on('status', gate);
  transport.on('pdiag', function (m) { gate(); update(m.d); });
  gate();
})();

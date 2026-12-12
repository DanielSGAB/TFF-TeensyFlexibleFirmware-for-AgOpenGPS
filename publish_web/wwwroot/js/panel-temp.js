// panel-temp.js — the "Temporary" tab: roll check and the suggested Dual Hdg Offset (port of BuildTemporaryTab).
// The texts come from the host: RollCheck.Assess and HdgBias are the same C# classes the Windows app uses.
(function () {
  var root = document.getElementById('tab-temp');
  var banner = el('div', { class: 'banner muted' });
  var body = el('fieldset');
  var extras = document.getElementById('tempExtras');   // the former Overview content (command line, $PDIAG fields, events) stays below the tools
  root.insertBefore(banner, extras); root.insertBefore(body, extras);
  var cls = { Good: 'ok', Warn: 'warn', Bad: 'bad', Info: '' };

  // --- roll check ----------------------------------------------------------------------------------
  var MAXL = 6, lines = [];
  var box = el('div');
  for (var i = 0; i < MAXL; i++) { var l = el('div', { class: 'line' + (i === 0 ? ' strong' : '') }); lines.push(l); box.appendChild(l); }
  lines[0].textContent = 'No Teensy connected.';
  var bRestart = el('button', { type: 'button', class: 'secondary', text: 'Restart roll check' });
  bRestart.addEventListener('click', function () { sendCmd('SETROLLMEASCLR:1'); });
  var rollCard = el('fieldset', { class: 'group' }, [el('legend', { text: 'ROLL CHECK  -  antenna height from the antenna\'s sideways movement' }),
    el('div', { class: 'line muted', text: 'Drive STRAIGHT over rough ground (ruts, stubble, uneven grass) at about 5-8 km/h with RTK fix. The firmware compares the sideways movement of the antenna with the IMU roll and calculates the effective antenna height. Smooth ground gives too little roll to measure: the panel then says so. Slow slopes and turns do not count. Manual driving gives the cleanest result. The antenna height set in AgOpenGPS is loaded in the Vehicle tab (Get data from AgOpenGPS profile).' }),
    box, el('div', { class: 'btnRow' }, [bRestart])]);
  transport.on('rollcheck', function (m) {
    for (var i = 0; i < MAXL; i++) {
      var ln = m.lines[i];
      lines[i].textContent = ln ? ln.text : '';
      lines[i].className = 'line' + (i === 0 ? ' strong' : '') + (ln && cls[ln.level] ? ' ' + cls[ln.level] : '');
    }
  });

  // --- suggested Dual Hdg Offset (measured on the host, one measurement for all pages) -----------------------
  var hb = el('div', { class: 'line strong', text: 'Collecting...' });
  var bHb = el('button', { type: 'button', class: 'secondary', text: 'Restart measurement' });
  bHb.addEventListener('click', function () { transport.send('hdgbias|reset'); });   // local on the host: nothing goes to the Teensy
  var hbCard = el('fieldset', { class: 'group' }, [el('legend', { text: 'SUGGESTED DUAL HDG OFFSET  (type this into AgOpenGPS: Dual Hdg Offset)' }), hb,
    el('div', { class: 'btnRow' }, [bHb]),
    el('div', { class: 'line muted', text: 'Measured as course minus the heading we send, on straight forward driving above 1.5 m/s, in two travel directions so a side slope cancels. Accuracy is about 0.1-0.2 deg after a couple of minutes; measure again after any antenna change. Display only: this tool does not change the AgOpenGPS profile. The measurement runs in the host program, so it goes on while no page is open.' })]);
  var hbCls = { Ok: 'ok', Warn: 'warn', Dim: 'muted' };
  transport.on('hdgbias', function (m) { hb.textContent = m.text; hb.className = 'line strong ' + (hbCls[m.level] || ''); });

  [el('div', { class: 'line muted', text: 'TEMPORARY  -  tools without a permanent place yet.' }), rollCard, hbCard].forEach(function (n) { body.appendChild(n); });

  function gate() {
    var locked = pdiag && pdiag.GnssPassthrough === 1;
    body.disabled = !hostStatus.commandsAllowed || locked;   // the buttons that send to the Teensy follow the host's command switch
    banner.textContent = locked ? 'GNSS passthrough is on: the kinematic settings are disabled.' : !hostStatus.commandsAllowed ? 'Commands are off: the roll check restart button is disabled.' : '';
    banner.hidden = banner.textContent === '';
    bHb.disabled = false;   // local to the host, always allowed
  }
  transport.on('status', gate); transport.on('pdiag', gate); gate();
})();

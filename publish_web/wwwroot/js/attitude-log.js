// Steg 90: attitude log (web). Mirror of TeensyTool.Protocol/AttitudeLog.cs: the two must give the same summary and CSV on the same capture (checked against a real capture in the tests).
// Feeds on the raw capture lines (kind 4: "T<ms>,R,<hex>", also L = bytes lost, M = RTCM frame), puts the bytes back together, and picks out $PSSN,HRP, SBF AttEuler (5938) and AuxAntPositions (5942) and GGA.
// Mode numbers: 0 no attitude, 1 heading+pitch float, 2 heading+pitch FIXED, 3 heading+pitch+roll float, 4 same FIXED. 2/4 = fixed, 1/3 = float (like the firmware). With the antennas across
// the vehicle the receiver's pitch is the vehicle's roll.
(function (root) {
  'use strict';
  var CSV_HEADER = 'pc_time,teensy_ms,kind,rx_time,heading,roll,pitch,hdg_std,roll_std,pitch_std,nsat,mode,err,aux_amb,aux_east,aux_north,aux_up,aux_len';
  var CAP_RX = /^T(\d+),(R|L|M),(.*)$/;

  // C#-style number formats: "0.###" (up to 3 decimals, no trailing zeros), "0.00", "0.0", "0.000", "0" (integer)
  function fmtMax(d, n) { if (isNaN(d)) return ''; var s = d.toFixed(n); if (s.indexOf('.') >= 0) { s = s.replace(/0+$/, ''); s = s.replace(/\.$/, ''); } if (s === '-0') s = '-0'; return s; }
  function fix(d, n) { return isNaN(d) ? '' : d.toFixed(n); }
  function D(d, n) { return isNaN(d) ? '-' : d.toFixed(n); }
  function pct(a, b) { return b <= 0 ? '-' : (100.0 * a / b).toFixed(1) + ' %'; }
  function dur(ms) { return (ms / 1000.0).toFixed(1) + ' s'; }
  function num(t) { if (t === undefined || t === null || t === '') return NaN; var v = parseFloat(t); return /^[\s+-]?(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?$/.test(t) ? v : NaN; }
  function isFixed(m) { return m === 2 || m === 4; }
  function isFloat(m) { return m === 1 || m === 3; }
  function hex(c) { if (c >= 48 && c <= 57) return c - 48; if (c >= 65 && c <= 70) return c - 55; if (c >= 97 && c <= 102) return c - 87; return -1; }
  function hist(a, names) { var out = []; for (var k = 0; k < a.length; k++) if (a[k] > 0) out.push(names[k] + ' ' + a[k]); return out.length ? out.join(', ') : 'none'; }
  function crc16(b, off, n) {
    var crc = 0;
    for (var k = 0; k < n; k++) { crc ^= b[off + k] << 8; for (var j = 0; j < 8; j++) crc = (crc & 0x8000) ? (((crc << 1) ^ 0x1021) & 0xFFFF) : ((crc << 1) & 0xFFFF); }
    return crc;
  }
  function pad2(n) { return (n < 10 ? '0' : '') + n; }
  function pad3(n) { return (n < 10 ? '00' : n < 100 ? '0' : '') + n; }
  function clock(d) { return pad2(d.getHours()) + ':' + pad2(d.getMinutes()) + ':' + pad2(d.getSeconds()) + '.' + pad3(d.getMilliseconds()); }

  // The state of one capture. Everything is counted while the bytes arrive, so nothing but the CSV rows is kept (the rows are capped at 400000, about an hour at 100 Hz).
  // Groups of fields: raw / bad-byte counters, HRP (mode counts, fixed/float episodes, jumps between epochs, std values), SBF AttEuler (att*), SBF AuxAntPositions (aux*), GGA.
  function AttitudeLog() {
    this.rows = []; this.buf = new Uint8Array(32768); this.n = 0; this.ms = 0; this.pc = '';
    this.rawBytes = 0; this.lostBytes = 0; this.badNmea = 0; this.badHeader = 0; this.badCrc = 0; this.bufResets = 0; this.sbfBlocks = 0; this.sbfOther = 0; this.nmeaLines = 0; this.replyLines = 0;
    this.rtcmFrames = 0; this.rtcmDropped = 0; this.hrpN = 0; this.attN = 0; this.auxN = 0; this.ggaN = 0;
    this.firstMs = -1; this.lastMs = -1;
    this.hrpMode = [0, 0, 0, 0, 0, 0]; this.hrpFixed = 0; this.hrpFloat = 0; this.hrpNone = 0;
    this.hrpFirstMs = -1; this.hrpFirstFixedMs = -1; this.hrpLastMs = -1; this.hrpLastFixed = false; this.hrpHaveLast = false; this.runStartMs = -1;
    this.floatEpisodes = 0; this.longestNonFixedMs = 0; this.nonFixedMs = 0;
    this.lastPitch = NaN; this.lastHdg = NaN; this.lastWasFixed = false;
    this.maxJumpAll = 0; this.maxJumpFixed = 0; this.jumpsOver2 = 0; this.maxHdgJumpAll = 0; this.maxHdgJumpFixed = 0;
    this.pitchMinF = NaN; this.pitchMaxF = NaN; this.pitchMinX = NaN; this.pitchMaxX = NaN;
    this.hsFixSum = 0; this.hsFixMax = 0; this.hsFlSum = 0; this.hsFlMax = 0; this.hsFixN = 0; this.hsFlN = 0;
    this.psFixSum = 0; this.psFixMax = 0; this.psFlSum = 0; this.psFlMax = 0; this.psFixN = 0; this.psFlN = 0;
    this.attMode = [0, 0, 0, 0, 0, 0]; this.attFixed = 0; this.attErr = 0; this.attNsN = 0; this.attNsMin = 2147483647; this.attNsMax = -1; this.attNsSum = 0;
    this.auxAmb = [0, 0, 0, 0]; this.auxErr = 0; this.auxNsN = 0; this.auxNsMin = 2147483647; this.auxNsMax = -1; this.auxLenN = 0; this.auxNsSum = 0;
    this.auxLenMin = Number.MAX_VALUE; this.auxLenMax = -1; this.auxLenSum = 0;
    this.ggaQ = {}; this.ggaNsMin = 2147483647; this.ggaNsMax = -1; this.ggaNsSum = 0;
  }
  var P = AttitudeLog.prototype;
  AttitudeLog.CSV_HEADER = CSV_HEADER;
  P.rowCount = function () { return this.rows.length; };
  P.fixedPercent = function () { return this.hrpN === 0 ? 0.0 : 100.0 * this.hrpFixed / this.hrpN; };

  // The capture is a stream of lines from the Teensy, kind R = bytes that came from the receiver (hex), L = how many bytes the Teensy had to drop (its rate limit),
  // M = an RTCM frame went by on the way TO the receiver (it is why the command gate waited). The bytes are put back together in this.buf and cut into NMEA lines and SBF blocks.
  /** One capture line ("T123,R,0D0A24...") and the PC time (a Date) when it arrived. */
  P.feed = function (capLine, pcTime) {
    if (capLine === null || capLine === undefined) return;
    var m = CAP_RX.exec(capLine); if (!m) return;
    var ms = parseInt(m[1], 10), kind = m[2], rest = m[3];
    this.ms = ms; this.pc = clock(pcTime || new Date());
    if (this.firstMs < 0) this.firstMs = ms; this.lastMs = ms;
    if (kind === 'L') { if (/^\d+$/.test(rest)) this.lostBytes += parseInt(rest, 10); this.n = 0; return; }
    if (kind === 'M') { this.rtcmFrames++; if (rest.length >= 4 && rest.substr(rest.length - 4) === 'drop') this.rtcmDropped++; return; }
    if (rest.length % 2 !== 0) return;
    var add = rest.length / 2;
    if (this.n + add > this.buf.length) { this.n = 0; this.bufResets++; }
    for (var k = 0; k < add; k++) {
      var hi = hex(rest.charCodeAt(2 * k)), lo = hex(rest.charCodeAt(2 * k + 1));
      if (hi < 0 || lo < 0) { this.n = 0; return; }
      this.buf[this.n++] = hi * 16 + lo;
    }
    this.rawBytes += add;
    this.process();
  };

  // Cuts this.buf into NMEA lines ("$...<CR><LF>") and SBF blocks ("$@" + CRC + ID + length). A '$' is the start of either. What is not complete yet stays in the buffer
  // (the break statements); what is broken is counted and skipped one byte at a time, so one bad byte cannot swallow the good ones after it.
  P.process = function () {
    var b = this.buf, i = 0;
    for (;;) {
      while (i < this.n && b[i] !== 0x24) i++;
      if (i >= this.n) { this.n = 0; return; }
      if (i + 1 >= this.n) break;
      if (b[i + 1] === 0x40) {   // "$@" = an SBF block: sync(2) CRC(2) ID(2) length(2), then the payload. The CRC covers everything after itself; the length is a multiple of 4
        if (i + 8 > this.n) break;
        var len = b[i + 6] | (b[i + 7] << 8);
        if (len < 8 || (len & 3) !== 0 || len > 2048) { this.badHeader++; i++; continue; }
        if (i + len > this.n) break;
        var crc = b[i + 2] | (b[i + 3] << 8);
        if (crc16(b, i + 4, len - 4) !== crc) { this.badCrc++; i += 2; continue; }
        this.sbfBlocks++; this.decodeSbf(i, len);
        i += len; continue;
      }
      var e = i + 1;
      while (e < this.n && b[e] !== 0x0D && b[e] !== 0x0A && b[e] !== 0x24) e++;
      if (e >= this.n) { if (e - i > 200) { this.badNmea++; i++; continue; } break; }
      if (b[e] === 0x24) { this.badNmea++; i = e; continue; }
      if (e - i > 200) { this.badNmea++; i = e; continue; }
      var s = ''; for (var q = i; q < e; q++) s += String.fromCharCode(b[q]);
      this.handleNmea(s);
      i = e + 1;
    }
    if (i > 0) { this.buf.copyWithin(0, i, this.n); this.n -= i; }
  };

  // One CSV row. The columns are the same for every kind (see CSV_HEADER); the ones a kind does not have are left empty. The cap keeps a very long capture from filling the page's memory.
  P.row = function (kind, a) {   // a = [rx_time, heading, roll, pitch, hdg_std, roll_std, pitch_std, nsat, mode, err, amb, e, n, u, len]
    if (this.rows.length < 400000) this.rows.push(this.pc + ',' + this.ms + ',' + kind + ',' + a.join(','));
  };

  P.handleNmea = function (s) {
    if (s.indexOf('$R') === 0 || s.indexOf('$TE') === 0) { this.replyLines++; return; }
    var star = s.lastIndexOf('*');
    if (star < 0 || star + 3 > s.length) { this.badNmea++; return; }
    var x = 0; for (var k = 1; k < star; k++) x ^= s.charCodeAt(k);
    var hx = s.substr(star + 1, 2);
    var want = /^[0-9A-Fa-f]{2}$/.test(hx) ? parseInt(hx, 16) : -1;
    if (want !== x) { this.badNmea++; return; }
    this.nmeaLines++;
    var f = s.substring(0, star).split(',');
    if (f.length >= 12 && f[0] === '$PSSN' && f[1] === 'HRP') this.hrp(f);
    else if (f.length >= 8 && f[0].length === 6 && f[0].substr(3) === 'GGA') this.gga(f);
  };

  // $PSSN,HRP: time,date,heading,roll(empty),pitch,hdgStd,rollStd,pitchStd,nSat,mode,magvar (f[2] = time ... f[11] = mode). The Teensy treats mode 2/4 as fixed, 1/3 as float.
  // Besides the counts this keeps the "episodes": a run of epochs that are not fixed starts at the first non-fixed one and ends at the next fixed one; it counts as an episode of
  // "fixed was lost" only if the epoch before it was fixed (a capture that starts float does not count as a loss). The jump values are changes between two epochs in a row.
  P.hrp = function (f) {
    this.hrpN++;
    var hdg = num(f[4]), roll = num(f[5]), pitch = num(f[6]), hs = num(f[7]), rs = num(f[8]), ps = num(f[9]), ns = num(f[10]), md = num(f[11]);
    var mode = isNaN(md) ? -1 : Math.trunc(md);
    this.row('HRP', [f[2], fmtMax(hdg, 3), fmtMax(roll, 3), fmtMax(pitch, 3), fmtMax(hs, 3), fmtMax(rs, 3), fmtMax(ps, 3), fix(ns, 0), mode < 0 ? '' : String(mode), '', '', '', '', '', '']);
    if (mode >= 0 && mode <= 4) this.hrpMode[mode]++; else this.hrpMode[5]++;
    var fx = isFixed(mode), fl = isFloat(mode);
    if (fx) this.hrpFixed++; else if (fl) this.hrpFloat++; else this.hrpNone++;
    if (this.hrpFirstMs < 0) this.hrpFirstMs = this.ms;
    if (fx && this.hrpFirstFixedMs < 0) this.hrpFirstFixedMs = this.ms;
    if (!fx) { if (this.runStartMs < 0) { this.runStartMs = this.ms; if (this.hrpHaveLast && this.hrpLastFixed) this.floatEpisodes++; } }
    else if (this.runStartMs >= 0) { var d = this.ms - this.runStartMs; this.nonFixedMs += d; if (d > this.longestNonFixedMs) this.longestNonFixedMs = d; this.runStartMs = -1; }
    this.hrpLastFixed = fx; this.hrpHaveLast = true; this.hrpLastMs = this.ms;
    var j;
    if (!isNaN(pitch)) {
      if (!isNaN(this.lastPitch)) {
        j = Math.abs(pitch - this.lastPitch);
        if (j > this.maxJumpAll) this.maxJumpAll = j; if (j > 2.0) this.jumpsOver2++;
        if (fx && this.lastWasFixed && j > this.maxJumpFixed) this.maxJumpFixed = j;
      }
      this.lastPitch = pitch;
      if (fx) { if (isNaN(this.pitchMinF) || pitch < this.pitchMinF) this.pitchMinF = pitch; if (isNaN(this.pitchMaxF) || pitch > this.pitchMaxF) this.pitchMaxF = pitch; }
      else { if (isNaN(this.pitchMinX) || pitch < this.pitchMinX) this.pitchMinX = pitch; if (isNaN(this.pitchMaxX) || pitch > this.pitchMaxX) this.pitchMaxX = pitch; }
    }
    if (!isNaN(hdg)) {
      if (!isNaN(this.lastHdg)) {
        j = Math.abs(hdg - this.lastHdg); if (j > 180.0) j = 360.0 - j;
        if (j > this.maxHdgJumpAll) this.maxHdgJumpAll = j;
        if (fx && this.lastWasFixed && j > this.maxHdgJumpFixed) this.maxHdgJumpFixed = j;
      }
      this.lastHdg = hdg;
    }
    this.lastWasFixed = fx;
    if (!isNaN(hs)) { if (fx) { this.hsFixSum += hs; this.hsFixN++; if (hs > this.hsFixMax) this.hsFixMax = hs; } else { this.hsFlSum += hs; this.hsFlN++; if (hs > this.hsFlMax) this.hsFlMax = hs; } }
    if (!isNaN(ps)) { if (fx) { this.psFixSum += ps; this.psFixN++; if (ps > this.psFixMax) this.psFixMax = ps; } else { this.psFlSum += ps; this.psFlN++; if (ps > this.psFlMax) this.psFlMax = ps; } }
  };

  P.gga = function (f) {
    this.ggaN++;
    var q = num(f[6]), ns = num(f[7]);
    this.row('GGA', [f[1], '', '', '', '', '', '', fix(ns, 0), fix(q, 0), '', '', '', '', '', '']);
    if (!isNaN(q)) { var k = Math.trunc(q); this.ggaQ[k] = (this.ggaQ[k] || 0) + 1; }
    if (!isNaN(ns)) { var v = Math.trunc(ns); if (v < this.ggaNsMin) this.ggaNsMin = v; if (v > this.ggaNsMax) this.ggaNsMax = v; this.ggaNsSum += v; }
  };

  // SBF blocks by ID (the low 13 bits of the ID field). Offsets are from the start of the block ("$@"), little endian. A "do not use" value in the receiver's floats is below -1e10.
  //   5938 AttEuler: TOW(4) at 8, NrSV at 14, Error at 15, Mode(2) at 16, Heading/Pitch/Roll (float32) at 20/24/28.
  //   5942 AuxAntPositions: TOW at 8, N at 14, SBLength at 15, then one sub-block per antenna from 16: NrSV, Error, AmbiguityType, East/North/Up (float64) at +4/+12/+20.
  // NrSV 255 = "not available"; ambiguity 0 fixed, 1 float, 255 not available.
  P.decodeSbf = function (p, len) {
    var b = this.buf, dv = new DataView(b.buffer, b.byteOffset, b.byteLength);
    var id = (b[p + 4] | (b[p + 5] << 8)) & 0x1FFF;
    if (id === 5938 && len >= 32) {
      this.attN++;
      var tow = dv.getUint32(p + 8, true), nrsv = b[p + 14], err = b[p + 15], mode = b[p + 16] | (b[p + 17] << 8);
      var h = dv.getFloat32(p + 20, true), pi = dv.getFloat32(p + 24, true), r = dv.getFloat32(p + 28, true);
      if (h < -1.0e10) h = NaN; if (pi < -1.0e10) pi = NaN; if (r < -1.0e10) r = NaN;
      this.row('ATT', [String(tow), fmtMax(h, 3), fmtMax(r, 3), fmtMax(pi, 3), '', '', '', String(nrsv), String(mode), String(err & 0xFF), '', '', '', '', '']);
      if (mode >= 0 && mode <= 4) this.attMode[mode]++; else this.attMode[5]++;
      if (isFixed(mode)) this.attFixed++;
      if ((err & 0x0F) !== 0) this.attErr++;
      if (nrsv !== 255) { this.attNsN++; if (nrsv < this.attNsMin) this.attNsMin = nrsv; if (nrsv > this.attNsMax) this.attNsMax = nrsv; this.attNsSum += nrsv; }
    } else if (id === 5942 && len >= 16) {
      this.auxN++;
      var n = b[p + 14], sbl = b[p + 15];
      if (n >= 1 && sbl >= 28 && 16 + 28 <= len) {
        var s = p + 16, tow2 = dv.getUint32(p + 8, true);
        var ns2 = b[s], err2 = b[s + 1], amb = b[s + 2];
        var e = dv.getFloat64(s + 4, true), nn = dv.getFloat64(s + 12, true), u = dv.getFloat64(s + 20, true);
        var dnu = e < -1.0e10 || nn < -1.0e10 || u < -1.0e10;
        var l = dnu ? NaN : Math.sqrt(e * e + nn * nn + u * u);
        this.row('AUX', [String(tow2), '', '', '', '', '', '', String(ns2), '', String(err2), String(amb), dnu ? '' : fmtMax(e, 3), dnu ? '' : fmtMax(nn, 3), dnu ? '' : fmtMax(u, 3), fmtMax(l, 3)]);
        this.auxAmb[amb === 0 ? 0 : amb === 1 ? 1 : amb === 255 ? 2 : 3]++;
        if (err2 !== 0) this.auxErr++;
        if (ns2 !== 255) { this.auxNsN++; if (ns2 < this.auxNsMin) this.auxNsMin = ns2; if (ns2 > this.auxNsMax) this.auxNsMax = ns2; this.auxNsSum += ns2; }
        if (!isNaN(l)) { this.auxLenN++; this.auxLenSum += l; if (l < this.auxLenMin) this.auxLenMin = l; if (l > this.auxLenMax) this.auxLenMax = l; }
      }
    } else this.sbfOther++;
  };

  // The one line the Receiver tab shows while the log runs.
  P.liveStatus = function () {
    if (this.hrpN === 0) return 'no $PSSN,HRP sentences yet (' + this.rawBytes + ' bytes from the receiver)';
    return 'HRP ' + this.hrpN + ' epochs, fixed ' + pct(this.hrpFixed, this.hrpN) + ', now ' + (this.hrpLastFixed ? 'fixed' : 'NOT fixed') + (this.attN > 0 ? ', AttEuler ' + this.attN : '') + (this.auxN > 0 ? ', Aux ' + this.auxN : '');
  };

  // The text block at the top of the saved file, in the order: capture length and error counters, HRP, SBF, GGA. Same wording as AttitudeLog.Summary() in C#.
  P.summary = function () {
    var L = [], names = ['0', '1', '2', '3', '4', 'other'];
    var span = (this.firstMs >= 0 && this.lastMs >= this.firstMs) ? this.lastMs - this.firstMs : 0;
    var openRun = (this.runStartMs >= 0 && this.hrpLastMs >= this.runStartMs) ? this.hrpLastMs - this.runStartMs : 0;
    var longest = Math.max(this.longestNonFixedMs, openRun), nonFixed = this.nonFixedMs + openRun;
    L.push('# ATTITUDE LOG SUMMARY (' + (window.appInfo ? window.appInfo.short : 'TeensyTool') + ')');
    L.push("# Length of the capture: " + dur(span) + " on the Teensy's clock; " + this.rawBytes + " bytes from the receiver; bytes lost to the Teensy's rate limit: " + this.lostBytes + '.');
    L.push('# NMEA sentences with a good checksum: ' + this.nmeaLines + ' (bad: ' + this.badNmea + '); receiver command answers ($R...): ' + this.replyLines + '. SBF blocks with a good CRC: ' + this.sbfBlocks + ' (bad CRC: ' + this.badCrc + ', bad header: ' + this.badHeader + ', other block types: ' + this.sbfOther + ').');
    L.push('# RTCM frames seen on the way to the receiver: ' + this.rtcmFrames + (this.rtcmFrames > 0 ? ' (dropped by the command gate: ' + this.rtcmDropped + ')' : ' (none: no corrections were arriving, or the firmware is older than kin45)') + '.');
    L.push('#');
    L.push("# $PSSN,HRP (heading/pitch per epoch): " + this.hrpN + " epochs. Mode 2/4 = FIXED, 1/3 = FLOAT, 0 = no attitude. With the antennas across the vehicle the receiver's pitch is the vehicle's roll.");
    if (this.hrpN === 0) L.push('#   NO HRP sentences arrived. The profile does not send $PSSN,HRP on this port, or the capture got nothing (firmware older than kin45?).');
    else {
      L.push('#   modes: ' + hist(this.hrpMode, names) + '.');
      L.push('#   FIXED ' + pct(this.hrpFixed, this.hrpN) + ', float ' + pct(this.hrpFloat, this.hrpN) + ', no attitude ' + pct(this.hrpNone, this.hrpN) + '.');
      L.push('#   first epoch to first fixed epoch: ' + (this.hrpFirstFixedMs < 0 ? 'never fixed' : dur(this.hrpFirstFixedMs - this.hrpFirstMs)) + '. Times fixed was lost: ' + this.floatEpisodes + '. Total time not fixed: ' + dur(nonFixed) + ', longest stretch not fixed: ' + dur(longest) + '.');
      L.push('#   pitch while FIXED: ' + D(this.pitchMinF, 2) + ' to ' + D(this.pitchMaxF, 2) + ' deg; while NOT fixed: ' + D(this.pitchMinX, 2) + ' to ' + D(this.pitchMaxX, 2) + ' deg.');
      L.push('#   biggest change of pitch between two epochs in a row: ' + D(this.maxJumpAll, 2) + ' deg (fixed to fixed: ' + D(this.maxJumpFixed, 2) + ' deg); epochs with a change over 2 deg: ' + this.jumpsOver2 + '.');
      L.push('#   biggest change of heading between two epochs in a row: ' + D(this.maxHdgJumpAll, 2) + ' deg (fixed to fixed: ' + D(this.maxHdgJumpFixed, 2) + ' deg).');
      L.push('#   heading std (deg): fixed mean ' + (this.hsFixN > 0 ? D(this.hsFixSum / this.hsFixN, 2) : '-') + ' max ' + (this.hsFixN > 0 ? D(this.hsFixMax, 2) : '-') + '; not fixed mean ' + (this.hsFlN > 0 ? D(this.hsFlSum / this.hsFlN, 2) : '-') + ' max ' + (this.hsFlN > 0 ? D(this.hsFlMax, 2) : '-') + '.');
      L.push('#   pitch std (deg): fixed mean ' + (this.psFixN > 0 ? D(this.psFixSum / this.psFixN, 2) : '-') + ' max ' + (this.psFixN > 0 ? D(this.psFixMax, 2) : '-') + '; not fixed mean ' + (this.psFlN > 0 ? D(this.psFlSum / this.psFlN, 2) : '-') + ' max ' + (this.psFlN > 0 ? D(this.psFlMax, 2) : '-') + '.');
    }
    L.push('#');
    if (this.attN === 0 && this.auxN === 0) L.push('# SBF blocks AttEuler/AuxAntPositions: none. The profile does not send them (the diagnostic_binary profile does); with them the log also shows satellites per antenna and the baseline length.');
    else {
      L.push('# AttEuler (SBF 5938): ' + this.attN + ' blocks, modes ' + hist(this.attMode, names) + ', fixed ' + pct(this.attFixed, this.attN) + ', blocks with an error flag: ' + this.attErr + ', satellites ' + (this.attNsN > 0 ? this.attNsMin + '-' + this.attNsMax + ' (mean ' + D(this.attNsSum / this.attNsN, 1) + ')' : '-') + '.');
      L.push('# AuxAntPositions (SBF 5942): ' + this.auxN + ' blocks; satellites on the second antenna ' + (this.auxNsN > 0 ? this.auxNsMin + '-' + this.auxNsMax + ' (mean ' + D(this.auxNsSum / this.auxNsN, 1) + ')' : '-')
        + '; ambiguities: fixed ' + this.auxAmb[0] + ', float ' + this.auxAmb[1] + ', not available ' + this.auxAmb[2] + ', other ' + this.auxAmb[3] + '; blocks with an error: ' + this.auxErr + '.');
      L.push('#   baseline length between the antennas: ' + (this.auxLenN > 0 ? D(this.auxLenMin, 3) + ' to ' + D(this.auxLenMax, 3) + ' m (mean ' + D(this.auxLenSum / this.auxLenN, 3) + ') from ' + this.auxLenN + ' blocks. It should be constant: compare with the measured distance.' : 'no position in any block.'));
    }
    L.push('#');
    var qn = Object.keys(this.ggaQ).map(Number).sort(function (a, b) { return a - b; }), gs = [];
    for (var k = 0; k < qn.length; k++) gs.push('quality ' + qn[k] + ' ' + this.ggaQ[qn[k]]);
    L.push('# GGA (position): ' + this.ggaN + ' sentences; ' + (gs.length ? gs.join(', ') : 'none') + '; satellites ' + (this.ggaN > 0 && this.ggaNsMax >= 0 ? this.ggaNsMin + '-' + this.ggaNsMax + ' (mean ' + D(this.ggaNsSum / this.ggaN, 1) + ')' : '-') + '. (quality 4 = RTK fixed, 5 = RTK float)');
    return L.join('\n') + '\n';
  };

  P.fileText = function () {
    return this.summary() + '#\n# CSV below: pc_time = PC clock, teensy_ms = Teensy clock, kind HRP/ATT/AUX/GGA; rx_time = the receiver\'s own time (HRP/GGA: hhmmss.ss, ATT/AUX: GPS time of week in ms). Empty = not available.\n'
      + CSV_HEADER + '\n' + (this.rows.length ? this.rows.join('\n') + '\n' : '');
  };

  root.AttitudeLog = AttitudeLog;
  if (typeof module !== 'undefined' && module.exports) module.exports = AttitudeLog;
})(typeof window !== 'undefined' ? window : this);

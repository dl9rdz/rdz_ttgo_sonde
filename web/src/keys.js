/* Functions of the two buttons. They depend on the active screen (key1action/key2action in
 * screens*.txt), so the firmware reports them in /decoder.json: "keys" has one action code
 * per entry of KEY_CMDS. */

/** /control commands of the keys: button 1 short, double, medium, long, then button 2. */
export const KEY_CMDS = ['rx', 'scan', 'spec', 'wifi', 'rx2', 'scan2', 'spec2', 'wifi2'];

/* Action codes, same values as ACT_* in Sonde.h */
export const ACT = {
  SCANNER: 0, WIFI: 61, SPECTRUM: 62, RECEIVER: 63, NEXT_SCREEN: 64, NEXT_FREQ: 65, PREV_FREQ: 66, NONE: 255,
};

/* Spectrum mode does not use the screens file, see loopSpectrum() */
const SPECTRUM_KEYS = [ACT.NEXT_FREQ, ACT.SCANNER, ACT.NONE, ACT.WIFI, ACT.NONE, ACT.NONE, ACT.NONE, ACT.NONE];

/** Action codes for a /decoder.json reply, or null if unknown (older firmware, Wi-Fi scan, ...). */
export function keyActions(data) {
  if (data.state === 'spectrum') return SPECTRUM_KEYS;
  return Array.isArray(data.keys) ? data.keys : null;
}

/** Text for an action code, '' if the key has no function. */
export function actionText(code) {
  switch (code) {
    case ACT.SCANNER: return 'Scanner';
    case ACT.WIFI: return 'Restart Wi-Fi';
    case ACT.SPECTRUM: return 'Spectrum';
    case ACT.RECEIVER: return 'Receiver';
    case ACT.NEXT_SCREEN: return 'Next screen';
    case ACT.NEXT_FREQ:
    case ACT.PREV_FREQ: return 'Next frequency'; /* "previous" is not implemented */
    default:
  }
  if (code < 10) return `Screen ${code}`;
  if (code > ACT.PREV_FREQ && code <= 90) return `+${code - 64} kHz`;
  return '';
}

/** Command of the first key that has one of the wanted actions (best first), or null. */
export function cmdFor(keys, wanted) {
  for (const code of wanted) {
    const i = keys.indexOf(code);
    if (i >= 0) return KEY_CMDS[i];
  }
  return null;
}

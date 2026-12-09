// Keeping a quad's settings across a firmware update.
//
// Betaflight stores its settings as one record per parameter group (PG). When
// a new firmware has a group the saved settings lack (a feature built in for
// the first time, like the OSD), it throws all of them away and starts from
// defaults; on a real board the pilot then pastes back a backup. The sim does
// that step itself: it takes the defaults the new firmware wrote and puts
// back every group the old settings hold in the same version and size, so
// only the new or changed groups start from defaults. Same file format as
// Betaflight's config_eeprom.c.

const HEADER = 2; // eepromConfigVersion, magic 0xBE
const RECORD = 6; // size u16, pgn u16, version u8, flags u8, then the data

function crc16ccitt(crc, bytes) {
  for (const b of bytes) {
    crc ^= b << 8;
    for (let i = 0; i < 8; i++) crc = crc & 0x8000 ? ((crc << 1) ^ 0x1021) & 0xffff : (crc << 1) & 0xffff;
  }
  return crc;
}

// The records of a saved EEPROM, or null if it isn't a valid one
export function parseEeprom(bytes) {
  if (!bytes || bytes.length < HEADER + 4 || bytes[1] !== 0xbe) return null;
  const records = [];
  let o = HEADER;
  for (;;) {
    if (o + 2 > bytes.length) return null;
    const size = bytes[o] | (bytes[o + 1] << 8);
    if (size === 0) break; // footer
    if (size < RECORD || o + size > bytes.length) return null;
    records.push({ pgn: bytes[o + 2] | (bytes[o + 3] << 8), version: bytes[o + 4], flags: bytes[o + 5], data: bytes.subarray(o + RECORD, o + size) });
    o += size;
  }
  const end = o + 2;
  if (end + 2 > bytes.length || crc16ccitt(0xffff, bytes.subarray(0, end + 2)) !== 0x1d0f) return null;
  return { version: bytes[0], records, length: end + 2 };
}

function buildEeprom(version, records, size) {
  const out = new Uint8Array(size);
  out[0] = version;
  out[1] = 0xbe;
  let o = HEADER;
  for (const r of records) {
    const n = RECORD + r.data.length;
    out[o] = n & 0xff; out[o + 1] = n >> 8;
    out[o + 2] = r.pgn & 0xff; out[o + 3] = r.pgn >> 8;
    out[o + 4] = r.version; out[o + 5] = r.flags;
    out.set(r.data, o + RECORD);
    o += n;
  }
  o += 2; // footer: terminator 0
  const crc = crc16ccitt(0xffff, out.subarray(0, o));
  const inv = ~(((crc & 0xff) << 8) | (crc >> 8)) & 0xffff; // stored as Betaflight does
  out[o] = inv & 0xff;
  out[o + 1] = inv >> 8;
  return out;
}

// saved: the settings the quad had; fresh: what the new firmware left after
// booting with them. Returns the merged settings, or null when there is
// nothing to merge (the firmware kept them, or they can't be read).
export function mergeEeprom(saved, fresh) {
  const a = parseEeprom(saved), b = parseEeprom(fresh);
  if (!a || !b || a.version !== b.version) return null;
  const key = (r) => `${r.pgn}/${r.flags}`;
  const old = new Map(a.records.map((r) => [key(r), r]));
  const sameLayout = a.records.length === b.records.length && b.records.every((r) => {
    const o = old.get(key(r));
    return o && o.version === r.version && o.data.length === r.data.length;
  });
  if (sameLayout) return null; // the firmware loaded them as they were
  let kept = 0;
  const records = b.records.map((r) => {
    const o = old.get(key(r));
    if (o && o.version === r.version && o.data.length === r.data.length) {
      kept++;
      return o;
    }
    return r;
  });
  if (!kept) return null;
  return { eeprom: buildEeprom(b.version, records, fresh.length), kept, reset: b.records.length - kept };
}

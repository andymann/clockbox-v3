// ClockBox v3 web flasher: Intel HEX parser + AVR109 (Caterina bootloader) over Web Serial.
// No DOM access here, so the module can also be tested under Node with a mock port.

export const CLOCKBOX_FILTERS = [
  { usbVendorId: 0x2341 }, // Arduino LLC (Leonardo / Micro, app and bootloader)
  { usbVendorId: 0x2a03 }, // Arduino SRL
  { usbVendorId: 0x1b4f }, // SparkFun (Pro Micro)
];

const PAGE_SIZE = 128;            // ATmega32u4 flash page in bytes
const MAX_APP_SIZE = 0x7000;      // 28 KiB: 32 KiB flash minus 4 KiB Caterina bootloader
const SIGNATURE_32U4 = [0x1e, 0x95, 0x87];

export function parseIntelHex(text) {
  const mem = new Map();
  let base = 0;
  let maxAddr = 0;
  let sawEof = false;
  const lines = text.split(/\r?\n/);
  for (let n = 0; n < lines.length; n++) {
    const line = lines[n].trim();
    if (!line) continue;
    if (line[0] !== ':' || line.length < 11 || line.length % 2 === 0) {
      throw new Error(`HEX line ${n + 1}: malformed`);
    }
    const bytes = [];
    for (let i = 1; i < line.length; i += 2) {
      const b = parseInt(line.substr(i, 2), 16);
      if (Number.isNaN(b)) throw new Error(`HEX line ${n + 1}: invalid hex digits`);
      bytes.push(b);
    }
    const len = bytes[0];
    if (bytes.length !== len + 5) throw new Error(`HEX line ${n + 1}: length mismatch`);
    const sum = bytes.reduce((a, b) => a + b, 0) & 0xff;
    if (sum !== 0) throw new Error(`HEX line ${n + 1}: checksum error`);
    const addr = (bytes[1] << 8) | bytes[2];
    const type = bytes[3];
    const data = bytes.slice(4, 4 + len);
    if (type === 0x00) {
      for (let i = 0; i < len; i++) {
        const a = base + addr + i;
        mem.set(a, data[i]);
        if (a + 1 > maxAddr) maxAddr = a + 1;
      }
    } else if (type === 0x01) {
      sawEof = true;
      break;
    } else if (type === 0x02) {
      base = ((data[0] << 8) | data[1]) << 4;
    } else if (type === 0x04) {
      base = ((data[0] << 8) | data[1]) << 16;
    }
    // 0x03 / 0x05 (start address) are irrelevant for AVR
  }
  if (!sawEof) throw new Error('HEX file has no end-of-file record (truncated download?)');
  if (maxAddr === 0) throw new Error('HEX file contains no data');
  const size = Math.ceil(maxAddr / PAGE_SIZE) * PAGE_SIZE;
  const image = new Uint8Array(size).fill(0xff);
  for (const [a, b] of mem) image[a] = b;
  return image;
}

// Buffered reader over a Web Serial port with per-read timeouts.
class PortIO {
  constructor(port) {
    this.port = port;
    this.buf = [];
    this.waiter = null;
    this.closed = false;
    this.reader = port.readable.getReader();
    this.loop = this._readLoop();
  }

  async _readLoop() {
    try {
      for (;;) {
        const { value, done } = await this.reader.read();
        if (done) break;
        if (value) for (const b of value) this.buf.push(b);
        if (this.waiter) this.waiter();
      }
    } catch (_) {
      // port went away
    } finally {
      this.closed = true;
      if (this.waiter) this.waiter();
    }
  }

  async read(n, timeoutMs = 1000) {
    const deadline = Date.now() + timeoutMs;
    while (this.buf.length < n) {
      if (this.closed) throw new Error('Serial port closed unexpectedly');
      const left = deadline - Date.now();
      if (left <= 0) throw new Error(`Timeout waiting for bootloader (${this.buf.length}/${n} bytes)`);
      await new Promise((resolve) => {
        const t = setTimeout(resolve, left);
        this.waiter = () => { clearTimeout(t); resolve(); };
      });
      this.waiter = null;
    }
    return Uint8Array.from(this.buf.splice(0, n));
  }

  async write(bytes) {
    const w = this.port.writable.getWriter();
    try {
      await w.write(bytes instanceof Uint8Array ? bytes : Uint8Array.from(bytes));
    } finally {
      w.releaseLock();
    }
  }

  async close() {
    try { await this.reader.cancel(); } catch (_) {}
    try { this.reader.releaseLock(); } catch (_) {}
    await this.loop;
    try { await this.port.close(); } catch (_) {}
  }
}

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

// Opening the running sketch's CDC port at 1200 baud and dropping DTR makes
// the Arduino core jump into the Caterina bootloader (which then waits ~8 s).
export async function resetToBootloader(port) {
  await port.open({ baudRate: 1200 });
  try { await port.setSignals({ dataTerminalReady: false }); } catch (_) {}
  await sleep(100);
  await port.close();
}

export class Avr109 {
  constructor(port, log = () => {}) {
    this.port = port;
    this.log = log;
  }

  async open() {
    await this.port.open({ baudRate: 57600 });
    this.io = new PortIO(this.port);
  }

  async close() {
    if (this.io) await this.io.close();
  }

  async cmd(bytes, replyLen, timeoutMs) {
    await this.io.write(bytes);
    return replyLen ? this.io.read(replyLen, timeoutMs) : new Uint8Array(0);
  }

  async expectCR(bytes, what, timeoutMs) {
    const r = await this.cmd(bytes, 1, timeoutMs);
    if (r[0] !== 0x0d) throw new Error(`Bootloader rejected "${what}" (got 0x${r[0].toString(16)})`);
  }

  async identify() {
    const id = new TextDecoder().decode(await this.cmd([0x53], 7)); // 'S'
    this.log(`Bootloader: ${id}`);
    if (!id.startsWith('CATERIN')) throw new Error(`Unexpected bootloader "${id}"`);
    const b = await this.cmd([0x62], 3); // 'b' block support
    if (b[0] !== 0x59) throw new Error('Bootloader has no block mode');
    this.blockSize = (b[1] << 8) | b[2];
    const sig = await this.cmd([0x73], 3); // 's' -> reversed signature
    const s = [sig[2], sig[1], sig[0]];
    this.log(`Signature: ${s.map((x) => x.toString(16).padStart(2, '0')).join(' ')}`);
    if (s.some((x, i) => x !== SIGNATURE_32U4[i])) {
      throw new Error('Device is not an ATmega32u4; refusing to flash');
    }
  }

  async setAddress(byteAddr) {
    const w = byteAddr >> 1; // AVR109 flash addresses are word addresses
    await this.expectCR([0x41, (w >> 8) & 0xff, w & 0xff], 'set address');
  }

  async flash(image, onProgress = () => {}) {
    if (image.length > MAX_APP_SIZE) {
      throw new Error(`Firmware is ${image.length} bytes; max is ${MAX_APP_SIZE}`);
    }
    await this.identify();
    await this.expectCR([0x50], 'enter programming mode'); // 'P'
    this.log('Erasing…');
    await this.expectCR([0x65], 'chip erase', 10000); // 'e'

    const chunk = Math.min(PAGE_SIZE, this.blockSize || PAGE_SIZE);
    const total = image.length * 2; // write + verify
    let done = 0;

    this.log(`Writing ${image.length} bytes…`);
    for (let a = 0; a < image.length; a += chunk) {
      const data = image.subarray(a, a + chunk);
      await this.setAddress(a);
      const hdr = [0x42, (data.length >> 8) & 0xff, data.length & 0xff, 0x46]; // 'B' len 'F'
      const pkt = new Uint8Array(hdr.length + data.length);
      pkt.set(hdr);
      pkt.set(data, hdr.length);
      await this.expectCR(pkt, `write block @0x${a.toString(16)}`, 2000);
      done += data.length;
      onProgress(done / total, 'Writing');
    }

    this.log('Verifying…');
    for (let a = 0; a < image.length; a += chunk) {
      const len = Math.min(chunk, image.length - a);
      await this.setAddress(a);
      const got = await this.cmd([0x67, (len >> 8) & 0xff, len & 0xff, 0x46], len, 2000); // 'g' len 'F'
      for (let i = 0; i < len; i++) {
        if (got[i] !== image[a + i]) {
          throw new Error(`Verify failed at 0x${(a + i).toString(16)}`);
        }
      }
      done += len;
      onProgress(done / total, 'Verifying');
    }

    await this.expectCR([0x4c], 'leave programming mode'); // 'L'
    await this.expectCR([0x45], 'exit bootloader'); // 'E' -> starts new firmware
    this.log('Done.');
  }
}

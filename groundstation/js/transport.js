// Byte transports for the ground station. Both deliver raw protocol bytes to onBytes(Uint8Array) and accept
// send(Uint8Array). The WebSocket transport also carries the SIL bridge's JSON side channel (onText / sendText).

export class SerialTransport {
  // USB-CDC: the baud rate is ignored by the ESP32-S3's native USB, but Web Serial needs one.
  static supported() { return typeof navigator !== 'undefined' && 'serial' in navigator; }
  constructor({ onBytes, onClose }) { this.onBytes = onBytes; this.onClose = onClose; this.kind = 'usb'; }
  async open() {
    this.port = await navigator.serial.requestPort();
    await this.port.open({ baudRate: 115200 });
    this.writer = this.port.writable.getWriter();
    this._closing = false;
    this._loop();
  }
  async _loop() {
    while (this.port.readable && !this._closing) {
      this.reader = this.port.readable.getReader();
      try {
        for (;;) {
          const { value, done } = await this.reader.read();
          if (done) break;
          if (value) this.onBytes(value);
        }
      } catch (e) { /* device unplugged or read error: fall through */ }
      finally { this.reader.releaseLock(); }
    }
    this.onClose?.();
  }
  async send(bytes) { if (this.writer) await this.writer.write(bytes); }
  sendText() { /* no side channel on a real car */ }
  async close() {
    this._closing = true;
    try { await this.reader?.cancel(); } catch (e) { /* ignore */ }
    try { this.writer?.releaseLock(); } catch (e) { /* ignore */ }
    try { await this.port?.close(); } catch (e) { /* ignore */ }
  }
}

export class WsTransport {
  constructor({ url, onBytes, onText, onClose }) {
    this.url = url; this.onBytes = onBytes; this.onText = onText; this.onClose = onClose; this.kind = 'sil';
  }
  open() {
    return new Promise((resolve, reject) => {
      const ws = new WebSocket(this.url);
      ws.binaryType = 'arraybuffer';
      ws.onopen = () => resolve();
      ws.onerror = () => reject(new Error(`cannot connect to ${this.url}`));
      ws.onclose = () => this.onClose?.();
      ws.onmessage = (ev) => {
        if (typeof ev.data === 'string') {
          try { this.onText?.(JSON.parse(ev.data)); } catch (e) { /* ignore bad JSON */ }
        } else {
          this.onBytes(new Uint8Array(ev.data));
        }
      };
      this.ws = ws;
    });
  }
  send(bytes) { if (this.ws?.readyState === 1) this.ws.send(bytes); }
  sendText(obj) { if (this.ws?.readyState === 1) this.ws.send(JSON.stringify(obj)); }
  close() { this.ws?.close(); }
}

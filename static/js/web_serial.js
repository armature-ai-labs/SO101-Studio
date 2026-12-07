/**
 * Web Serial API Driver for direct browser-to-hardware communication
 * with Feetech STS3215 Serial Bus Servos (SO-100 / SO-101 arm).
 */

export class BrowserWebSerial {
  constructor(armRole = 'follower') {
    this.armRole = armRole;
    this.port = null;
    this.reader = null;
    this.writer = null;
    this.isConnected = false;
    this.baudRate = 1000000;
  }

  isSupported() {
    return 'serial' in navigator;
  }

  async connect(baud = 1000000) {
    if (!this.isSupported()) {
      throw new Error('Web Serial API is not supported in this browser. Please use Chrome, Edge, or the Backend Serial Port.');
    }

    this.baudRate = baud;
    try {
      this.port = await navigator.serial.requestPort();
      await this.port.open({
        baudRate: this.baudRate,
        dataBits: 8,
        stopBits: 1,
        parity: 'none',
        bufferSize: 4096,
      });

      this.writer = this.port.writable.getWriter();
      this.isConnected = true;
      return true;
    } catch (err) {
      this.isConnected = false;
      throw err;
    }
  }

  async sendPacket(packetBytes) {
    if (!this.isConnected || !this.writer) return;
    try {
      const data = new Uint8Array(packetBytes);
      await this.writer.write(data);
    } catch (e) {
      console.error('Serial write error:', e);
    }
  }

  async disconnect() {
    this.isConnected = false;
    if (this.writer) {
      try {
        await this.writer.close();
      } catch (e) {}
      this.writer = null;
    }
    if (this.port) {
      try {
        await this.port.close();
      } catch (e) {}
      this.port = null;
    }
  }
}

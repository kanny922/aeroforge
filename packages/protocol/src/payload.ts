/**
 * 小端负载读写器：所有多字节量走 DataView，浮点用 get/setFloat32
 * （禁止位运算拼 float，避免端序与 NaN 规范化陷阱）。
 * 读取侧按 MAVLink v2 语义处理截断负载：尾部缺失字节视为 0。
 */

/** 写入器：按线序 push 字段，最后取 bytes */
export class PayloadWriter {
  readonly bytes: Uint8Array;
  private readonly view: DataView;
  private offset = 0;

  constructor(length: number) {
    this.bytes = new Uint8Array(length);
    this.view = new DataView(this.bytes.buffer);
  }

  u8(value: number): void {
    this.view.setUint8(this.offset, value & 0xff);
    this.offset += 1;
  }

  u16(value: number): void {
    this.view.setUint16(this.offset, value & 0xffff, true);
    this.offset += 2;
  }

  i16(value: number): void {
    this.view.setInt16(this.offset, value | 0, true);
    this.offset += 2;
  }

  u32(value: number): void {
    this.view.setUint32(this.offset, value >>> 0, true);
    this.offset += 4;
  }

  i32(value: number): void {
    this.view.setInt32(this.offset, value | 0, true);
    this.offset += 4;
  }

  f32(value: number): void {
    this.view.setFloat32(this.offset, value, true);
    this.offset += 4;
  }

  /** 定长 ASCII 字段：截断/补 NUL（param_id 等 char[N]） */
  ascii(value: string, length: number): void {
    for (let i = 0; i < length; i++) {
      this.bytes[this.offset + i] = i < value.length ? value.charCodeAt(i) & 0xff : 0;
    }
    this.offset += length;
  }
}

/** 读取器：短负载尾部自动补 0；按 expectedLength 分配，不越界 */
export class PayloadReader {
  private readonly bytes: Uint8Array;
  private readonly view: DataView;
  private offset = 0;

  constructor(payload: Uint8Array, expectedLength: number) {
    this.bytes = new Uint8Array(expectedLength);
    this.bytes.set(payload.subarray(0, Math.min(payload.length, expectedLength)));
    this.view = new DataView(this.bytes.buffer);
  }

  u8(): number {
    const value = this.view.getUint8(this.offset);
    this.offset += 1;
    return value;
  }

  u16(): number {
    const value = this.view.getUint16(this.offset, true);
    this.offset += 2;
    return value;
  }

  i16(): number {
    const value = this.view.getInt16(this.offset, true);
    this.offset += 2;
    return value;
  }

  u32(): number {
    const value = this.view.getUint32(this.offset, true);
    this.offset += 4;
    return value;
  }

  i32(): number {
    const value = this.view.getInt32(this.offset, true);
    this.offset += 4;
    return value;
  }

  f32(): number {
    const value = this.view.getFloat32(this.offset, true);
    this.offset += 4;
    return value;
  }

  /** 定长 ASCII 字段，遇首个 NUL 截断 */
  ascii(length: number): string {
    let result = '';
    for (let i = 0; i < length; i++) {
      const byte = this.bytes[this.offset + i]!;
      if (byte === 0) break;
      result += String.fromCharCode(byte);
    }
    this.offset += length;
    return result;
  }
}
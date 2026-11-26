/**
 * 定长环形缓冲（零依赖）。用于实时曲线滚动窗口、Worker 侧估计历史等。
 * 写满后覆盖最旧元素；读取顺序 = 写入顺序（时间升序）。
 */

export class RingBuffer<T> {
  private readonly storage: (T | undefined)[];
  private start = 0;
  private count = 0;

  constructor(readonly capacity: number) {
    this.storage = new Array<T | undefined>(capacity);
  }

  get length(): number {
    return this.count;
  }

  push(value: T): void {
    if (this.count < this.capacity) {
      this.storage[(this.start + this.count) % this.capacity] = value;
      this.count++;
    } else {
      this.storage[this.start] = value;
      this.start = (this.start + 1) % this.capacity;
    }
  }

  /** 第 index 个元素（0 = 最旧），越界返回 undefined */
  at(index: number): T | undefined {
    if (index < 0 || index >= this.count) return undefined;
    return this.storage[(this.start + index) % this.capacity];
  }

  /** 最旧元素 */
  oldest(): T | undefined {
    return this.at(0);
  }

  /** 最新元素 */
  newest(): T | undefined {
    return this.at(this.count - 1);
  }

  /** 按时间升序复制为普通数组（渲染/回放消费，不暴露内部存储） */
  toArray(): T[] {
    const result: T[] = [];
    for (let i = 0; i < this.count; i++) result.push(this.storage[(this.start + i) % this.capacity]!);
    return result;
  }

  forEach(callback: (value: T) => void): void {
    for (let i = 0; i < this.count; i++) callback(this.storage[(this.start + i) % this.capacity]!);
  }

  clear(): void {
    this.start = 0;
    this.count = 0;
  }
}

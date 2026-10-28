/** Bounded original evidence queue with cumulative, loss-visible drain receipts. */
export class BoundedOriginalHistory {
  constructor(capacity, label) {
    if (!Number.isSafeInteger(capacity) || capacity < 1 || typeof label !== 'string' || !label)
      throw new Error('Bounded original history configuration required');
    this.capacity = capacity;
    this.label = label;
    this.rows = [];
    this.drained = 0;
    this.dropped = 0;
  }
  push(row) {
    if (row === null || typeof row !== 'object') throw new Error('Original history row required');
    if (this.rows.length >= this.capacity) { this.dropped++; return false; }
    this.rows.push(row);
    return true;
  }
  drain(limit = this.capacity) {
    if (!Number.isSafeInteger(limit) || limit < 1 || limit > this.capacity)
      throw new Error('Bounded original history drain required');
    const start = this.drained;
    const rows = this.rows.splice(0, limit);
    this.drained += rows.length;
    return {start, end: this.drained, dropped: this.dropped, rows};
  }
  snapshot() { return structuredClone(this.rows); }
}

// Bounded in-memory index over HTTP receipt rows; raw snapshots remain archived.
const STATE_TYPES = new Set(['tracking', 'release']);

export class G4ActionEvidence {
  #pending = new Map();
  #grabs = new Map();
  #states = new Map();
  #event = null;
  constructor({pendingLimit = 64, grabLimit = 200} = {}) {
    if (pendingLimit !== 64 || grabLimit !== 200) throw Error('Exact G4 action evidence bounds');
    this.pendingLimit = pendingLimit;
    this.grabLimit = grabLimit;
  }
  beginEvent(source) {
    if (typeof source !== 'bigint' || source < 0n) throw Error('Original event source required');
    this.#event = {source, states: new Map()};
  }
  endEvent() { this.#event = null; }
  offer(action) {
    if (!action || action.action_type !== 'begin_grab' && !STATE_TYPES.has(action.action_type)) return false;
    if (typeof action.action_id !== 'string' || !action.action_id ||
        typeof action.source_time_ns !== 'bigint' || typeof action.channel !== 'string')
      throw Error('Original bounded action identity required');
    if (this.#pending.has(action.action_id)) throw Error('duplicate_pending_original_action');
    this.#pending.set(action.action_id, action);
    if (this.#pending.size > this.pendingLimit) throw Error('bounded_pending_action_evidence_exceeded');
    return true;
  }
  acknowledge(ack, receipt) {
    const action = this.#pending.get(ack?.action_id);
    if (!action) return false;
    this.#pending.delete(ack.action_id);
    if (ack.action_type !== action.action_type || ack.channel !== action.channel ||
        ack.sequence !== action.sequence)
      throw Error('original_action_ack_context_mismatch');
    if (receipt?.client_admitted !== true || ack.accepted !== true) return true;
    const row = {action, ack, received_ns: receipt.received_ns, client_admitted: true};
    if (action.action_type === 'begin_grab') {
      if (this.#grabs.has(action.action_id)) throw Error('duplicate_original_grab_ack');
      this.#grabs.set(action.action_id, row);
      if (this.#grabs.size > this.grabLimit) throw Error('exact_g4_grab_ack_bound_exceeded');
      return true;
    }
    if (typeof action.payload?.pressed !== 'boolean') throw Error('original_state_edge_required');
    const key = `${action.action_type}:${action.channel}:${action.payload.pressed}`;
    const prior = this.#states.get(key);
    if (!prior || action.source_time_ns > prior.action.source_time_ns ||
        action.source_time_ns === prior.action.source_time_ns &&
          BigInt(ack.ack_time_ns) > BigInt(prior.ack.ack_time_ns))
      this.#states.set(key, row);
    if (this.#states.size > 8) throw Error('bounded_latest_state_witness_exceeded');
    const event = this.#event;
    if (event && action.source_time_ns >= event.source) {
      const losses = ['tracking', 'release'].map(type => event.states.get(`${type}:${action.channel}:false`));
      const eligible = action.action_type !== 'tracking' || !action.payload.pressed ||
        losses.every(loss => loss && action.source_time_ns > loss.action.source_time_ns);
      const first = event.states.get(key);
      if (eligible && (!first || action.source_time_ns < first.action.source_time_ns)) event.states.set(key, row);
      if (event.states.size > 8) throw Error('bounded_event_state_witness_exceeded');
    }
    return true;
  }
  rows() { return [...this.#grabs.values(), ...this.#states.values()]; }
  stateAck(type, side, pressed, afterSource = 0n) {
    const key = `${type}:${side}:${pressed}`;
    const row = this.#event && afterSource >= this.#event.source ? this.#event.states.get(key) : this.#states.get(key);
    return row && row.action.source_time_ns >= afterSource ? [row] : [];
  }
  freshRestore(side, losses) {
    const relevant = losses.filter(row => row.action.channel === side);
    if (relevant.length !== 2 || !relevant.some(row => row.action.action_type === 'tracking') ||
        !relevant.some(row => row.action.action_type === 'release'))
      throw Error('Both original tracking and release losses required');
    const after = relevant.reduce((value, loss) => loss.action.source_time_ns > value ? loss.action.source_time_ns : value, 0n) + 1n;
    const row = this.stateAck('tracking', side, true, after)[0];
    return row && relevant.every(loss => row.action.source_time_ns > loss.action.source_time_ns) ? row : null;
  }
  get counts() {
    return {pending: this.#pending.size, grabs: this.#grabs.size, states: this.#states.size};
  }
}

export function retainMotionMarkers(held, rows) {
  for (const row of rows) {
    if (!['motion_start', 'motion_end'].includes(row.name)) continue;
    if (held.has(row.name)) throw Error('duplicate_original_motion_marker');
    held.set(row.name, structuredClone(row));
  }
}

export function grabGenerationOrder(rows, side) {
  if (!['left', 'right'].includes(side)) throw Error('Original grab side required');
  const index = side === 'left' ? 0 : 1;
  const ids = new Set(), generations = [];
  for (const row of rows) {
    const generation = row.ack.grab_generations[index];
    if (row.action.channel !== side || row.ack.channel !== side || ids.has(row.ack.action_id) ||
        generations.length && BigInt(generation) <= BigInt(generations.at(-1)))
      throw Error('distinct_monotonic_owner_grab_generations_required:' + side);
    ids.add(row.ack.action_id); generations.push(generation);
  }
  return generations;
}

// Freeze the synthetic input producer before using this terminal drain gate.
export function terminalEvidenceDrained(transport, evidence) {
  const stream = transport?.stream;
  return evidence.counts.pending === 0 && transport?.pendingActions === 0 &&
    transport?.pendingPoses === 0 && transport?.ordinaryTransport?.failed !== true &&
    (!stream || stream.pendingOffers === 0 && stream.pendingBytes === 0 && stream.bufferedBytes === 0);
}

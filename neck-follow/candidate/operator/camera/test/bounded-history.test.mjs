import test from 'node:test';
import assert from 'node:assert/strict';
import {BoundedOriginalHistory} from '../bounded-history.mjs';

test('drains preserve every row with cumulative original sequence bounds',()=>{
  const h=new BoundedOriginalHistory(3,'clock');
  h.push({id:0});h.push({id:1});h.push({id:2});
  assert.deepEqual(h.drain(2),{start:0,end:2,dropped:0,rows:[{id:0},{id:1}]});
  h.push({id:3});h.push({id:4});
  assert.deepEqual(h.drain(3),{start:2,end:5,dropped:0,rows:[{id:2},{id:3},{id:4}]});
  assert.deepEqual(h.drain(3),{start:5,end:5,dropped:0,rows:[]});
});

test('overflow is visible and never overwritten into a false complete prefix',()=>{
  const h=new BoundedOriginalHistory(2,'events');
  assert.equal(h.push({id:1}),true);assert.equal(h.push({id:2}),true);assert.equal(h.push({id:3}),false);
  assert.deepEqual(h.drain(),{start:0,end:2,dropped:1,rows:[{id:1},{id:2}]});
});

test('drain limits and configuration are bounded',()=>{
  assert.throws(()=>new BoundedOriginalHistory(0,'x'),/configuration/);
  const h=new BoundedOriginalHistory(2,'x');
  assert.throws(()=>h.drain(3),/drain required/);
  assert.throws(()=>h.push(null),/row required/);
});

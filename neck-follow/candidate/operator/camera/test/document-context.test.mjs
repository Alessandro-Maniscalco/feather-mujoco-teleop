import test from 'node:test';
import assert from 'node:assert/strict';

test('one document retains its context over fresh data sessions and separate documents differ',async()=>{
 const a=await import('../control-http.mjs?document-qualification-a');
 const b=await import('../control-http.mjs?document-qualification-b');
 assert.match(a.DOCUMENT_EPOCH,/^[a-f0-9]{32}$/);assert.match(b.DOCUMENT_EPOCH,/^[a-f0-9]{32}$/);
 assert.notEqual(a.DOCUMENT_EPOCH,b.DOCUMENT_EPOCH);
 assert.equal(a.controlHeaders('old-session')['X-Teleop-Document-Epoch'],a.DOCUMENT_EPOCH);
 assert.equal(a.controlHeaders('fresh-session')['X-Teleop-Document-Epoch'],a.DOCUMENT_EPOCH);
 assert.equal(a.clientHeaders['X-Teleop-Document-Epoch'],a.DOCUMENT_EPOCH);
 assert.ok(Object.isFrozen(a.clientHeaders));assert.ok(Object.isFrozen(a.controlHeaders('fresh-session')));
 assert.equal(a.controlHeaders('fresh-session')['X-Teleop-Session-Epoch'],'fresh-session');
 assert.equal(a.clientHeaders['X-Teleop-Session-Epoch'],undefined);
});

test('a preview can rotate the document lease without changing previously issued headers',async()=>{
 const app=await import('../control-http.mjs?preview-document-rejoin');
 const old=app.controlHeaders('prior-owner'),before=app.DOCUMENT_EPOCH;
 app.renewPreviewDocument();
 assert.match(app.DOCUMENT_EPOCH,/^[a-f0-9]{32}$/);
 assert.notEqual(app.DOCUMENT_EPOCH,before);
 assert.equal(old['X-Teleop-Document-Epoch'],before);
 const current=app.controlHeaders('fresh-owner');
 assert.equal(current['X-Teleop-Document-Epoch'],app.DOCUMENT_EPOCH);
 assert.equal(current['X-Teleop-Session-Epoch'],'fresh-owner');
});

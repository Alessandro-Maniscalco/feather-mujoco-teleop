import gzip, json, os, pathlib, subprocess, sys, tempfile, unittest
P=pathlib.Path(__file__).resolve().parent
STAGE=P
sys.path.insert(0,str(STAGE))
import route_qualification as route

class BrowserCap(unittest.TestCase):
 def test_adapter_profile_and_source_anchors(self):
  with tempfile.TemporaryDirectory() as d:
   src=STAGE/'qualification_browser.mjs'; out=pathlib.Path(d)/'adapter.mjs'
   binding=route.adapt_browser(src,out,17891); generated=out.read_text()
   self.assertEqual(binding['browser_uncompressed_limit_bytes'],128*1024**2)
   self.assertIn('written>128*1024**2',generated)
   self.assertEqual(generated.count('bounded_browser_originals_exceeded'),1)
   self.assertLessEqual(binding['browser_uncompressed_limit_bytes'],route.pins.moving_retention()['browser_uncompressed_limit_bytes'])
   self.assertGreaterEqual(route.pins.moving_retention()['browser_retained_allowance_bytes'],binding['browser_uncompressed_limit_bytes']+1024**2)
   self.assertEqual(route.ROUTE_RETAINED_CAP_BYTES,914*1024**2)
   with self.assertRaises(FileExistsError): route.adapt_browser(src,out,17891)
 def test_anchor_and_profile_refused(self):
  with tempfile.TemporaryDirectory() as d:
   p=pathlib.Path(d); src=p/'browser.mjs';src.write_text((STAGE/'qualification_browser.mjs').read_text().replace('written>64*1024**2','written>65*1024**2'))
   with self.assertRaisesRegex(ValueError,'browser cap anchor'):route.adapt_browser(src,p/'out',17891)
   original=route.pins.moving_retention
   try:
    route.pins.moving_retention=lambda:dict(browser_uncompressed_limit_bytes=127*1024**2,browser_retained_allowance_bytes=257*1024**2)
    with self.assertRaisesRegex(ValueError,'within retained profile'):route.adapt_browser(STAGE/'qualification_browser.mjs',p/'other',17891)
   finally:route.pins.moving_retention=original
 def test_writer_exact_boundary_and_overflow(self):
  with tempfile.TemporaryDirectory() as d:
   p=pathlib.Path(d);out=p/'data.gz';source=(STAGE/'qualification_browser.mjs').read_text()
   writer=source[source.index('let written=0;const write='):source.index('const browser=await chromium.launch')].replace('written>64*1024**2','written>2048')
   script="""import fs from 'node:fs';import zlib from 'node:zlib';const stream=fs.createWriteStream(process.argv[2],{flags:'wx'}),zip=zlib.createGzip({level:1});zip.pipe(stream);"""+writer+"""
write({x:'a'.repeat(2039)});if(written!==2048)throw Error('boundary');let overflow=false;try{write({x:''});}catch(e){if(String(e).includes('bounded_browser_originals_exceeded'))overflow=true;}if(!overflow)throw Error('overflow not rejected');zip.end();await new Promise((resolve,reject)=>{stream.on('finish',resolve);stream.on('error',reject);zip.on('error',reject);});"""
   (p/'writer.mjs').write_text(script);run=subprocess.run(['node',str(p/'writer.mjs'),str(out)],capture_output=True,text=True,timeout=10);self.assertEqual(run.returncode,0,run.stderr)
   with gzip.open(out,'rb') as f: data=f.read()
   self.assertEqual(len(data),2048);self.assertEqual(len(json.loads(data)['x']),2039)
 def test_real_writer_overflow_retains_prior_rows_and_fails(self):
  # Same writer/catch/finally, smaller cap to exercise the boundary without a live service.
  with tempfile.TemporaryDirectory() as d:
   p=pathlib.Path(d);adapter=p/'adapter.mjs';route.adapt_browser(STAGE/'qualification_browser.mjs',adapter,17891)
   source=adapter.read_text().replace('written>128*1024**2','written>2048');adapter.write_text(source)
   (p/'course.json').write_text(json.dumps(dict(schema='minimal-qualification-course-v1',duration_s=32,source_hz=60,samples=[{}]*1921)))
   (p/'fake.mjs').write_text('''let n=0;const page={on(){},async addInitScript(){},async goto(){},async waitForFunction(){},async evaluate(fn){if(fn.toString().includes('const a=teleopCamera,p=qualification,cp=')){n++;return JSON.stringify({kind:'browser_snapshot',original_ns:'1',phase:'disabled',state:{enabled:false,stopped:false},clocks:{exchanges:[],dropped:0},http:{rows:[]},errors:[],probe_errors:[],padding:n===1?'ok':'x'.repeat(4096)});}return null;}};export const chromium={async launch(){return {async newPage(){return page;},async close(){}};}};''')
   env=dict(os.environ,TELEOP_PLAYWRIGHT_MODULE=str(p/'fake.mjs')); out=p/'out'
   run=subprocess.run(['node',str(adapter),str(out),str(p/'course.json')],env=env,text=True,capture_output=True,timeout=10)
   self.assertEqual(run.returncode,1,(run.stdout,run.stderr))
   result=json.loads((out/'browser-result.json').read_text());self.assertEqual(result['verdict'],'Fail');self.assertIn('bounded_browser_originals_exceeded',result['error']);self.assertGreater(result['uncompressed_original_bytes'],2048)
   with gzip.open(out/'browser-originals.jsonl.gz','rt') as f:rows=[json.loads(line) for line in f]
   self.assertEqual(len(rows),1);self.assertEqual(rows[0]['padding'],'ok')

if __name__=='__main__': unittest.main(verbosity=2)

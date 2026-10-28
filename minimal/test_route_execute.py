"""Independent bounded offline byte/corruption and full-original cold controls."""
from pathlib import Path
import argparse, gzip, hashlib, json, os, pickle, struct, sys, tempfile, unittest, zlib
from unittest.mock import patch
import route_qualification as r
import cold_endurance as c
import route_endurance as pins
HERE=Path(__file__).resolve().parent
CANDIDATE=Path(os.environ.get('TELEOP_MINIMAL_TEST_CANDIDATE',str(HERE.parent/'candidate' if (HERE.parent/'candidate').is_dir() else HERE.parent/'neck-follow/candidate')))
sys.path.insert(0,str(CANDIDATE/'src'))
import numpy as np
from teleop_v2.body_physics_record import dtype_for,SCHEMA

class ExecuteTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup);self.root=Path(self.temp.name)
    def save(self,p,v):p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(v))
    def test_adapter_preserves_all_course_and_original_source_semantics(self):
        src=Path(r.__file__).parent/'qualification_browser.mjs';dst=self.root/'adapter.mjs';r.adapt_browser(src,dst,17891)
        text=dst.read_text().replace("proxy:{server:'socks5://127.0.0.1:17891',bypass:'<-loopback>'},",'').replace("'--proxy-bypass-list=<-loopback>',",'').replace('written>128*1024**2','written>64*1024**2')
        self.assertEqual(text,src.read_text())
        self.assertIn("url='http://127.0.0.1:17890/'",text)
    def test_adapter_rejects_unknown_source(self):
        src=self.root/'wrong.mjs';src.write_text('no launch')
        with self.assertRaisesRegex(ValueError,'anchor'):r.adapt_browser(src,self.root/'out',17891)
    def test_relative_reviewed_helpers_preserve_exact_original_bytes(self):
        expected={'bounded_link_proxy_v1.py':'adc8f8ef4fe07d0dc35ad6aedcb8051836b6e77aff9fd14e0e76009c6ccaf170',
                  'latency_runner_v1.py':'dc9aa807f4eb30780a351ed0fe641a71ff5a6c8035a430fa7448bea62456d682'}
        self.assertEqual(r.REVIEWED,(Path(r.__file__).resolve().parent/'route_helpers'))
        for name,sha in expected.items():self.assertEqual(pins.digest(r.REVIEWED/name),sha)
    def test_repeat_mode_passes_defaults_and_explicit_proxy_overrides(self):
        for label,proxy,auditor in [('default',None,None),('custom','/private/custom-proxy','/private/custom-auditor')]:
            output=self.root/label
            args=argparse.Namespace(kind='repeat',count=1,seconds=10,output=str(output),minimal=str(self.root),
                candidate=str(CANDIDATE),python=sys.executable,node='node',owner_cpu=None,retained_bytes=1,
                proxy=proxy,proxy_auditor=auditor)
            with patch.object(r,'runtime_identity',return_value={}),patch.object(r,'route_run',return_value={'scoped_pass':True}) as run:
                self.assertTrue(c.run(args)['scoped_pass'])
                selected=run.call_args.args[0]
            self.assertEqual(selected.proxy,proxy or str(r.REVIEWED/'bounded_link_proxy_v1.py'))
            self.assertEqual(selected.proxy_auditor,auditor or str(r.REVIEWED/'latency_runner_v1.py'))
    def test_source_drift_fails(self):
        p=self.root/'source';p.write_text('a');b={str(p):pins.digest(p)};p.write_text('b')
        with self.assertRaisesRegex(ValueError,'drift'):r.unchanged(b)
    def test_forged_owner_does_not_signal(self):
        runtime=self.root/'runtime';runtime.mkdir();self.save(runtime/'service-command.json',dict(scope_id='bad',unit='foreign.service',command=[]))
        with self.assertRaisesRegex(ValueError,'owned service'):r.stop_owner(runtime,self.root)
    def proxy_fixture(self):
        paths,binding=r.compress_proxy(r.REVIEWED/'bounded_link_proxy_v1.py',r.REVIEWED/'latency_runner_v1.py',self.root)
        for p in paths:compile(p.read_text(),str(p),'exec')
        proxy=r.module(paths[0],'fixture_compressed_proxy');auditor=r.module(paths[1],'fixture_compressed_auditor');config=proxy.profile(80)
        rows=[];wire=b'';streams={}
        for direction,data in (('operator_to_robot',b'GET /session HTTP/1.1\r\nHost: localhost\r\n\r\n'),('robot_to_operator',b'HTTP/1.1 200 OK\r\n\r\noriginal bytes')):
            sha=hashlib.sha256(data).hexdigest();received=100000000+len(rows)*100000000;due=received+40000000
            common=dict(connection=1,direction=direction,stream_offset=0,bytes=len(data),sha256=sha,received_ns=received,scheduled_ns=due)
            rows.append(dict(common,kind='receive',archive_offset=len(wire),pending_bytes=len(data),global_pending_bytes=len(data)))
            rows.append(dict(common,kind='write_begin',write_started_ns=due))
            rows.append(dict(common,kind='write_complete',write_started_ns=due,write_completed_ns=due+1,pending_bytes=0,transport_buffer_bytes=0))
            wire+=data;streams[direction]=dict(received_bytes=len(data),write_completed_bytes=len(data),received_sha256=sha,write_completed_sha256=sha,not_confirmed_write_bytes=0,max_pending_bytes=len(data),max_pending_chunks=1,max_reserved_bytes=len(data),max_reserved_chunks=1)
        for i,row in enumerate(rows):row.update(index=i,observed_ns=i+1)
        out=self.root/'proxy';out.mkdir();events=''.join(json.dumps(row)+'\n' for row in rows).encode();(out/'events.jsonl').write_bytes(events);(out/'wire.bin.gz').write_bytes(gzip.compress(wire))
        report=dict(configuration=config,cleanup_complete=True,failure=None,evidence_error=None,remaining_tasks=0,remaining_pending_bytes=0,evidence_writer_closed=True,socket_close_timeouts=0,remaining_reserved_bytes=0,remaining_credit_tokens=0,remaining_credit_waiters=0,max_global_reserved_bytes=100,max_global_pending_bytes=100,evidence_records=len(rows),archived_bytes=len(wire),connections=[dict(connection=1,streams=streams)])
        report['events.jsonl_sha256']=hashlib.sha256(events).hexdigest();report['wire.bin.gz_sha256']=hashlib.sha256(wire).hexdigest();self.save(out/'RESULT.json',report)
        return auditor,out,config
    def test_compressed_proxy_independent_bidirectional_original_byte_audit(self):
        auditor,out,config=self.proxy_fixture();report=auditor.audit_proxy(out,config)
        self.assertEqual(report['delivery_unknown_bytes'],0);self.assertEqual(report['minimum_read_to_write_ns'],40000000)
    def test_compressed_original_corruption_fails(self):
        auditor,out,config=self.proxy_fixture();(out/'wire.bin.gz').write_bytes(gzip.compress(b'tampered wire'))
        with self.assertRaisesRegex(ValueError,'hash'):auditor.audit_proxy(out,config)
    def cold_fixture(self,mutate=None):
        runtime=self.root/'runtime';(runtime/'originals').mkdir(parents=True);minimal=self.root/'minimal';minimal.mkdir();park=[0.]*20;self.save(minimal/'configuration.json',dict(park_position=park))
        records=[(0,pickle.dumps(dict(stream=1,metadata=dict(encoding=SCHEMA))))];dtype=dtype_for(30,29,23)
        for i in range(101):
            row=np.zeros(1,dtype=dtype);x=row[0];x['times']=[1000000000+i*100000000,i*2000000,i+1,i//20];x['simulation_time_s']=i*.002;x['session']=b'fresh-session';x['authority'][:,2:6]=-1;x['authority'][:,6]=-1
            if mutate:mutate(x,i)
            records.append((1,row.tobytes()))
        with (runtime/'originals/000.tv2r').open('wb') as f:
            for sequence,(stream,raw) in enumerate(records,1):
                compressed=zlib.compress(raw);f.write(struct.pack('<4sQIIII',b'TV2R',sequence,stream,len(raw),len(compressed),zlib.crc32(raw)));f.write(compressed)
        count=len(records);producer=dict(dropped=0,drained=True,offered=count,published=count,consumed=count,written=count);self.save(runtime/'originals/producer-result.json',producer);self.save(runtime/'originals/writer-result.json',dict(error=None,records=count,last_sequence=count))
        self.save(runtime/'preview-result.json',dict(route=dict(counts=dict(rendered=10,decoded=9)),faults=[],rest_at_close=True,evidence_incomplete=False,cleanup_errors=[],minimal_records=dict(complete=True),recorder=producer,workers=dict(left=dict(exit_code=0,forced=False),right=dict(exit_code=0,forced=False))))
        self.save(runtime/'ready.json',dict(original_ns=500000000,starts_disabled=True));self.save(runtime/'owner-start.json',dict(at_ns=1));self.save(runtime/'launch-result.json',dict(invoker_exit_code=0,private_directory_absent=True));self.save(runtime/'manager-cleanup.json',dict(shared_cleanup_complete=True,errors=[],exit_status='0'))
        return runtime,minimal
    def test_complete_original_cold_readback(self):
        runtime,minimal=self.cold_fixture();report=c.read_cold(runtime,CANDIDATE,minimal)
        self.assertTrue(report['passed'],report);self.assertEqual(report['physics_steps'],101)
    def test_hidden_enable_in_middle_of_originals_fails(self):
        runtime,minimal=self.cold_fixture(lambda x,i:x['flags'].__setitem__(2,1) if i==50 else None)
        report=c.read_cold(runtime,CANDIDATE,minimal);self.assertFalse(report['checks']['starts_disabled'])
    def test_hidden_force_in_middle_of_originals_fails(self):
        runtime,minimal=self.cold_fixture(lambda x,i:x['actuator_force'].__setitem__(0,1) if i==50 else None)
        report=c.read_cold(runtime,CANDIDATE,minimal);self.assertFalse(report['checks']['passive_no_force_or_pursuit'])
    def test_passive_measured_derivatives_are_observations_without_command_authority(self):
        def measured(x,i):
            x['body_measured'][1,0]=.001;x['body_reference'][1,0]=.001;x['qvel'][6]=.001
        runtime,minimal=self.cold_fixture(measured)
        self.assertTrue(c.read_cold(runtime,CANDIDATE,minimal)['passed'])
    def test_unbound_passive_reference_cannot_hide_a_command(self):
        runtime,minimal=self.cold_fixture(lambda x,i:x['body_reference'][1].__setitem__(0,.001) if i==50 else None)
        report=c.read_cold(runtime,CANDIDATE,minimal)
        self.assertFalse(report['checks']['passive_no_force_or_pursuit'])
    def test_truncated_original_block_fails(self):
        runtime,minimal=self.cold_fixture();p=runtime/'originals/000.tv2r';p.write_bytes(p.read_bytes()[:-1])
        with self.assertRaisesRegex(ValueError,'truncated'):c.read_cold(runtime,CANDIDATE,minimal)
if __name__=='__main__':unittest.main()

"""Focused finite lifetime/optional-recording tests; no owner, GPU or sockets."""
import gzip, importlib.util, json, sys, tempfile, types, unittest, os
from pathlib import Path
from unittest.mock import patch
HERE=Path(__file__).resolve().parent;CANDIDATE=Path(os.environ.get("TELEOP_MINIMAL_TEST_CANDIDATE",str(HERE.parent/"neck-follow/candidate")))
sys.path[:0]=[str(HERE),str(CANDIDATE/"src"),str(CANDIDATE/"tools")]
import attended,preview,quest_collect,pacing
import records  # preview snapshots final owner state during the mocked sys.modules patch

class AttendedTests(unittest.TestCase):
    def test_finite_parent_bound_and_disabled_owner_arguments(self):
        a=types.SimpleNamespace(seconds=1800,output=Path("/tmp/attended"))
        unit="teleop-v2-operator-parent-"+"a"*32+".service"
        command=attended.parent_command(a,CANDIDATE,HERE/"preview.py",unit)
        self.assertIn("--property=RuntimeMaxSec=1845s",command)
        self.assertIn("--property=KillMode=control-group",command)
        self.assertEqual(command[command.index("--parent-unit")+1],unit)
        self.assertNotIn("--owner",command)
        owner=attended.owner_arguments(a,CANDIDATE,HERE/"preview.py")
        self.assertIn("--owner",owner);self.assertIn("--attended",owner)
        self.assertNotIn("enable",str(owner).lower())
    def test_limit_rejected_before_launch(self):
        for seconds in (0,9,1801):
            with self.assertRaises(ValueError):attended.launch(types.SimpleNamespace(seconds=seconds),CANDIDATE,HERE/"preview.py")
    def test_qualification_binding_reaches_both_owned_processes(self):
        a=types.SimpleNamespace(seconds=110,output=Path('/tmp/qualification'),record_qualification=True,course=Path('/tmp/course.json'),owner_cpu=2)
        for command in (attended.owner_arguments(a,CANDIDATE,HERE/'preview.py'),attended.parent_command(a,CANDIDATE,HERE/'preview.py','parent')):
            self.assertIn('--record-qualification',command)
            self.assertEqual(command[command.index('--course')+1],'/tmp/course.json')
            self.assertEqual(command[command.index('--owner-cpu')+1],'2')
    def test_new_nested_output_checks_disk_before_service_launch(self):
        with tempfile.TemporaryDirectory() as t:
            a=types.SimpleNamespace(seconds=10,output=Path(t)/"new"/"session",parent_unit=None)
            def disk(parent):
                self.assertTrue(parent.is_dir())
                self.assertFalse(a.output.exists())
                return types.SimpleNamespace(free=2**40)
            with patch.object(attended.shutil,"disk_usage",side_effect=disk),patch.object(attended.subprocess,"run",return_value=types.SimpleNamespace(returncode=0)) as run:
                self.assertEqual(attended.launch(a,CANDIDATE,HERE/"preview.py"),0)
                self.assertEqual(run.call_count,1)
    def test_parent_lifetime_existing_policy(self):
        from teleop_v2 import lifetime
        with tempfile.TemporaryDirectory() as t,patch.object(lifetime,"_cgroup",return_value="/user/teleop-v2-operator-parent-"+"a"*32+".service"):
            command=lifetime.operator_service_command(["/usr/bin/true"],Path(t),parent_unit="teleop-v2-operator-parent-"+"a"*32+".service")
            self.assertIn("--property=RuntimeMaxSec=infinity",command)
            self.assertTrue(any(x.startswith("--property=BindsTo=teleop-v2-operator-parent-")for x in command))
    def test_compressed_originals_and_global_quota(self):
        with tempfile.TemporaryDirectory() as t:
            cap=quest_collect.Capture(Path(t)/"capture",quota=1000,reserve=0)
            original={"original_ns":"123456789","source_ns":"42","pose":[1,2,3]}
            self.assertTrue(cap.offer(original));self.assertTrue(cap.offer(original))
            cap.quota=cap.bytes
            self.assertFalse(cap.offer(original));self.assertFalse(cap.offer(original))
            receipt=cap.close("optional_recording_stopped")
            with gzip.open(Path(t)/"capture/browser.jsonl.gz","rt")as source:rows=[json.loads(x)for x in source]
            self.assertEqual(rows,[original,original]);self.assertFalse(receipt["complete"])
            self.assertEqual(receipt["dropped"],2);self.assertLessEqual(receipt["bytes"],1000)
    def test_disk_reserve_stops_capture_only(self):
        with tempfile.TemporaryDirectory() as t:
            cap=quest_collect.Capture(Path(t)/"capture",reserve=2**64)
            self.assertFalse(cap.offer({"original_ns":"9"}))
            self.assertEqual(cap.close("optional_recording_stopped")["records"],0)
    def test_deadline_and_signal_use_stop_without_fault(self):
        for send_signal,diagnostic_failure in ((False,False),(True,False),(False,True)):
            with self.subTest(signal=send_signal),tempfile.TemporaryDirectory() as t:
                output=Path(t)/"out";output.mkdir();calls=[];signals={};clock=[0.0]
                ready=types.SimpleNamespace(wait=lambda _:True)
                supervisor=types.SimpleNamespace(owner="operator",session_epoch="epoch",source_clock_epoch="clock",operator_enabled=False,connected=True,
                    channels={s:types.SimpleNamespace(reason="held")for s in ("left","right")})
                supervisor.connect=lambda *a,**k:True
                supervisor.stop=lambda *a:calls.append(("stop",a))or True
                class Runtime:
                    def __init__(self,*a,**k):
                        self.supervisor=supervisor;self.model=types.SimpleNamespace(identity="model");self.profile=types.SimpleNamespace(raw=json.loads((CANDIDATE/"profiles/normal-teleop-owner40-work50-ceiling65-head-coverage-v1-prospective.json").read_text()))
                        self.configuration=types.SimpleNamespace(identity="cfg");self.operations=types.SimpleNamespace(phase="disabled",reason="startup_disabled")
                        self.faults=[];self.stats={};self.period_ns=40_000_000;self.status_label="Holding"
                        self.collision_hold=None;self.collision_coverage=None;self.collision_sample=None
                        self.last_observation=types.SimpleNamespace(revision=0,sample_ns=0);self.events=[]
                    def step(self,**k):
                        clock[0]+=.04
                        if send_signal and clock[0]>.1:signals[preview.signal.SIGTERM](preview.signal.SIGTERM,None)
                        return {"simulation_s":clock[0],"owner_started_ns":int((clock[0]-.04)*1e9),"owner_completed_ns":int(clock[0]*1e9)}
                    def at_rest(self,*a):return True
                    def close(self):return {"closed":True}
                    def external_fault(self,*a,**k):raise AssertionError("routine_close_must_not_fault")
                process=types.SimpleNamespace(exitcode=None)
                class Route:
                    def __init__(self,*a,**k):
                        self.transport=types.SimpleNamespace(ready=ready,claim_decoded_rgb_receiver=lambda:None,claim_operator_endpoint=lambda:None)
                        self.render=types.SimpleNamespace(profile=types.SimpleNamespace(identity="profile"));self.camera_mount="mount"
                    def poll(self,*a,**k):return [],[]
                    def close(self):return {"closed":True}
                class Rows(list):
                    def receipt(self):return {"drops":0}
                class Recorder:
                    def __init__(self,*a,**k):pass
                    def stream(self,*a,**k):return 1
                    def offer(self,*a,**k):return True
                    def healthy(self,*a):return False
                    def close(self):return {"drained":False}
                class Actions:
                    def __init__(self,*a):self.bootstrap={};self.rows=Rows()
                    def pump(self,*a):pass
                    def feedback(self):pass
                class View:
                    def __init__(self,*a,**k):self.ready=ready;self.process=process;self.encoder=types.SimpleNamespace(process=process)
                    def close(self):return {"closed":True}
                class DataSession:
                    def __init__(self,runtime,route,actions,view,*args,**kwargs):
                        self.route,self.actions,self.view=route,actions,view
                    def poll(self,now):
                        packets,_=self.route.poll(now);self.actions.pump(packets)
                    def poll_preview_health(self,now):self.poll(now)
                    def feedback(self):self.actions.feedback()
                    def close(self):return {"view":self.view.close(),"route":self.route.close()}
                def selected_configuration(candidate,*,latency_profile_name="local-v1"):
                    self.assertEqual(latency_profile_name,"local-v1")
                    return types.SimpleNamespace(load=lambda:(types.SimpleNamespace(raw={}),))
                modules={"teleop_v2.stream_recording":types.SimpleNamespace(StreamingRecorder=Recorder),"runtime":types.SimpleNamespace(MinimalRuntime=Runtime,configuration=selected_configuration),
                    "native_route":types.SimpleNamespace(NativeRoute=Route),"browser_actions":types.SimpleNamespace(BrowserActions=Actions),
                    "operator_view":types.SimpleNamespace(OperatorView=View,browser_assets=lambda *a,**k:None),
                    "session_data":types.SimpleNamespace(SessionData=DataSession)}
                fake_time=types.SimpleNamespace(monotonic=lambda:clock[0],monotonic_ns=lambda:int(clock[0]*1e9),sleep=lambda s:None,thread_time_ns=lambda:int(clock[0]*1e9))
                from teleop_v2 import lifetime,journal_retention
                import owner_heap
                with patch.object(journal_retention,"configure",return_value=types.SimpleNamespace(healthy=lambda:False)),patch.object(journal_retention,"finish",return_value={"error":"optional_limit"}),patch.object(owner_heap,"configure_history_recorder"),patch.dict(sys.modules,modules),patch.object(lifetime,"ensure_owned_scope",return_value=object()),patch.object(preview,"time",fake_time),patch.object(pacing,"time",fake_time),patch.object(preview.signal,"signal",side_effect=lambda n,f:signals.update({n:f})),patch.object(sys,"argv",["preview.py","--owner","--candidate",str(CANDIDATE),"--output",str(output),"--seconds","10"]+(["--attended"]if diagnostic_failure else[])):
                    status=preview.main()
                    self.assertEqual(status,0,(output/"preview-result.json").read_text())
                result=json.loads((output/"preview-result.json").read_text())
                self.assertTrue(result["starts_disabled"]);self.assertEqual(result["faults"],[]);self.assertTrue(result["rest_at_close"])
                self.assertEqual(result["shutdown_fence"],"supervisor_stop");self.assertEqual(len(calls),1)
                if diagnostic_failure:
                    self.assertTrue(result["evidence_incomplete"]);self.assertGreaterEqual(result["cycles"],249)
                    self.assertEqual(result["termination_reason"],"session_deadline")
                self.assertEqual(result["termination_reason"],"signal_15"if send_signal else"session_deadline")

if __name__=="__main__":unittest.main()

"""Bounded qualification-only pixel retention; never motion authority."""
from dataclasses import dataclass,asdict
from functools import lru_cache
from pathlib import Path
from queue import Queue,Empty,Full
import hashlib,json,threading,time
import numpy as np

SCENE="diagnostic-raster-chart-v1"
FRAME_IDS=(120,130,140)
MAXIMUM_ELAPSED_NS=15_000_000_000
CRITERIA={
 "schema":"local-image-detail-criteria-v1","scope":"dedicated-motor-off-diagnostic-raster",
 "width":1280,"height":400,"color":"srgb-rgb8-opaque-rgba-no-resize",
 "frame_ids":list(FRAME_IDS),"maximum_elapsed_ns":MAXIMUM_ELAPSED_NS,
 "regions":{"full_eye":[0,0,640,400],"detail_target":[32,48,256,256],"off_axis_target":[352,48,256,256]},
 "minimum_source_gradient_rms":20/255,
 "comparisons":{"source_native":{"minimum_psnr_db":30,"maximum_gradient_nrmse":.30},
                "additional_avc":{"minimum_psnr_db":35,"maximum_gradient_nrmse":.20},
                "source_browser":{"minimum_psnr_db":28,"maximum_gradient_nrmse":.35}}}
def canonical(value):return json.dumps(value,sort_keys=True,separators=(",",":"),allow_nan=False).encode()
def digest(data):return hashlib.sha256(data).hexdigest()
CRITERIA_SHA256=digest(canonical(CRITERIA))
def require(ok,reason):
 if not ok:raise ValueError(reason)

@lru_cache(maxsize=1)
def chart_rgb():
 image=np.full((400,1280,3),32,np.uint8)
 for eye,x in enumerate((0,640)):
  image[:,x:x+640,:]=48+eye*16
  for start,size in ((32,4),(352,8)):
   yy,xx=np.indices((256,256));board=((xx//size+yy//size+eye)%2)*160+48
   image[48:304,x+start:x+start+256,:]=board[:,:,None]
  image[8:24,x+16:x+128]=[220,40,40]if eye==0 else[40,80,220]
  for bit in range(8):
   image[328:360,x+32+bit*32:x+48+bit*32]=[230]*3 if((0x53 if eye==0 else 0xAC)>>bit)&1 else[12]*3
  image[376:392,x+16:x+624]=np.arange(608,dtype=np.uint16)[None,:,None]*255//607
 return image.tobytes()
def rgba(rgb):
 a=np.frombuffer(rgb,np.uint8).reshape(400,1280,3);out=np.empty((400,1280,4),np.uint8);out[:,:,:3]=a;out[:,:,3]=255
 return out.tobytes()
CHART_SHA256=digest(chart_rgb())
SCENE_ID=SCENE+":"+CHART_SHA256

def selected_plan(raw):
 if "operator_image_detail"not in raw:return None
 plan=raw["operator_image_detail"]
 expected=dict(schema="motor-off-chart-capture-v1",chart_sha256=CHART_SHA256,
  criteria_sha256=CRITERIA_SHA256,frame_ids=list(FRAME_IDS),maximum_elapsed_ns=MAXIMUM_ELAPSED_NS)
 require(type(plan)is dict and type(plan.get("maximum_elapsed_ns"))is int and type(plan.get("frame_ids"))is list and all(type(v)is int for v in plan["frame_ids"])and plan==expected,"exact_declared_image_detail_plan")
 require(raw.get("operator_media_quality")=="detail_640_v1"and raw.get("operator_media_codec")=="annexb_intra_h264_16m_v1","image_detail_route")
 return json.loads(canonical(plan))

@dataclass(frozen=True)
class MotorOffWitness:
 original_ns:int
 physics_revision:int
 operator_enabled:bool
 support_enabled:bool
 phase:str
 actuator_force:tuple
 def __post_init__(self):
  require(type(self.original_ns)is int and self.original_ns>=0 and type(self.physics_revision)is int and self.physics_revision>=0,"original_motor_off_time")
  require(self.operator_enabled is False and self.support_enabled is False and self.phase in("disabled","parked_disabled"),"image_detail_motor_off_only")
  require(type(self.actuator_force)is tuple and len(self.actuator_force)==23 and all(type(v)in(int,float)and v==0 for v in self.actuator_force),"image_detail_zero_force")
def witness(runtime,observation):
 require(not runtime.supervisor.operator_enabled and not runtime.plant.support_enabled,"image_detail_enable_fence")
 return MotorOffWitness(observation.sample_ns,observation.revision,False,False,runtime.operations.phase,tuple(observation.actuator_force.tolist()))

class PixelWriter:
 """One bounded nonblocking diagnostic producer, one disk thread, at most3 frames."""
 def __init__(self,directory,plan,stages):
  require(plan==dict(schema="motor-off-chart-capture-v1",chart_sha256=CHART_SHA256,criteria_sha256=CRITERIA_SHA256,frame_ids=list(FRAME_IDS),maximum_elapsed_ns=MAXIMUM_ELAPSED_NS)and tuple(stages)in(("renderer","native"),("operator",)),"image_capture_stages")
  self.directory=Path(directory);self.plan=plan;self.stages=tuple(stages)
  self.queue=Queue(len(FRAME_IDS)*len(stages));self.stop=threading.Event()
  self.seen=set();self.first_ns=None;self.records=[];self.failures=[];self.overflow=0
  self.thread=threading.Thread(target=self._run,daemon=True,name="bounded-image-pixel-writer");self.thread.start()
 def fail(self,reason):
  if len(self.failures)<16:self.failures.append(reason)
 def offer(self,stage,value,extra=None):
  if self.stop.is_set():self.fail("retired_capture");return False
  ref=(value.frame.capture if stage=="operator"else value.capture).reference
  now=time.monotonic_ns()
  if self.first_ns is None:self.first_ns=now
  if ref.frame_id not in FRAME_IDS:return False
  token=stage,ref.frame_id
  if stage not in self.stages or token in self.seen:
   self.fail("duplicate_or_wrong_stage");return False
  self.seen.add(token)
  if now-self.first_ns>MAXIMUM_ELAPSED_NS:self.fail("capture_deadline");return False
  try:self.queue.put_nowait((stage,value,extra or{},now));return True
  except Full:self.overflow+=1;return False
 def _run(self):
  try:
   self.directory.mkdir(parents=True,exist_ok=False)
   from .decoded_rgb import capture_wire
   while not self.stop.is_set()or not self.queue.empty():
    try:stage,value,extra,now=self.queue.get(timeout=.05)
    except Empty:continue
    frame=value.frame if stage=="operator"else value
    rgb=stage=="renderer";pixels=rgba(frame.pixels)if rgb else frame.pixels
    require(type(pixels)is bytes and len(pixels)==1280*400*4,"exact_capture_rgba")
    metadata=dict(schema="stereo-rgb-v1",capture=capture_wire(frame.capture),raster=dict(width=frame.width,height=frame.height))
    name=stage+"-"+str(frame.capture.reference.frame_id)+".rgba"
    with(self.directory/name).open("xb")as f:f.write(pixels)
    record=dict(stage=stage,metadata=metadata,file=name,bytes=len(pixels),rgba_sha256=digest(pixels),observed_ns=now,extra=extra)
    if rgb:
     require(type(frame.diagnostic_motor_off)is MotorOffWitness and frame.diagnostic_motor_off.original_ns==frame.capture.source.original,"renderer_motor_off_witness")
     record.update(original_rgb_sha256=digest(frame.pixels),motor_off=asdict(frame.diagnostic_motor_off),render_started_ns=frame.render_started_ns,render_finished_ns=frame.render_finished_ns)
    else:record["decode_ns"]=frame.decode_ns
    if stage=="operator":
     name="operator-"+str(frame.capture.reference.frame_id)+".avc1"
     with(self.directory/name).open("xb")as f:f.write(value.packet_bytes)
     record.update(packet_file=name,packet_sha256=digest(value.packet_bytes),encoding_ns=value.encoding_ns)
    self.records.append(record)
  except BaseException as error:self.fail(type(error).__name__+":"+str(error))
 def close(self):
  self.stop.set();self.thread.join(.5)
  state=dict(schema="local-image-pixels-v1",plan=self.plan,stages=list(self.stages),first_ns=self.first_ns,
   records=self.records,failures=self.failures,overflow=self.overflow,source_sha256=digest(Path(__file__).read_bytes()),writer_closed=not self.thread.is_alive(),
   complete=not self.thread.is_alive()and not self.failures and not self.overflow and len(self.records)==len(FRAME_IDS)*len(self.stages))
  if not self.thread.is_alive()and self.directory.exists():
   with(self.directory/"pixels.json").open("x")as f:json.dump(state,f,indent=2);f.write("\n")
  return state

"""Generate deterministic synthetic wire fixtures; do not overwrite existing data.

Usage: candidate Python make-control-wire-fixtures.py CANDIDATE_ROOT OUTPUT_PATH
"""
from pathlib import Path
from dataclasses import replace
import base64,json,sys
ROOT=Path(sys.argv[1]).resolve()
sys.path.insert(0,str(ROOT/'src'))
from teleop_v2.actions import WireAction,WireAck,WirePresentation,SelectionWitness,encode_action,encode_ack
from teleop_v2.domain import GenerationStamp,FrameReference
from teleop_v2.mapping import Pose
from teleop_v2.transport import WireIntent,encode_intent
N=2**60+12345;stamp=GenerationStamp('session',0,2,'config','model',3,4)
ref=FrameReference('capture',17,'profile');shown=WirePresentation(ref,N-10_000_000,N+150_000_000)
rows=[]
for kind in ['release','grip','b','stop','tracking','focus','neutral','presentation','calibrate','begin_grab']:
 side='left' if kind in ['release','grip','tracking','begin_grab'] else 'global'
 action=WireAction(kind,'id-'+kind,'robot','operator',side,replace(stamp,grab_generation=1 if side=='left' else 0),7,N,'browser')
 if kind in ['release','grip','b','tracking','focus','neutral']:
  action=replace(action,pressed=kind!='release',edge_generation=3,edge_source_ns=N-20_000_000)
 if kind in ['presentation','begin_grab']:action=replace(action,presented_frame=shown)
 if kind=='begin_grab':action=replace(action,selection=SelectionWitness(3,N-20_000_000,(.2,-.1,.3),(0.,0.,1.)))
 rows.append({'name':kind,'type':'action','bytes_b64':base64.b64encode(encode_action(action)).decode(),'source_ns':str(N)})
ack=WireAck('begin_grab','id-begin_grab',7,'robot','operator','left',True,'grab_acknowledged',N+30_000_000,
 replace(stamp,grab_generation=2),(2,1),Pose((.5,-.25,.4),(0.,0.,0.,1.)),42,ref)
for row in [ack,replace(ack,action_type='b',channel='global',stamp=stamp,anchor=None,observation_sequence=None,reference=None,reason='reset_acknowledged',reset_serial=8),
 replace(ack,accepted=False,reason='selection_not_qualified',anchor=None,observation_sequence=None,reference=None)]:
 rows.append({'name':row.reason,'type':'ack','bytes_b64':base64.b64encode(encode_ack(row)).decode(),'ack_ns':str(row.ack_time_ns)})
intent=WireIntent('robot','session','operator','right',1,2,9,N,'browser','config','model',3,4,(.2,-.3,.4),(0.,0.,0.,1.),'capture',17,'profile',N-10_000_000,N+150_000_000)
rows.append({'name':'intent','type':'intent','bytes_b64':base64.b64encode(encode_intent(intent)).decode(),'source_ns':str(N)})
path=Path(sys.argv[2]).resolve()
with path.open('x') as f:json.dump(rows,f,indent=2);f.write('\n')
print('Native-generated protocol fixtures:',len(rows),'with exact original times above JS Number precision.')

// Finite explicit simulation-route budgets; never grants or renews authority.
const local=Object.freeze({name:'local-v1',input:200_000_000n,video:500_000_000n,status:250_000_000n,receiptMs:1000,priorityMs:150,clockMs:150,clockIdleMs:200});
const wan=Object.freeze({name:'wan-mujoco-v1',input:400_000_000n,video:1_000_000_000n,status:1_000_000_000n,receiptMs:1000,priorityMs:1000,clockMs:1000,clockIdleMs:50});
const wan2=Object.freeze({...wan,name:'wan-mujoco-v2',input:500_000_000n});
export function latencyProfile(name){
  if(name===undefined||name==='local-v1')return local;
  if(name==='wan-mujoco-v1')return wan;
  if(name==='wan-mujoco-v2')return wan2;
  throw Error('Explicit known latency profile required');
}

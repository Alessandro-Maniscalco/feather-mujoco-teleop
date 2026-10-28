"""Read compressed private probe originals and bind pursuit to original source."""
from pathlib import Path
import argparse,gzip,json,math
from fault_probes import read_expiry_intervals

def validate_case(summary,commands,rows):
    if summary.get("schema")!="minimal-fault-probe-v1":raise ValueError("probe_schema_required")
    targets={"left":{},"right":{}};previous={}
    for command in commands:
        if command.get("kind")!="injected_accepted_target":continue
        intent=command["intent"];source=intent["source"];side=intent["channel"];stamp=intent["stamp"]
        if side not in targets:raise ValueError("unknown_target_axis")
        deadline=command["deadline_ns"]
        if deadline!=source["earliest_ns"]+200_000_000:raise ValueError("original_200ms_source_deadline")
        if source["latest_ns"]<source["earliest_ns"] or source["proof_expires_ns"]<=source["latest_ns"]:
            raise ValueError("original_source_clock_bounds")
        if stamp["config_hash"]!=summary["configuration"] or stamp["model_hash"]!=summary["model"]:
            raise ValueError("original_target_material_identity")
        target=command["target"]
        if len(target)!=7 or not all(math.isfinite(v) for v in target):raise ValueError("finite_original_target")
        old=previous.get(side)
        current=(intent["sequence"],source["earliest_ns"])
        if old is not None and not all(a>b for a,b in zip(current,old)):raise ValueError("ordered_original_targets")
        previous[side]=current;targets[side][deadline]=source
    pursuit=0
    for side in targets:
        if rows:read_expiry_intervals(rows,axis=side)
        for row in rows:
            grant=row["authority"][side]
            if grant["mode"]!="pursuit":continue
            pursuit+=1;source=targets[side].get(grant["deadline_ns"])
            if source is None:raise ValueError("pursuit_without_original_target")
            if source["latest_ns"]>row["before_ns"]:raise ValueError("future_original_target")
    return dict(original_targets=sum(len(v) for v in targets.values()),pursuit_intervals=pursuit,intervals=len(rows))

def read_case(path):
    path=Path(path);summary=json.loads((path/"summary.json").read_text())
    with gzip.open(path/"actions.jsonl.gz","rt") as f:commands=[json.loads(line) for line in f]
    with gzip.open(path/"intervals.jsonl.gz","rt") as f:rows=[json.loads(line) for line in f]
    return summary,commands,rows

def main():
    parser=argparse.ArgumentParser();parser.add_argument("directory",type=Path);args=parser.parse_args()
    reports={str(path.parent):validate_case(*read_case(path.parent)) for path in args.directory.glob("*/summary.json")}
    if not reports:raise ValueError("missing_original_cases")
    print(json.dumps(dict(schema="fault-original-source-readback-v1",cases=reports),indent=2))
if __name__=="__main__":main()

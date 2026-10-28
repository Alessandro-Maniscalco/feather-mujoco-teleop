from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from runtime_oracles import action_completion_oracle


def sent(identity,at,offered=True):
    return dict(kind='sent',action_id=identity,source_ns=at,offered=offered,action_type='focus',channel='global')


def ack(identity,accepted=True):
    return dict(kind='ack',action_id=identity,accepted=accepted,action_type='focus',channel='global')


def test_nominal_identity_completion_counts_server_rejection_but_not_post_window_actions():
    client={'history_truncated':0,'history':[sent('startup',9),sent('a',10),sent('b',20),sent('post',21),
        sent('unoffered',15,False),ack('a'),ack('b',False)]}
    checks,evidence=action_completion_oracle(client,10,20)
    assert all(checks.values())
    assert evidence['offered']==evidence['acknowledged']==2
    assert evidence['accepted']==evidence['rejected']==1


def test_one_final_ack_left_in_native_cleanup_does_not_count_as_client_completion():
    client={'history_truncated':0,'history':[sent('a',10),sent('last',20),ack('a')]}
    checks,evidence=action_completion_oracle(client,10,20)
    assert not any(checks.values()) and evidence['missing_ids']==['last']
    client['history'].append(ack('last'))
    assert all(action_completion_oracle(client,10,20)[0].values())


def test_truncated_empty_duplicate_or_mismatched_history_cannot_pass():
    good=[sent('a',10),ack('a')]
    for client in ({'history_truncated':1,'history':good}, {'history_truncated':0,'history':[]},
        {'history_truncated':0,'history':good+[sent('a',10)]},
        {'history_truncated':0,'history':[sent('a',10),{**ack('a'),'channel':'left'}]}):
        assert not any(action_completion_oracle(client,10,20)[0].values())

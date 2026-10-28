"""Explicit simulation scheduling target and separately admitted work ceiling."""
REVISION='78dd607b2a017f9e07ed1bbcde71a367b6800a30064d4632c7d2c3fe771282a7'
REVISION_40='2bd8cec9200481840590e27f5da53970a897d7fcf8cb1f913a2c2689890c4882'
BODY_REVISION_45_55='9ed20b9b2be71c5070da5bf1a72e686ff4632b03fd24c9e14ca98e3339e0c0dc'
BODY_REVISION_50_55='d408b3c4c57f1e6a2097f6be99fa7b25acf90dacd5e4eca64487c7883319b659'
BODY_CEILING55_REVISIONS=(BODY_REVISION_45_55,BODY_REVISION_50_55)
BODY_REVISION_50_65='4437f3e3ab8facde824a332ac59421f28ea52a1847be9d1f1be688d7acaaac8f'
BODY_REVISION_50_100='db08d094a1e091320cc37be278220fbd2192478c85d88f3b36dddd571c7e690c'
BODY_TIMING_REVISIONS=(*BODY_CEILING55_REVISIONS,BODY_REVISION_50_65,BODY_REVISION_50_100)
FIELDS={'owner_work_budget_s','owner_work_p99_s','owner_start_gap_s','owner_work_revision_sha256'}
MOTOR_OFF_POLICY='motor_off_passive_100ms_v1'


def motor_off_budget(raw):
    fields={'motor_off_timing_policy','motor_off_work_budget_s'}
    if not fields.intersection(raw):return None
    if (raw.get('motor_off_timing_policy')!=MOTOR_OFF_POLICY or
            type(raw.get('motor_off_work_budget_s'))is not float or raw['motor_off_work_budget_s']!=.1 or
            raw.get('executor_period_s')!=.04 or raw.get('owner_cpu_burst_ns')!=5_000_000):
        raise ValueError('explicit_motor_off_passive_timing_required')
    return 100_000_000


def timing_limits(raw):
    motor_off_budget(raw)
    period=round(raw['executor_period_s']*1e9)
    if not FIELDS.intersection(raw):
        return {'period_ns':period,'work_ns':period,'p99_ns':period,'start_gap_ns':2*period,'separate_ceiling':False}
    if raw.get('owner_work_revision_sha256')==BODY_REVISION_50_100:
        if (not FIELDS.issubset(raw) or raw.get('executor_period_s')!=.04 or raw.get('physics_period_s')!=.002
                or any(type(raw[key]) is not float or raw[key]!=value for key,value in
                    (('owner_work_budget_s',.1),('owner_work_p99_s',.05),('owner_start_gap_s',.1)))):
            raise ValueError('explicit_body_target50_ceiling100_revision_required')
        return {'period_ns':40_000_000,'work_ns':100_000_000,'p99_ns':50_000_000,'start_gap_ns':100_000_000,'separate_ceiling':True}
    if raw.get('owner_work_revision_sha256')==BODY_REVISION_50_65:
        if (not FIELDS.issubset(raw) or raw.get('executor_period_s')!=.04 or raw.get('physics_period_s')!=.002
                or any(type(raw[key]) is not float or raw[key]!=value for key,value in
                    (('owner_work_budget_s',.065),('owner_work_p99_s',.05),('owner_start_gap_s',.065)))):
            raise ValueError('explicit_body_target50_ceiling65_revision_required')
        return {'period_ns':40_000_000,'work_ns':65_000_000,'p99_ns':50_000_000,'start_gap_ns':65_000_000,'separate_ceiling':True}
    if raw.get('owner_work_revision_sha256')in BODY_CEILING55_REVISIONS:
        p99=.05 if raw['owner_work_revision_sha256']==BODY_REVISION_50_55 else .045
        if (not FIELDS.issubset(raw) or raw.get('executor_period_s')!=.04 or raw.get('physics_period_s')!=.002
                or any(type(raw[key]) is not float or raw[key]!=value for key,value in
                    (('owner_work_budget_s',.055),('owner_work_p99_s',p99),('owner_start_gap_s',.055)))):
            raise ValueError('explicit_body_target45_ceiling55_revision_required')
        return {'period_ns':40_000_000,'work_ns':55_000_000,'p99_ns':round(p99*1e9),'start_gap_ns':55_000_000,'separate_ceiling':True}
    target=raw['executor_period_s']
    revision=REVISION if target==.03 else REVISION_40 if target==.04 else None
    if (not FIELDS.issubset(raw) or revision is None or raw['physics_period_s']!=.002
            or raw['owner_work_revision_sha256']!=revision
            or any(type(raw[key]) is not float or raw[key]!=value for key,value in
                (('owner_work_budget_s',.05),('owner_work_p99_s',target),('owner_start_gap_s',.05)))):
        raise ValueError('explicit target30/40 ceiling50 simulation revision required')
    return {'period_ns':period,'work_ns':50_000_000,'p99_ns':period,'start_gap_ns':50_000_000,'separate_ceiling':True}


def body_owner_budgets(raw):
    """Keep old complete-body guards50ms, including profiles without fields."""
    if raw.get('owner_work_revision_sha256')in BODY_TIMING_REVISIONS:
        limits=timing_limits(raw)
        return limits['work_ns'],limits['start_gap_ns']
    return 50_000_000,50_000_000

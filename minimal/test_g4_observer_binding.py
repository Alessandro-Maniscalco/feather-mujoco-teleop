from pathlib import Path
import json
import pytest
import g4_runner as runner
H=Path(__file__).resolve().parent

def test_complete_binding_pins_helper_manifest_and_nine_intervention_dependencies():
    result=runner.complete_browser_dependency_binding({},H)
    observer=result['g4_network_observer']
    assert len(observer['files'])==9
    assert observer['helper']==runner.pins.reference(H/'g4_network_observer.mjs')
    assert observer['manifest']==runner.pins.reference(H/'g4_network_observer_dependencies.json')
    assert any(row['path'].endswith('/utilsBundle.js') for row in observer['files'])
    env=runner.browser_child_environment({'KEEP':'yes'},result)
    assert env['KEEP']=='yes' and 'g4_network_observer' not in env

@pytest.mark.parametrize('mutation',['hash','duplicate','escape','missing_core','missing_esm','excess'])
def test_binding_rejects_unreviewed_dependency_manifest_before_launch(tmp_path,mutation):
    data=json.loads((H/'g4_network_observer_dependencies.json').read_text())
    if mutation=='hash':data['files'][0]['sha256']='0'*64
    if mutation=='duplicate':data['files'].append(data['files'][0])
    if mutation=='escape':data['files'][0]['relative']='../escape'
    if mutation=='missing_core':data['files']=[x for x in data['files'] if not x['relative'].endswith('/coreBundle.js')]
    if mutation=='missing_esm':data['files']=[x for x in data['files'] if x['relative']!='playwright-core/index.mjs']
    if mutation=='excess':data['files']*=3
    (tmp_path/'g4_network_observer_dependencies.json').write_text(json.dumps(data))
    with pytest.raises(ValueError):runner.complete_browser_dependency_binding({},tmp_path)

def test_binding_rejects_an_unqualified_entry_layout(tmp_path):
    entry=tmp_path/'custom.mjs';entry.write_text('unqualified')
    with pytest.raises(ValueError,match='reviewed_entry_layout'):
        runner.complete_browser_dependency_binding({'TELEOP_PLAYWRIGHT_MODULE':str(entry)},H)

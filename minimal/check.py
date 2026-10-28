"""Run focused tests after forcing and verifying selected production imports."""
from pathlib import Path
import argparse,sys,os
from run import configure_imports

def main():
    parser=argparse.ArgumentParser(add_help=False);parser.add_argument("--candidate",type=Path)
    parser.add_argument('--test-file',action='append',help='Run only this local minimal test file; repeat for independent affected files')
    options,remaining=parser.parse_known_args()
    files=options.test_file or ['test_runtime.py','test_collision.py','test_attended.py']
    for name in files:
        if Path(name).name!=name or not name.startswith('test_') or not name.endswith('.py') or not (Path(__file__).parent/name).is_file():parser.error('existing local test_*.py required')
    candidate=configure_imports(options.candidate)
    os.environ["TELEOP_MINIMAL_TEST_CANDIDATE"]=str(candidate)
    import teleop_v2,pytest
    print("SELECTED_IMPORT",teleop_v2.__file__,flush=True)
    return pytest.main([str(Path(__file__).parent/n) for n in files]+["-q","-p","no:cacheprovider",*remaining])

if __name__=="__main__":
    raise SystemExit(main())

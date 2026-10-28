"""Launch the isolated controller with an explicit or adjacent candidate dependency."""
from pathlib import Path
import argparse,sys
HERE=Path(__file__).resolve().parent

def configure_imports(candidate=None):
    roots=(HERE.parent/"candidate",HERE.parent/"neck-follow/candidate")
    selected=Path(candidate).resolve() if candidate else next((p for p in roots if (p/"src/teleop_v2").is_dir()),None)
    if selected is None:raise RuntimeError("Pass --candidate /absolute/path/to/candidate")
    sys.path.insert(0,str(selected/"src"));sys.path.insert(0,str(HERE))
    import teleop_v2
    if not Path(teleop_v2.__file__).resolve().is_relative_to(selected/"src"):
        raise RuntimeError("teleop_v2 imported outside selected candidate")
    return selected

if __name__=="__main__":
    parser=argparse.ArgumentParser(add_help=False);parser.add_argument("--candidate",type=Path)
    options,remaining=parser.parse_known_args();sys.argv=[sys.argv[0],*remaining]
    candidate=configure_imports(options.candidate)
    from demo import main
    main(candidate=candidate)

import argparse
from pathlib import Path
from datetime import datetime
import matlab.engine
from validate_results import validate
import json

parser = argparse.ArgumentParser(description="Run V75-R1 Nissan LEAF 2020 dynamic load-transfer scenarios")
parser.add_argument("--limit", type=int, default=4, choices=range(1, 5))
args = parser.parse_args()

root = Path(__file__).resolve().parent
out = root / "results" / "V75_Final" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
eng = matlab.engine.start_matlab()
try:
    eng.addpath(str(root), nargout=0)
    eng.ev_run_v75_NissanLeaf2020_R1(str(out), float(args.limit), nargout=0)
finally:
    eng.quit()
summary = validate(out, args.limit)
(out / "validation.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
print("Output:", out)

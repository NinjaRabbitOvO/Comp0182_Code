"""双星一号 — pinned, network-isolated full serial exchange."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import zipfile

ROOT = Path(__file__).resolve().parents[2]
ARCHIVE = ROOT / "Lab9/results/R1-alignment-verified-14.zip"
SHA256 = "4e9a62d616e433e6d0ce2963353a55bc904f6c762e427de3683022c3e5b6a118"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--biased", action="store_true")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    if hashlib.sha256(ARCHIVE.read_bytes()).hexdigest() != SHA256:
        raise SystemExit("Twin Star 1 archive checksum mismatch")
    with zipfile.ZipFile(ARCHIVE) as archive:
        for name,digest in json.loads(archive.read("SHA256.json")).items():
            if name.startswith(("Lab9/scripts/offline_r1/", "Lab9/results/readonly-rviz-")):
                if hashlib.sha256((ROOT/name).read_bytes()).hexdigest() != digest:
                    raise SystemExit(f"Twin Star 1 source differs from the archive: {name}")
    print("Twin Star 1: verified",flush=True)
    if args.check:
        return
    sys.path.insert(0,str(Path(__file__).parent/"offline_r1"))
    from test_alignment_sim import OUT, trial
    from alignment_results import metrics
    bias = int(args.biased)
    rep = 1 + max(int(p.name.rsplit("_r",1)[1]) for p in OUT.glob("full_bias*_r[0-9]*"))
    root = subprocess.check_output(["wsl","-d","Ubuntu-26.04","--exec","wslpath","-u",ROOT.as_posix()],text=True).strip()
    folder = OUT/f"full_bias{bias:+d}_r{rep}"
    trial(root, ("full",bias,rep))
    if not (folder/"verification.json").is_file():
        raise SystemExit(f"Run incomplete. See {folder}")
    report = metrics(folder)
    print(json.dumps(report,indent=2))
    if not report["passed"]:
        raise SystemExit("Exchange did not pass both-robot verification")


if __name__=="__main__":
    main()

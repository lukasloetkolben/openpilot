#!/usr/bin/env python3
"""Publish a compiled fine-tuned big model for this branch: a GitHub release holds the pkl, the branch names it.

  tools/publish_tuned_model.py <big_driving_tinygrad.pkl> <name> [--wide-focal 455] [--repo lukasloetkolben/openpilot]

The pkl must be compiled with this checkout's tinygrad (on a comma: drop the ONNX in /data/opft, see
openpilot/selfdrive/modeld/tuned_model.py, then copy the big pkl off it). Devices on the branch download it once the
commit with the changed openpilot/selfdrive/modeld/models/tuned_model.json is pushed.
Take a model back: git rm that file and push (devices return to the stock model with the update), and
gh release delete tuned-<name> --cleanup-tag --repo <repo> removes the download.
"""
import argparse
import hashlib
import json
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "openpilot/selfdrive/modeld/models/tuned_model.json"

if __name__ == "__main__":
  ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  ap.add_argument("pkl", type=Path)
  ap.add_argument("name", help="e.g. run15b")
  ap.add_argument("--wide-focal", type=float, default=455.0, help="wide crop the policy was trained on (455 = 59 deg)")
  ap.add_argument("--repo", default="lukasloetkolben/openpilot")
  args = ap.parse_args()

  h = hashlib.sha256()
  with open(args.pkl, "rb") as f:
    while chunk := f.read(1 << 20):
      h.update(chunk)
  tinygrad = subprocess.run(["git", "rev-parse", "HEAD:tinygrad_repo"], cwd=ROOT, capture_output=True, text=True, check=True).stdout.strip()
  tag = f"tuned-{args.name}"
  subprocess.run(["gh", "release", "create", tag, str(args.pkl), "--repo", args.repo, "--prerelease", "--title", f"Fine-tuned big model {args.name}",
                  "--notes", f"Compiled for tinygrad {tinygrad[:10]}. Downloaded by branches that name it in tuned_model.json."], check=True)
  MANIFEST.write_text(json.dumps({
    "name": args.name,
    "url": f"https://github.com/{args.repo}/releases/download/{tag}/{args.pkl.name}",
    "sha256": h.hexdigest(),
    "size": args.pkl.stat().st_size,
    "tinygrad": tinygrad,
    "wide_focal": args.wide_focal,
  }, indent=2) + "\n")
  print(f"wrote {MANIFEST.relative_to(ROOT)}: commit and push it")

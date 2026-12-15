#!/usr/bin/env python3
"""Publish a compiled fine-tuned small model for this branch: a GitHub release holds the pkl, the branch names it.

  tools/publish_small_model.py <small_driving_tinygrad.pkl> <name> [--repo lukasloetkolben/openpilot]

The pkl must be compiled for the comma's GPU with this checkout's tinygrad (on a comma: drop the ONNX in /data/opft
as tuned_small.onnx, see openpilot/selfdrive/modeld/tuned_model.py, then copy small_driving_tinygrad.pkl off it).
Devices on the branch download it once the commit with the changed
openpilot/selfdrive/modeld/models/tuned_small_model.json is pushed; while that file names a model, they drive on the
small model with the Chestnut off.
Take a model back: git rm that file and push (devices return to the big model with the update), and
gh release delete small-<name> --cleanup-tag --repo <repo> removes the download.
"""
import argparse
import hashlib
import json
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "openpilot/selfdrive/modeld/models/tuned_small_model.json"

if __name__ == "__main__":
  ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  ap.add_argument("pkl", type=Path)
  ap.add_argument("name", help="e.g. nbs59")
  ap.add_argument("--repo", default="lukasloetkolben/openpilot")
  args = ap.parse_args()

  h = hashlib.sha256()
  with open(args.pkl, "rb") as f:
    while chunk := f.read(1 << 20):
      h.update(chunk)
  tinygrad = subprocess.run(["git", "rev-parse", "HEAD:tinygrad_repo"], cwd=ROOT, capture_output=True, text=True, check=True).stdout.strip()
  tag = f"small-{args.name}"
  subprocess.run(["gh", "release", "create", tag, str(args.pkl), "--repo", args.repo, "--prerelease", "--title", f"Fine-tuned small model {args.name}",
                  "--notes", f"Compiled for the comma GPU, tinygrad {tinygrad[:10]}. Downloaded by branches that name it in tuned_small_model.json."],
                 check=True)
  MANIFEST.write_text(json.dumps({
    "name": args.name,
    "url": f"https://github.com/{args.repo}/releases/download/{tag}/{args.pkl.name}",
    "sha256": h.hexdigest(),
    "size": args.pkl.stat().st_size,
    "tinygrad": tinygrad,
  }, indent=2) + "\n")
  print(f"wrote {MANIFEST.relative_to(ROOT)}: commit and push it")

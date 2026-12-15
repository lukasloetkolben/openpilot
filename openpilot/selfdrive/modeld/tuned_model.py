#!/usr/bin/env python3
"""Fine-tuned big model: compiled on the device the first time the Chestnut is connected.

Drop the ONNX at TUNED_ONNX (with its sha256 in TUNED_SHA). This process compiles it for the Chestnut, keeps the
original pkl once as .orig and swaps the new one in. Until then modeld leaves the Chestnut alone and runs the small
model, so the two never share it. Roll back: delete TUNED_ONNX and copy the .orig back.

Fine-tuned small model: drop the ONNX at SMALL_ONNX (with its sha256 in SMALL_SHA). While it is there modeld leaves the
Chestnut off and drives on the small model. This process compiles it for the device GPU while offroad, to SMALL_PKL
next to the ONNX (the stock pkl is not touched); until then the stock small model drives. Roll back: delete SMALL_ONNX.
"""
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.common.transformations.model import sbigmodel_fl
from openpilot.selfdrive.modeld.helpers import chestnut_present, modeld_pkl_path

BASEDIR = Path(__file__).resolve().parents[3]
TUNED_DIR = Path(os.environ.get("TUNED_MODEL_DIR", "/data/opft"))
TUNED_ONNX = TUNED_DIR / "tuned.onnx"
TUNED_SHA = TUNED_DIR / "tuned.onnx.sha256"
# optional {"sha256": "<onnx sha>", "wide_focal": 305.08}: wide view the tuned policy was trained on (default 455 = 59 deg)
TUNED_CFG = TUNED_DIR / "tuned.json"
BIG_PKL = modeld_pkl_path(chestnut=True)
INFO = BIG_PKL.with_name(BIG_PKL.name + ".info")  # "<onnx sha256> <pkl size>" of the installed tuned model
COMPILE_ENV = {"DEV": "USB+AMD:LLVM", "GMMU": "0", "AM_POWER_LIMIT": "100"}  # as modeld runs it
SMALL_ONNX = TUNED_DIR / "tuned_small.onnx"
SMALL_SHA = TUNED_DIR / "tuned_small.onnx.sha256"
SMALL_PKL = TUNED_DIR / "small_driving_tinygrad.pkl"
SMALL_INFO = SMALL_PKL.with_name(SMALL_PKL.name + ".info")
# as the SConscript builds the stock small model on the device
SMALL_COMPILE_ENV = {"DEV": "QCOM", "IMAGE": "1", "FLOAT16": "1", "NOLOCALS": "1", "JIT_BATCH_SIZE": "0", "OPENPILOT_HACKS": "1"}
COMPILE_TIMEOUT = 30 * 60  # s; hardwared holds the car offroad while compiling, a hung compile must not do that forever


def _sha_of(onnx: Path, sha_file: Path) -> str | None:
  try:
    return sha_file.read_text().split()[0] if onnx.is_file() else None
  except (OSError, IndexError):
    return None


def _expected_sha() -> str | None:
  return _sha_of(TUNED_ONNX, TUNED_SHA)


def _matches(sha: str | None, info: Path, pkl: Path) -> bool:
  try:
    info_sha, size = info.read_text().split()
    return sha is not None and info_sha == sha and int(size) == pkl.stat().st_size
  except (OSError, ValueError):
    return False


def installed() -> bool:
  """the big pkl is the compiled tuned model"""
  return _matches(_expected_sha(), INFO, BIG_PKL)


def small_wanted() -> bool:
  """a tuned small model was dropped in: drive on the small model, Chestnut off"""
  return _sha_of(SMALL_ONNX, SMALL_SHA) is not None


def small_installed() -> bool:
  """SMALL_PKL is the compiled tuned small model"""
  return _matches(_sha_of(SMALL_ONNX, SMALL_SHA), SMALL_INFO, SMALL_PKL)


def small_pending() -> bool:
  return small_wanted() and not small_installed()


def wide_focal() -> float:
  """wide model-frame focal of the installed tuned model; its config must name the same onnx, else stock 455"""
  try:
    cfg = json.loads(TUNED_CFG.read_text())
    fl = float(cfg["wide_focal"])
    if installed() and cfg["sha256"] == _expected_sha() and 200.0 <= fl <= 600.0:
      return fl
  except (OSError, ValueError, KeyError, TypeError):
    pass
  return sbigmodel_fl


def pending() -> bool:
  return _expected_sha() is not None and not installed()


def compile_tuned() -> bool:
  sha = _expected_sha()
  out = TUNED_DIR / "big_driving_tinygrad.pkl"
  cloudlog.warning(f"tuned model: compiling {TUNED_ONNX} ({sha})")
  st = time.monotonic()
  env = os.environ | COMPILE_ENV | {"PYTHONPATH": f"{BASEDIR}:{BASEDIR / 'tinygrad_repo'}"}
  cmd = [sys.executable, str(BASEDIR / "tinygrad_repo/examples/openpilot/compile_onnx.py"), str(TUNED_ONNX), str(out),
         "--out-of-band", "--benchmark-runs", "3"]
  try:
    proc = subprocess.run(cmd, env=env, cwd=BASEDIR, capture_output=True, text=True, check=False, timeout=COMPILE_TIMEOUT)
  except subprocess.TimeoutExpired:
    cloudlog.error(f"tuned model: compile timed out after {COMPILE_TIMEOUT} s")
    return False
  if proc.returncode != 0:
    cloudlog.error(f"tuned model: compile failed ({proc.returncode}): {(proc.stdout + proc.stderr)[-2000:]}")
    return False

  orig = BIG_PKL.with_name(BIG_PKL.name + ".orig")
  if not orig.exists() and BIG_PKL.is_file():
    shutil.copy2(BIG_PKL, orig)
  shutil.move(out, BIG_PKL)
  INFO.write_text(f"{sha} {BIG_PKL.stat().st_size}\n")
  cloudlog.warning(f"tuned model: installed in {time.monotonic() - st:.0f} s")
  return True


def compile_small() -> bool:
  sha = _sha_of(SMALL_ONNX, SMALL_SHA)
  out = SMALL_PKL.with_name(SMALL_PKL.name + ".tmp")
  cloudlog.warning(f"tuned small model: compiling {SMALL_ONNX} ({sha})")
  st = time.monotonic()
  env = os.environ | SMALL_COMPILE_ENV | {"PYTHONPATH": f"{BASEDIR}:{BASEDIR / 'tinygrad_repo'}"}
  cmd = [sys.executable, str(BASEDIR / "tinygrad_repo/examples/openpilot/compile_onnx.py"), str(SMALL_ONNX), str(out),
         "--out-of-band", "--benchmark-runs", "1"]
  try:
    proc = subprocess.run(cmd, env=env, cwd=BASEDIR, capture_output=True, text=True, check=False, timeout=COMPILE_TIMEOUT)
  except subprocess.TimeoutExpired:
    cloudlog.error(f"tuned small model: compile timed out after {COMPILE_TIMEOUT} s")
    return False
  if proc.returncode != 0:
    cloudlog.error(f"tuned small model: compile failed ({proc.returncode}): {(proc.stdout + proc.stderr)[-2000:]}")
    return False
  SMALL_INFO.unlink(missing_ok=True)
  shutil.move(out, SMALL_PKL)
  SMALL_INFO.write_text(f"{sha} {SMALL_PKL.stat().st_size}\n")
  cloudlog.warning(f"tuned small model: installed in {time.monotonic() - st:.0f} s")
  return True


def main():
  # the compile is long and CPU heavy: only idle CPU time, and the first thing the kernel kills when memory runs out
  os.sched_setscheduler(0, os.SCHED_IDLE, os.sched_param(0))
  Path("/proc/self/oom_score_adj").write_text("1000")
  params = Params()
  failures = small_failures = 0
  while True:
    # the small model compiles on the device GPU: only offroad, where modeld does not use it
    if small_pending() and params.get_bool("IsOffroad") and small_failures < 3:
      params.put_bool("TunedModelCompiling", True)
      try:
        ok = compile_small()
      finally:
        params.put_bool("TunedModelCompiling", False)
      small_failures = 0 if ok else small_failures + 1
    if pending() and not small_wanted() and chestnut_present() and failures < 3:
      params.put_bool("TunedModelCompiling", True)
      try:
        ok = compile_tuned()
      finally:
        params.put_bool("TunedModelCompiling", False)
      failures = 0 if ok else failures + 1
      if ok and not params.get_bool("IsOffroad") and not params.get_bool("IsEngaged"):
        params.put_bool("OnroadCycleRequested", True)  # modeld picks up the big model now, not on the next drive
    # while a model is pending, look often: hardwared waits only a few seconds for the compile to start
    time.sleep(1 if (pending() and not small_wanted()) or small_pending() else 10)


if __name__ == "__main__":
  main()

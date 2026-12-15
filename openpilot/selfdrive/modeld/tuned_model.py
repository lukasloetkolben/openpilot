#!/usr/bin/env python3
"""Fine-tuned big model: compiled on the device the first time the Chestnut is connected.

Drop the ONNX at TUNED_ONNX (with its sha256 in TUNED_SHA). This process compiles it for the Chestnut, keeps the
original pkl once as .orig and swaps the new one in. Until then modeld leaves the Chestnut alone and runs the small
model, so the two never share it. Roll back: delete TUNED_ONNX and copy the .orig back.

Fine-tuned small model: while one is wanted modeld leaves the Chestnut off and drives on the small model; until the
tuned one is there, on the stock small model. The stock pkl is never touched.
- the branch's: BUNDLED_SMALL names a compiled pkl (url, sha256, size) and the tinygrad commit it was compiled for
  (tools/publish_small_model.py). This process downloads it once over an unmetered network to TUNED_DIR. By hand,
  with progress: python -m openpilot.selfdrive.modeld.tuned_model install. Roll back: git rm the json and push.
- a dropped-in one wins over the branch's: the ONNX at SMALL_ONNX (with its sha256 in SMALL_SHA), compiled for the
  device GPU while offroad, to SMALL_PKL. Roll back: delete SMALL_ONNX.
"""
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

from openpilot.cereal import log
from openpilot.common.hardware import HARDWARE

try:
  from openpilot.common.params import Params
except OSError:   # its library is not built yet (an install by hand right after a branch switch)
  Params = None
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
# {"name", "url", "sha256", "size", "tinygrad"}: the compiled small model that comes with the branch
BUNDLED_SMALL = BIG_PKL.with_name("tuned_small_model.json")
RETRY_S = 300.  # after a failed download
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


def _tinygrad_commit() -> str | None:
  global _TINYGRAD
  if _TINYGRAD is None:
    try:
      _TINYGRAD = subprocess.run(["git", "rev-parse", "HEAD:tinygrad_repo"], cwd=BASEDIR, capture_output=True, text=True,
                                 check=True, timeout=10).stdout.strip()
    except (OSError, subprocess.SubprocessError):
      return None
  return _TINYGRAD
_TINYGRAD: str | None = None


def bundled_small() -> dict | None:
  """the branch's compiled small model; a pkl only loads with the tinygrad it was compiled for"""
  try:
    m = json.loads(BUNDLED_SMALL.read_text())
    ok = all(isinstance(m[k], str) and m[k] for k in ("url", "sha256", "tinygrad")) and int(m["size"]) > 0
    return m if ok and m["tinygrad"] == _tinygrad_commit() else None
  except (OSError, ValueError, KeyError, TypeError):
    return None


def _bundled_small_cache(m: dict) -> Path:
  return TUNED_DIR / f"bundled_small_{m['sha256'][:16]}.pkl"


def small_dropped_in() -> bool:
  return _sha_of(SMALL_ONNX, SMALL_SHA) is not None


def small_wanted() -> bool:
  """a tuned small model is dropped in or comes with the branch: drive on the small model, Chestnut off"""
  return small_dropped_in() or bundled_small() is not None


def small_pkl() -> Path | None:
  """the tuned small model's compiled pkl, if it is there"""
  if small_dropped_in():
    return SMALL_PKL if _matches(_sha_of(SMALL_ONNX, SMALL_SHA), SMALL_INFO, SMALL_PKL) else None
  m = bundled_small()
  if m is None:
    return None
  cache = _bundled_small_cache(m)
  try:  # checked against the sha when it was downloaded
    return cache if cache.stat().st_size == int(m["size"]) else None
  except OSError:
    return None


def small_installed() -> bool:
  return small_pkl() is not None


def small_pending() -> bool:
  """a dropped-in small ONNX waits for the compiler"""
  return small_dropped_in() and not small_installed()


def bundled_small_pending() -> bool:
  return not small_dropped_in() and bundled_small() is not None and not small_installed()


def _sha256(path: Path) -> str:
  h = hashlib.sha256()
  with open(path, "rb") as f:
    while chunk := f.read(1 << 20):
      h.update(chunk)
  return h.hexdigest()


def _download(url: str, dst: Path, size: int, progress=None) -> None:
  """to dst, going on where an earlier try stopped"""
  have = dst.stat().st_size if dst.is_file() else 0
  if have > size:
    dst.unlink()
    have = 0
  if have == size:
    return
  request = urllib.request.Request(url, headers={"Range": f"bytes={have}-"} if have else {})
  with urllib.request.urlopen(request, timeout=30) as r:
    resumed = have > 0 and getattr(r, "status", 200) == 206
    with open(dst, "ab" if resumed else "wb") as f:
      done = have if resumed else 0
      while chunk := r.read(1 << 20):
        f.write(chunk)
        done += len(chunk)
        if progress is not None:
          progress(done, size)


def install_bundled_small(progress=None, metered_ok=False) -> str:
  """download the branch's small model to TUNED_DIR; returns what it did or waits for.
  modeld reads the pkl only when it starts, and the finished file appears in one rename: no need to wait for offroad"""
  m = bundled_small()
  if m is None:
    return "no model"
  size, sha = int(m["size"]), m["sha256"]
  TUNED_DIR.mkdir(parents=True, exist_ok=True)
  cache = _bundled_small_cache(m)
  part = cache.with_name(cache.name + ".part")
  for old in TUNED_DIR.glob("bundled_small_*"):
    if old not in (cache, part):
      old.unlink()  # an earlier model of the branch
  if cache.is_file() and cache.stat().st_size == size:
    return "installed"

  if not metered_ok:
    network = HARDWARE.get_network_type()
    if network == log.DeviceState.NetworkType.none or HARDWARE.get_network_metered(network):
      return "waiting for Wi-Fi"
  have = part.stat().st_size if part.is_file() else 0
  if shutil.disk_usage(TUNED_DIR).free < size - have + (1 << 30):
    return "not enough free space"
  cloudlog.warning(f"tuned small model: downloading {m.get('name')} from {m['url']} ({have} of {size} bytes there)")
  _download(m["url"], part, size, progress)
  if part.stat().st_size != size or _sha256(part) != sha:
    part.unlink()
    raise ValueError("the download does not match the branch's checksum")
  os.replace(part, cache)
  cloudlog.warning(f"tuned small model: installed the branch's {m.get('name')}")
  return "installed"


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
  next_try = 0.
  small_state = ""
  while True:
    if bundled_small_pending() and time.monotonic() >= next_try:
      try:
        if (state := install_bundled_small()) != small_state:
          small_state = state
          cloudlog.warning(f"tuned small model: {state}")
      except Exception:
        cloudlog.exception("tuned small model: the branch's model failed to download")
        next_try = time.monotonic() + RETRY_S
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


def install_now() -> int:
  """the branch's small model by hand, with progress"""
  if small_dropped_in():
    print(f"{SMALL_ONNX} is there: that model is compiled and used instead of the branch's")
    return 1
  if bundled_small() is None:
    print("this branch has no compiled small model for its tinygrad version")
    return 1
  shown = -1

  def progress(done, size):
    nonlocal shown
    if (pct := 100 * done // size) != shown:
      shown = pct
      print(f"\rdownloading {pct} % of {size / 1e6:.0f} MB", end="", flush=True)
  try:
    state = install_bundled_small(progress, metered_ok=True)
  except Exception as e:
    print(f"\nfailed: {e}")
    return 1
  print(f"\n{state}" + (": it drives from the next start" if state == "installed" else ""))
  return 0 if state == "installed" else 1


if __name__ == "__main__":
  sys.exit(install_now()) if sys.argv[1:] == ["install"] else main()

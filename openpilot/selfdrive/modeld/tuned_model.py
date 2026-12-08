#!/usr/bin/env python3
"""Fine-tuned big model: the branch's own, downloaded compiled, or one dropped in and compiled on the device.

The branch's model: BUNDLED names a compiled pkl (url, sha256, size) and the tinygrad commit it was compiled for. This
process downloads it once over an unmetered network, checks it and swaps it in while offroad. Updates put the stock pkl
back, so the download is kept in TUNED_DIR and swapped in again. Until then modeld runs the stock big model. By hand,
with progress: python -m openpilot.selfdrive.modeld.tuned_model install

A dropped-in model wins over the branch's: put the ONNX at TUNED_ONNX (with its sha256 in TUNED_SHA). This process
compiles it for the Chestnut, keeps the original pkl once as .orig and swaps the new one in. Until then modeld leaves
the Chestnut alone and runs the small model, so the two never share it. Roll back: delete TUNED_ONNX and copy the
.orig back.
"""
import functools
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
except OSError:   # its library is not built yet (before the first start after an install or a branch switch)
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
INFO = BIG_PKL.with_name(BIG_PKL.name + ".info")  # "<onnx sha256, or pkl sha256 of the branch's> <pkl size>" of the installed tuned model
# {"name", "url", "sha256", "size", "tinygrad", "wide_focal"}: the compiled model that comes with the branch
BUNDLED = BIG_PKL.with_name("tuned_model.json")
RETRY_S = 300.  # after a failed download
STATUS = {  # what install_bundled waits for -> the offroad alert
  "waiting for Wi-Fi": "New driving model: connect to Wi-Fi to download it.",
  "not enough free space": "New driving model: not enough free space to download it.",
}
COMPILE_ENV = {"DEV": "USB+AMD:LLVM", "GMMU": "0", "AM_POWER_LIMIT": "100"}  # as modeld runs it
COMPILE_TIMEOUT = 30 * 60  # s; hardwared holds the car offroad while compiling, a hung compile must not do that forever


def _expected_sha() -> str | None:
  try:
    return TUNED_SHA.read_text().split()[0] if TUNED_ONNX.is_file() else None
  except (OSError, IndexError):
    return None


@functools.cache
def _tinygrad_commit() -> str | None:
  try:
    return subprocess.run(["git", "rev-parse", "HEAD:tinygrad_repo"], cwd=BASEDIR, capture_output=True, text=True,
                          check=True, timeout=10).stdout.strip()
  except (OSError, subprocess.SubprocessError):
    return None


def _bundled() -> dict | None:
  """the branch's compiled model; a pkl only loads with the tinygrad it was compiled for"""
  try:
    m = json.loads(BUNDLED.read_text())
    ok = all(isinstance(m[k], str) and m[k] for k in ("url", "sha256", "tinygrad")) and int(m["size"]) > 0
    return m if ok and m["tinygrad"] == _tinygrad_commit() else None
  except (OSError, ValueError, KeyError, TypeError):
    return None


def _expected_id() -> str | None:
  """what INFO names when the tuned model is installed: the dropped-in ONNX, else the branch's pkl"""
  sha = _expected_sha()
  if sha is None and TUNED_ONNX.is_file():
    return None
  m = _bundled() if sha is None else None
  return m["sha256"] if m else sha


def installed() -> bool:
  """the big pkl is the compiled tuned model"""
  sha = _expected_id()
  try:
    info_sha, size = INFO.read_text().split()
    return sha is not None and info_sha == sha and int(size) == BIG_PKL.stat().st_size
  except (OSError, ValueError):
    return False


def wide_focal() -> float:
  """wide model-frame focal of the installed tuned model; its config must name the same onnx, else stock 455"""
  try:
    if TUNED_ONNX.is_file():
      cfg = json.loads(TUNED_CFG.read_text())
      named = cfg["sha256"] == _expected_sha()
    else:
      cfg, named = _bundled(), True
    fl = float(cfg["wide_focal"])
    if installed() and named and 200.0 <= fl <= 600.0:
      return fl
  except (OSError, ValueError, KeyError, TypeError):
    pass
  return sbigmodel_fl


def pending() -> bool:
  """a dropped-in ONNX waits for the compiler, which needs the Chestnut"""
  return _expected_sha() is not None and not installed()


def bundled_pending() -> bool:
  return not TUNED_ONNX.is_file() and _bundled() is not None and not installed()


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


def install_bundled(offroad, progress=None) -> str:
  """one step toward the branch's model in place of the big pkl; returns what it did or waits for.
  offroad() is asked again right before the swap: modeld must not start on a pkl that changes under it"""
  m = _bundled()
  size, sha = int(m["size"]), m["sha256"]
  TUNED_DIR.mkdir(parents=True, exist_ok=True)
  cache = TUNED_DIR / f"bundled_{sha[:16]}.pkl"
  part = cache.with_name(cache.name + ".part")
  for old in TUNED_DIR.glob("bundled_*"):
    if old not in (cache, part):
      old.unlink()  # an earlier model of the branch

  if not cache.is_file():
    network = HARDWARE.get_network_type()
    if network == log.DeviceState.NetworkType.none or HARDWARE.get_network_metered(network):
      return "waiting for Wi-Fi"
    have = part.stat().st_size if part.is_file() else 0
    if shutil.disk_usage(TUNED_DIR).free < 2 * size - have + (1 << 30):
      return "not enough free space"
    cloudlog.warning(f"tuned model: downloading {m.get('name')} from {m['url']} ({have} of {size} bytes there)")
    _download(m["url"], part, size, progress)
    if part.stat().st_size != size or _sha256(part) != sha:
      part.unlink()
      raise ValueError("the download does not match the branch's checksum")
    os.replace(part, cache)

  if not offroad():
    return "waiting for the car to be off"
  if cache.stat().st_size != size or _sha256(cache) != sha:
    cache.unlink()
    raise ValueError("the kept download is damaged, fetching it again")
  tmp = BIG_PKL.with_name(BIG_PKL.name + ".tmp")
  shutil.copyfile(cache, tmp)
  if not offroad():
    tmp.unlink()
    return "waiting for the car to be off"
  os.replace(tmp, BIG_PKL)  # modeld reads the old or the new file, never half of one
  INFO.write_text(f"{sha} {size}\n")
  cloudlog.warning(f"tuned model: installed the branch's {m.get('name')}")
  return "installed"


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


def main():
  # the compile is long and CPU heavy: only idle CPU time, and the first thing the kernel kills when memory runs out
  os.sched_setscheduler(0, os.SCHED_IDLE, os.sched_param(0))
  Path("/proc/self/oom_score_adj").write_text("1000")
  params = Params()
  failures = 0
  next_try = 0.0
  status = ""

  def show(text: str) -> None:
    # for the offroad alert hardwared shows
    nonlocal status
    if text != status:
      status = text
      params.put("TunedModelStatus", text)

  def progress(done: int, size: int) -> None:
    show(f"Downloading the new driving model: {100 * done // size} %. The stock model drives until it is there.")

  while True:
    if pending() and chestnut_present() and failures < 3:
      params.put_bool("TunedModelCompiling", True)
      try:
        ok = compile_tuned()
      finally:
        params.put_bool("TunedModelCompiling", False)
      failures = 0 if ok else failures + 1
      if ok and not params.get_bool("IsOffroad") and not params.get_bool("IsEngaged"):
        params.put_bool("OnroadCycleRequested", True)  # modeld picks up the big model now, not on the next drive
    elif bundled_pending():
      if time.monotonic() >= next_try:
        try:
          show(STATUS.get(install_bundled(lambda: params.get_bool("IsOffroad"), progress), ""))
        except Exception:
          cloudlog.exception("tuned model: the branch's model failed to download or install")
          show(f"The new driving model failed to download. Trying again in {RETRY_S / 60:.0f} minutes.")
          next_try = time.monotonic() + RETRY_S
    else:
      show("")
    # while a model is pending, look often: hardwared waits only a few seconds for the compile to start
    time.sleep(1 if pending() else 10)


def install_now() -> int:
  """the same by hand, with progress"""
  if TUNED_ONNX.is_file():
    print(f"{TUNED_ONNX} is there: that model is compiled and used instead of the branch's")
    return 1
  if _bundled() is None:
    print("this branch has no compiled model for its tinygrad version")
    return 1
  if installed():
    print("the branch's model is already installed")
    return 0

  shown = -1

  def progress(done, size):
    nonlocal shown
    if (pct := 100 * done // size) != shown:
      shown = pct
      print(f"\rdownloading {pct} % of {size / 1e6:.0f} MB", end="", flush=True)
  if Params is None:   # nothing of openpilot runs then, so the car is not being driven by it
    print("openpilot is not built yet: fetching the model now, reboot afterwards so the comma builds and uses it")

  def offroad() -> bool:
    return Params is None or Params().get_bool("IsOffroad")

  try:
    state = install_bundled(offroad, progress)
  except Exception as e:
    print(f"\nfailed: {e}")
    return 1
  print(f"\n{state}" + (": it is used from the next drive" if state == "installed" else ""))
  return 0 if state == "installed" else 1


if __name__ == "__main__":
  sys.exit(install_now()) if sys.argv[1:] == ["install"] else main()

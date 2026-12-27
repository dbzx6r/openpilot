#!/usr/bin/env python3
"""Downloads and builds a driving model while the car is parked. The manager stops it when a drive starts."""
import hashlib
import json
import os
import re
import shutil
import subprocess
import time
from collections.abc import Callable
from pathlib import Path

import requests

from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.common.transformations.camera import _ar_ox_fisheye, _os_fisheye
from openpilot.selfdrive.modeld.light_frame import LIGHT_INPUT_SIZE
from openpilot.selfdrive.modeld.model_list import DrivingModel, build_id, chosen_model, give_up, is_built, work_to_do
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info

TINYGRAD = Path(BASEDIR) / "tinygrad_repo"
COMPILER = TINYGRAD / "examples/openpilot"
# the same flags as in modeld/SConscript
FLAGS = {"DEV": "QCOM", "IMAGE": "1", "FLOAT16": "1", "NOLOCALS": "1", "JIT_BATCH_SIZE": "0", "OPENPILOT_HACKS": "1"}
BUILD_SECONDS = 300  # a build on a parked comma four, only used for the progress number
BUILD_TIMEOUT = 1200
MAX_MODEL_MS = 44.  # it shares every 50 ms with the driver monitoring model
SPARE_BYTES = 1_000_000_000


class ModelError(Exception):
  """The text is shown in the menu."""


def download(model: DrivingModel, progress: Callable[[int], None]) -> None:
  model.folder.mkdir(parents=True, exist_ok=True)
  if model.onnx.is_file() and file_hash(model.onnx) == model.sha256:
    return
  if shutil.disk_usage(model.folder).free < 4 * model.size + SPARE_BYTES:
    raise ModelError("not enough storage")

  part = model.folder / "download.part"
  start = part.stat().st_size if part.is_file() else 0
  if start >= model.size:
    part.unlink()
    start = 0
  try:
    with requests.get(model.url, headers={"Range": f"bytes={start}-"} if start else {}, stream=True, timeout=20) as r:
      r.raise_for_status()
      if r.status_code != 206:
        start = 0
      with open(part, "ab" if start else "wb") as f:
        for chunk in r.iter_content(1 << 20):
          f.write(chunk)
          start += len(chunk)
          if start > model.size:
            break
          progress(100 * start // model.size)
        f.flush()
        os.fsync(f.fileno())
  except requests.RequestException as e:
    raise ModelError("no connection") from e
  if start != model.size or file_hash(part) != model.sha256:
    part.unlink(missing_ok=True)
    raise ModelError("bad download")
  part.replace(model.onnx)


def file_hash(path: Path) -> str:
  with open(path, "rb") as f:
    return hashlib.file_digest(f, "sha256").hexdigest()


def run_compiler(args: list, folder: Path, tick: Callable[[], None]) -> str:
  env = os.environ | FLAGS | {"PYTHONPATH": f"{TINYGRAD}:{BASEDIR}"}
  log = folder / "build.log"
  end = time.monotonic() + BUILD_TIMEOUT
  with open(log, "w") as out:
    proc = subprocess.Popen(["nice", "-n", "10", "python3", *map(str, args)], cwd=folder, env=env, stdout=out, stderr=subprocess.STDOUT)
    try:  # the manager stops this process with SIGINT when a drive starts, and the compiler must not keep the GPU
      while proc.poll() is None:
        if time.monotonic() > end:
          raise ModelError("build took too long")
        tick()
        time.sleep(1)
    finally:
      if proc.poll() is None:
        proc.kill()
        proc.wait()
  text = log.read_text(errors="replace")
  if proc.returncode != 0:
    cloudlog.error(f"driving model build failed: {text[-2000:]}")
    raise ModelError("build failed")
  return text


def build(model: DrivingModel, progress: Callable[[int], None]) -> None:
  """The compiler runs the finished model and compares its answers before this trusts it."""
  (model.folder / "built.json").unlink(missing_ok=True)
  start = time.monotonic()

  def tick():
    progress(min(99, int(100 * (time.monotonic() - start) / BUILD_SECONDS)))

  new = model.folder / "new.pkl"
  text = run_compiler([COMPILER / "compile_onnx.py", model.onnx, new, "--out-of-band", "--benchmark-runs", "5"], model.folder, tick)
  times = sorted(float(ms) for ms in re.findall(r"\[\d+/5\] ([\d.]+) ms", text))
  if len(times) != 5 or times[2] > MAX_MODEL_MS:
    cloudlog.error(f"driving model {model.key} is too slow: {times}")
    raise ModelError("too slow for this device")
  new.replace(model.folder / "driving_tinygrad.pkl")

  if model.light:
    for cam in (_ar_ox_fisheye, _os_fisheye):
      stride, y_height, uv_height, _ = get_nv12_info(cam.width, cam.height)
      frame = ",".join(map(str, (cam.width, cam.height, stride, y_height, uv_height, stride * (y_height + uv_height))))
      run_compiler([COMPILER / "compile_warp.py", "--frame", frame, "--warp-to", "{}x{}".format(*LIGHT_INPUT_SIZE), "--layout", "yuv420",
                    "--frames", "1", "--output", new], model.folder, tick)
      new.replace(model.folder / f"light_warp_{cam.width}x{cam.height}_tinygrad.pkl")

  os.sync()
  # Written last, so a build that was cut short never counts.
  done = model.folder / "built.tmp"
  done.write_text(json.dumps(build_id(model)))
  done.replace(model.folder / "built.json")
  if not is_built(model):
    raise ModelError("build failed")


def work(params: Params, model: DrivingModel) -> None:
  shown: dict = {}

  def show(state: str) -> Callable[[int], None]:
    def progress(percent: int) -> None:
      nonlocal shown
      status = {"key": model.key, "state": state, "percent": percent}
      if status != shown:
        params.put("DrivingModelStatus", status, block=True)
        shown = status
    progress(0)
    return progress

  asked = params.get("DrivingModelTask") == model.key
  try:
    if not is_built(model):
      download(model, show("downloading"))
      build(model, show("building"))
    if asked:
      params.put("DrivingModel", model.key, block=True)
    params.remove("DrivingModelStatus")
  except Exception as e:
    cloudlog.exception("driving model build")
    text = str(e) if isinstance(e, ModelError) else "build failed"
    if chosen_model(params) is model:
      give_up(params, model, text)
    params.put("DrivingModelStatus", {"key": model.key, "state": "failed", "text": text}, block=True)
  if params.get("DrivingModelTask") == model.key:
    params.remove("DrivingModelTask")


def main() -> None:
  params = Params()
  while True:  # the manager stops this process when there is nothing to do
    if (model := work_to_do(params)) is not None:
      work(params, model)
    time.sleep(1)


if __name__ == "__main__":
  main()

"""The driving models that can be picked in the wrxPilot menu.

The list is part of this repository on purpose. Each file is checked against its sha256, so nothing
online can change what runs in the car. The original ONNX files are built on the device with the same
tools as comma's model, instead of loading somebody else's pickle.
"""
import json
from dataclasses import dataclass
from pathlib import Path

from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

MODELS_ROOT = Path("/data/wrx_models")
STORE = "https://huggingface.co/buckets/{}/resolve/sha256/{}"
BUILD_VERSION = 1  # raise it to build every model again


@dataclass(frozen=True)
class DrivingModel:
  key: str
  name: str
  by: str
  date: str
  about: str
  sha256: str
  size: int
  bucket: str
  light: bool = False  # also looks at a zoomed in crop for traffic lights

  @property
  def url(self) -> str:
    return STORE.format(self.bucket, self.sha256)

  @property
  def folder(self) -> Path:
    return MODELS_ROOT / self.key

  @property
  def onnx(self) -> Path:
    return self.folder / "driving_supercombo.onnx"


DEFAULT_NAME = "Crumbly Cheddar"  # comma's model that comes with this version

# Every model here was built and timed on a comma four. The first Chronos is left out because it
# steers exactly like Chronos 1.1: the two only differ in the speed they ask for.
MODELS = {m.key: m for m in (
  DrivingModel("chronos11", "Chronos 1.1", "sunnypilot", "December 2026", "sunnypilot's newest small model.",
               "cb378ef6182cc184bce539bd3868f4e4cf537e90d7520b3be58919e6cf4f3de1", 89835686, "sunnypilot/sunnypilot-lfs", True),
  DrivingModel("sharp", "Sharp Cheddar", "comma", "November 2026", "The version before Crumbly Cheddar.",
               "350a47ea36e554fb71634c7361b2c2a2a3da07ecb211a4c6cff3d2c3013d1d82", 69671018, "commaai/openpilot-lfs"),
)}


def tinygrad_commit() -> str:
  """Built models only load in the tinygrad they were built with."""
  git = Path(BASEDIR) / "tinygrad_repo/.git"
  try:
    if git.is_file():
      git = (git.parent / git.read_text().removeprefix("gitdir:").strip()).resolve()
    commit = (git / "HEAD").read_text().strip()
  except OSError:
    return ""
  return commit if len(commit) == 40 else ""


def build_id(model: DrivingModel) -> dict:
  return {"sha256": model.sha256, "tinygrad": tinygrad_commit(), "version": BUILD_VERSION}


def is_built(model: DrivingModel) -> bool:
  try:
    built = json.loads((model.folder / "built.json").read_text())
  except (OSError, ValueError):
    return False
  return bool(built.get("tinygrad")) and built == build_id(model)


def chosen_model(params: Params) -> DrivingModel | None:
  return MODELS.get(params.get("DrivingModel") or "")


def work_to_do(params: Params) -> DrivingModel | None:
  """A model the user asked for, or the chosen one when an update needs it built again."""
  if (model := MODELS.get(params.get("DrivingModelTask") or "")) is not None:
    return model
  chosen = chosen_model(params)
  return chosen if chosen is not None and not is_built(chosen) else None


def model_for_drive(params: Params) -> DrivingModel | None:
  """The model modeld should load. None is comma's."""
  model = chosen_model(params)
  if model is None:
    return None
  # Cleared when modeld ends normally. If it is still set, modeld crashed with this model.
  if params.get("DrivingModelStarted") == model.key:
    give_up(params, model, "stopped during a drive")
    return None
  if not is_built(model):
    cloudlog.warning(f"driving model {model.key} is not built, using comma's")
    return None
  params.put("DrivingModelStarted", model.key, block=True)
  return model


def give_up(params: Params, model: DrivingModel, why: str) -> None:
  """Back to comma's model, until the user picks another one."""
  cloudlog.error(f"driving model {model.key} {why}, back to comma's")
  params.remove("DrivingModel")
  params.remove("DrivingModelStarted")
  params.put("DrivingModelStatus", {"key": model.key, "state": "failed", "text": why}, block=True)

import hashlib
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.selfdrive.modeld import model_builder, model_list
from openpilot.selfdrive.modeld.model_list import MODELS, build_id, chosen_model, is_built, model_for_drive, work_to_do


class FakeParams(dict):
  def get(self, key, **kwargs):
    return dict.get(self, key)

  def put(self, key, value, **kwargs):
    self[key] = value

  def remove(self, key):
    self.pop(key, None)


class FakeResponse:
  def __init__(self, data: bytes, status: int = 200):
    self.data, self.status_code = data, status

  def __enter__(self):
    return self

  def __exit__(self, *args):
    pass

  def raise_for_status(self):
    pass

  def iter_content(self, size):
    yield from (self.data[i:i + size] for i in range(0, len(self.data), size))


class TestModelList(unittest.TestCase):
  def setUp(self):
    folder = tempfile.TemporaryDirectory()
    self.addCleanup(folder.cleanup)
    for p in (patch.object(model_list, "MODELS_ROOT", Path(folder.name)), patch.object(model_list, "tinygrad_commit", lambda: "a" * 40)):
      p.start()
      self.addCleanup(p.stop)
    self.params = FakeParams()
    self.model = MODELS["chronos11"]

  def mark_built(self, model=None, **changes):
    model = model or self.model
    model.folder.mkdir(parents=True, exist_ok=True)
    (model.folder / "built.json").write_text(json.dumps(build_id(model) | changes))

  def test_list(self):
    self.assertEqual(len({m.sha256 for m in MODELS.values()}), len(MODELS))
    for key, model in MODELS.items():
      self.assertEqual(key, model.key)
      self.assertRegex(model.sha256, "^[0-9a-f]{64}$")
      self.assertTrue(model.url.startswith("https://huggingface.co/buckets/") and model.url.endswith(model.sha256))
      self.assertLessEqual(len(model.name), 18)

  def test_comma_model_by_default(self):
    self.assertIsNone(chosen_model(self.params))
    self.assertIsNone(model_for_drive(self.params))
    self.assertIsNone(work_to_do(self.params))
    self.params["DrivingModel"] = "gone from the list"
    self.assertIsNone(model_for_drive(self.params))
    self.assertIsNone(work_to_do(self.params))

  def test_only_a_finished_build_is_used(self):
    self.params["DrivingModel"] = self.model.key
    self.assertFalse(is_built(self.model))
    self.assertIsNone(model_for_drive(self.params))
    self.assertEqual(self.params["DrivingModel"], self.model.key)  # still chosen, built again when parked
    self.assertIs(work_to_do(self.params), self.model)

    self.mark_built()
    self.assertIs(model_for_drive(self.params), self.model)
    self.assertIsNone(work_to_do(self.params))

  def test_build_again_after_an_update(self):
    for change in ({"tinygrad": "b" * 40}, {"version": 0}, {"sha256": "0" * 64}):
      self.mark_built(**change)
      self.assertFalse(is_built(self.model), change)
    (self.model.folder / "built.json").write_text("{")
    self.assertFalse(is_built(self.model))
    with patch.object(model_list, "tinygrad_commit", lambda: ""):
      self.mark_built()
      self.assertFalse(is_built(self.model))

  def test_a_crash_goes_back_to_commas_model(self):
    self.params["DrivingModel"] = self.model.key
    self.mark_built()
    self.assertIs(model_for_drive(self.params), self.model)
    # modeld did not end normally, and the manager starts it again
    self.assertIsNone(model_for_drive(self.params))
    self.assertNotIn("DrivingModel", self.params)
    self.assertEqual(self.params["DrivingModelStatus"]["state"], "failed")
    self.assertIsNone(model_for_drive(self.params))
    self.assertIsNone(work_to_do(self.params))

  def test_a_normal_stop_keeps_the_model(self):
    self.params["DrivingModel"] = self.model.key
    self.mark_built()
    for _ in range(3):
      self.assertIs(model_for_drive(self.params), self.model)
      self.params.remove("DrivingModelStarted")  # modeld does this when the manager stops it

  def test_task_from_the_menu(self):
    other = MODELS["sharp"]
    self.params["DrivingModelTask"] = other.key
    self.assertIs(work_to_do(self.params), other)
    self.assertIsNone(model_for_drive(self.params))


class TestModelBuilder(TestModelList):
  def test_download_checks_the_file(self):
    data = b"model" * 1000
    good = model_list.DrivingModel("test", "Test", "x", "x", "x", hashlib.sha256(data).hexdigest(), len(data), "a/b")
    progress: list[int] = []
    with patch.object(model_builder.requests, "get", return_value=FakeResponse(data)) as get:
      model_builder.download(good, progress.append)
      self.assertEqual(good.onnx.read_bytes(), data)
      self.assertEqual(progress[-1], 100)
      model_builder.download(good, progress.append)  # already there
      self.assertEqual(get.call_count, 1)

    for wrong in (data[:-1] + b"x", data[:-10], data + b"more"):
      good.onnx.unlink(missing_ok=True)
      with patch.object(model_builder.requests, "get", return_value=FakeResponse(wrong)), self.assertRaises(model_builder.ModelError):
        model_builder.download(good, progress.append)
      self.assertFalse(good.onnx.exists())
      self.assertFalse((good.folder / "download.part").exists())

  def test_download_resumes(self):
    data = bytes(range(256)) * 100
    model = model_list.DrivingModel("test", "Test", "x", "x", "x", hashlib.sha256(data).hexdigest(), len(data), "a/b")
    model.folder.mkdir(parents=True)
    (model.folder / "download.part").write_bytes(data[:1000])
    with patch.object(model_builder.requests, "get", return_value=FakeResponse(data[1000:], 206)) as get:
      model_builder.download(model, lambda _: None)
    self.assertEqual(get.call_args.kwargs["headers"], {"Range": "bytes=1000-"})
    self.assertEqual(model.onnx.read_bytes(), data)

  def test_no_space(self):
    with patch.object(model_builder.shutil, "disk_usage", return_value=SimpleNamespace(free=10)), self.assertRaisesRegex(model_builder.ModelError, "storage"):
      model_builder.download(self.model, lambda _: None)

  def run_work(self, download=None, build=None):
    with patch.object(model_builder, "download", download or (lambda *a: None)), \
         patch.object(model_builder, "build", build or (lambda model, progress: self.mark_built(model))):
      model_builder.work(self.params, self.model)

  def test_work_picks_the_model_when_it_is_ready(self):
    self.params["DrivingModelTask"] = self.model.key
    self.run_work()
    self.assertEqual(self.params, {"DrivingModel": self.model.key})

  def test_failed_work_keeps_the_old_choice(self):
    self.params.update(DrivingModel="sharp", DrivingModelTask=self.model.key)

    def fail(*args):
      raise model_builder.ModelError("too slow for this device")
    self.run_work(build=fail)
    self.assertEqual(self.params["DrivingModel"], "sharp")
    self.assertNotIn("DrivingModelTask", self.params)
    self.assertEqual(self.params["DrivingModelStatus"], {"key": self.model.key, "state": "failed", "text": "too slow for this device"})

  def test_failed_rebuild_goes_back_to_commas_model(self):
    self.params["DrivingModel"] = self.model.key

    def fail(*args):
      raise OSError("disk")
    self.run_work(build=fail)
    self.assertNotIn("DrivingModel", self.params)
    self.assertEqual(self.params["DrivingModelStatus"]["text"], "build failed")
    self.assertIsNone(work_to_do(self.params))

  def test_rebuild_does_not_change_the_choice(self):
    self.params["DrivingModel"] = self.model.key
    self.run_work()
    self.assertEqual(self.params, {"DrivingModel": self.model.key})

  def test_build_rejects_a_slow_model(self):
    self.model.folder.mkdir(parents=True)
    fast = "".join(f"  [{i}/5] 37.5 ms\n" for i in range(5))
    slow = fast.replace("37.5", "46.0")

    def compiler(text):
      def run(args, folder, tick):
        Path(args[-1] if "--output" in args else args[2]).write_bytes(b"pkl")
        return text
      return run
    with patch.object(model_builder, "run_compiler", compiler(slow)), self.assertRaisesRegex(model_builder.ModelError, "too slow"):
      model_builder.build(self.model, lambda _: None)
    self.assertFalse(is_built(self.model))
    self.assertFalse((self.model.folder / "driving_tinygrad.pkl").exists())

    with patch.object(model_builder, "run_compiler", compiler(fast)):
      model_builder.build(self.model, lambda _: None)
    self.assertTrue(is_built(self.model))
    self.assertEqual(sorted(p.name for p in self.model.folder.glob("*.pkl")),
                     ["driving_tinygrad.pkl", "light_warp_1344x760_tinygrad.pkl", "light_warp_1928x1208_tinygrad.pkl"])


if __name__ == "__main__":
  unittest.main()

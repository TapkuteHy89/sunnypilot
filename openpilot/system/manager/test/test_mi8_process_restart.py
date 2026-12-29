import signal
import unittest
from unittest.mock import patch

import openpilot.system.manager.process as process_module


class DeadProcess:
  exitcode = -signal.SIGABRT
  pid = 58804

  @staticmethod
  def is_alive() -> bool:
    return False


class ReplacementProcess:
  def __init__(self, **kwargs):
    self.kwargs = kwargs
    self.exitcode = None
    self.pid = 25259
    self.started = False

  def start(self) -> None:
    self.started = True


class TestMi8ProcessRestart(unittest.TestCase):
  @patch.object(process_module, "Process", ReplacementProcess)
  def test_python_process_restarts_completed_child(self):
    managed = process_module.PythonProcess("mapd_manager", "openpilot.sunnypilot.mapd.mapd_manager", lambda *_: True)
    crashed = DeadProcess()
    managed.proc = crashed

    managed.start()

    self.assertIsNot(managed.proc, crashed)
    self.assertIsInstance(managed.proc, ReplacementProcess)
    self.assertTrue(managed.proc.started)
    self.assertEqual(managed.proc.kwargs["name"], "mapd_manager")

  @patch.object(process_module, "Process", ReplacementProcess)
  def test_python_process_keeps_live_child(self):
    managed = process_module.PythonProcess("mapd_manager", "openpilot.sunnypilot.mapd.mapd_manager", lambda *_: True)
    live = ReplacementProcess()
    live.start()
    managed.proc = live

    managed.start()

    self.assertIs(managed.proc, live)

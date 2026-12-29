"""
Carrot web server composition root.

Wires the aiohttp Application together:
- request log middleware
- startup/cleanup hooks (broker, hubs, heartbeat, malloc trim)
- feature route registration
- static asset fallback
"""
from __future__ import annotations

import asyncio
import ipaddress
import os
import time
import traceback

from aiohttp import ClientSession, web

from openpilot.cereal import messaging

from ..realtime.transports import CameraWsHub, RawWsHub
from . import features
from .config import WEB_DIR
from .live_runtime.broker import RealtimeBroker
from .services.git_status import git_status_loop
from .services.heartbeat import heartbeat_loop
from .services.params import HAS_PARAMS

VISION_DIAG_UPLOAD_MAX_BYTES = 16 * 1024 * 1024
LAN_ALLOWED_PATHS = frozenset({"/ws/vehicle"})


# ===== request log middleware =====
@web.middleware
async def log_mw(request, handler):
  ua = request.headers.get("User-Agent", "")
  ip = request.remote
  t0 = time.time()
  try:
    resp = await handler(request)
    return resp
  finally:
    #dt = (time.time() - t0) * 1000
    #print(f"[REQ] {ip} {request.method} {request.path_qs} {dt:.1f}ms UA={ua[:80]}")
    pass


def remote_path_allowed(remote: str | None, path: str) -> bool:
  try:
    if remote is not None and ipaddress.ip_address(remote).is_loopback:
      return True
  except ValueError:
    pass
  return path in LAN_ALLOWED_PATHS


@web.middleware
async def lan_guard_mw(request, handler):
  if not remote_path_allowed(request.remote, request.path):
    raise web.HTTPForbidden(text="remote access is limited to the vehicle stream")
  return await handler(request)


def _do_gc_and_trim() -> None:
  """gc.collect + malloc_trim — runs in thread pool (GIL acquired there)."""
  import gc as _gc
  _gc.collect()
  try:
    import ctypes
    libc = ctypes.CDLL("libc.so.6")
    libc.malloc_trim(0)
  except Exception:
    pass


async def _malloc_trim_loop():
  """Periodic gc + malloc_trim to reclaim leaked objects and return C heap.
  Runs via to_thread so the event loop is never blocked."""
  while True:
    await asyncio.sleep(30.0)
    await asyncio.to_thread(_do_gc_and_trim)


async def on_startup(app: web.Application) -> None:
  app["http"] = ClientSession()
  app["hb_last"] = {"ok": None, "msg": "not yet", "ts": 0}
  # Eager broker creation — single SubMaster via RealtimeBroker
  try:
    broker = RealtimeBroker(repo_flavor="c3")
    app["realtime_broker"] = broker
    app["realtime_broker_error"] = None
  except Exception as exc:
    app["realtime_broker"] = None
    app["realtime_broker_error"] = str(exc)
  # Serializes broker.poll() across concurrent /api/live_runtime requests.
  # SubMaster (msgq) is not thread-safe, so two parallel polls can crash it
  # and take the whole server down.
  app["realtime_broker_poll_lock"] = asyncio.Lock()
  app["realtime_camera_hub"] = CameraWsHub(messaging)
  app["realtime_raw_hub"] = RawWsHub(messaging)
  # The legacy heartbeat publishes the device IP to a third-party endpoint.
  # Keep it opt-in; the local web UI does not need it.
  if HAS_PARAMS and os.environ.get("CARROT_HEARTBEAT_ENABLED") == "1":
    app["hb_task"] = asyncio.create_task(heartbeat_loop(app))
  app["git_status_task"] = asyncio.create_task(git_status_loop())
  asyncio.create_task(_malloc_trim_loop())


async def on_cleanup(app: web.Application) -> None:
  realtime_camera_hub = app.get("realtime_camera_hub")
  if realtime_camera_hub is not None:
    try:
      await realtime_camera_hub.stop_all()
    except Exception:
      traceback.print_exc()

  realtime_raw_hub = app.get("realtime_raw_hub")
  if realtime_raw_hub is not None:
    try:
      await realtime_raw_hub.stop_all()
    except Exception:
      traceback.print_exc()

  t = app.get("hb_task")
  if t:
    t.cancel()
    try:
      await t
    except asyncio.CancelledError:
      pass
    except Exception:
      pass

  git_status_task = app.get("git_status_task")
  if git_status_task:
    git_status_task.cancel()
    try:
      await git_status_task
    except asyncio.CancelledError:
      pass
    except Exception:
      pass

  sess = app.get("http")
  if sess:
    await sess.close()


def make_app() -> web.Application:
  app = web.Application(middlewares=[lan_guard_mw, log_mw], client_max_size=VISION_DIAG_UPLOAD_MAX_BYTES)
  app.on_startup.append(on_startup)
  app.on_cleanup.append(on_cleanup)

  features.register_all(app)

  # foldered static assets — must come after explicit routes so /api/...,
  # /ws/..., /download/... win the match.
  app.router.add_static("/", str(WEB_DIR), show_index=True)
  return app

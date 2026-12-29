import asyncio
import json
import time

from aiohttp import WSMsgType, web
from openpilot.cereal import messaging

from openpilot.selfdrive.carrot.realtime.raw_protocol import build_raw_hello, build_raw_multiplex_hello
from openpilot.selfdrive.carrot.realtime.transports import CameraWsHub, RawWsHub
from openpilot.selfdrive.carrot.server.live_runtime.normalize import to_transport_safe
from openpilot.selfdrive.carrot.server.live_runtime.snapshot import build_selected_service_payloads


_VEHICLE_SERVICES = (
  "carState", "modelV2", "radarState", "controlsState", "selfdriveState",
  "deviceState", "gpsLocationExternal", "carrotMan",
)


def build_vehicle_snapshot(snapshot: dict, age_ms: int | None = None) -> dict:
  services = snapshot.get("services") if isinstance(snapshot, dict) else {}
  if not isinstance(services, dict):
    services = {}
  return {
    "ok": True,
    "timestampMs": time.time_ns() // 1_000_000,
    "snapshotAgeMs": age_ms,
    "services": {name: services[name] for name in _VEHICLE_SERVICES if isinstance(services.get(name), dict)},
  }


async def ws_vehicle(request: web.Request) -> web.WebSocketResponse:
  """Send schema-stable JSON decoded with openpilot's official cereal bindings."""
  sm = request.app.get("vehicle_submaster")
  if sm is None:
    sm = messaging.SubMaster(list(_VEHICLE_SERVICES))
    request.app["vehicle_submaster"] = sm
  lock = request.app.get("vehicle_submaster_lock")
  if lock is None:
    lock = asyncio.Lock()
    request.app["vehicle_submaster_lock"] = lock

  ws = web.WebSocketResponse(heartbeat=20, max_msg_size=2 * 1024 * 1024, compress=False)
  await ws.prepare(request)
  try:
    while not ws.closed:
      try:
        async with lock:
          await asyncio.to_thread(sm.update, 0)
          services = build_selected_service_payloads(sm, _VEHICLE_SERVICES)
        payload = build_vehicle_snapshot({"services": services}, 0)
        await ws.send_str(json.dumps(to_transport_safe(payload), separators=(",", ":"), ensure_ascii=False))
      except (ConnectionResetError, RuntimeError):
        break

      try:
        msg = await ws.receive(timeout=0.1)
        if msg.type in (WSMsgType.CLOSE, WSMsgType.CLOSING, WSMsgType.ERROR):
          break
      except TimeoutError:
        pass
  finally:
    if not ws.closed:
      await ws.close()
  return ws


async def ws_raw(request: web.Request) -> web.WebSocketResponse:
  service = (request.match_info.get("service") or "").strip()
  hub: RawWsHub | None = request.app.get("realtime_raw_hub")
  if hub is None:
    raise web.HTTPServiceUnavailable(text="realtime raw hub unavailable")
  if not service or not hub.is_allowed_service(service):
    raise web.HTTPNotFound(text=f"unknown raw service: {service}")

  ws = web.WebSocketResponse(heartbeat=20, max_msg_size=8 * 1024 * 1024, compress=False)
  await ws.prepare(request)
  await ws.send_str(json.dumps(build_raw_hello(service=service), separators=(",", ":")))
  await hub.register(service, ws)
  try:
    async for msg in ws:
      if msg.type in (WSMsgType.CLOSE, WSMsgType.CLOSING, WSMsgType.ERROR):
        break
  finally:
    await hub.unregister_client(ws)

  return ws


async def ws_raw_multiplex(request: web.Request) -> web.WebSocketResponse:
  hub: RawWsHub | None = request.app.get("realtime_raw_hub")
  if hub is None:
    raise web.HTTPServiceUnavailable(text="realtime raw hub unavailable")

  services_param = request.query.get("services", "")
  services = [service.strip() for service in services_param.split(",") if service.strip()]
  if not services:
    raise web.HTTPBadRequest(text="missing raw services")
  invalid = [service for service in services if not hub.is_allowed_service(service)]
  if invalid:
    raise web.HTTPNotFound(text=f"unknown raw services: {','.join(invalid)}")

  ws = web.WebSocketResponse(heartbeat=20, max_msg_size=8 * 1024 * 1024, compress=False)
  await ws.prepare(request)
  await ws.send_str(json.dumps(build_raw_multiplex_hello(services=services), separators=(",", ":")))
  await hub.register_many(services, ws)
  try:
    async for msg in ws:
      if msg.type in (WSMsgType.CLOSE, WSMsgType.CLOSING, WSMsgType.ERROR):
        break
  finally:
    await hub.unregister_client(ws)

  return ws


async def ws_camera(request: web.Request) -> web.WebSocketResponse:
  hub: CameraWsHub | None = request.app.get("realtime_camera_hub")
  if hub is None:
    raise web.HTTPServiceUnavailable(text="realtime camera hub unavailable")
  return await hub.ws_camera(request)


async def camera_status(request: web.Request) -> web.Response:
  hub: CameraWsHub | None = request.app.get("realtime_camera_hub")
  if hub is None:
    raise web.HTTPServiceUnavailable(text="realtime camera hub unavailable")
  return web.json_response({"ok": True, **hub.status()})


def register(app: web.Application) -> None:
  app.router.add_get("/ws/vehicle", ws_vehicle)
  app.router.add_get("/ws/raw_multiplex", ws_raw_multiplex)
  app.router.add_get("/ws/raw/{service}", ws_raw)
  app.router.add_get("/ws/camera/{camera}", ws_camera)
  app.router.add_get("/api/camera/status", camera_status)

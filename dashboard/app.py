"""Browser backend for the RC10 lab.

The page talks only to this process. Robot motion, cameras and the AMP trace come
from the existing bridge and the agent control server. Live cube poses are added
only to this lab view. The agent routes do not receive them.
"""
import asyncio
import json
import os
import time
import urllib.error
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

from fastapi import Body, FastAPI, HTTPException, WebSocket, WebSocketDisconnect

from perception_view import perception_view
from sessions import Library
from fastapi.responses import FileResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from starlette.responses import Response

BRIDGE = os.environ.get("BRIDGE_URL", "http://127.0.0.1:8710").rstrip("/")
AGENT = os.environ.get("AGENT_URL", "http://127.0.0.1:8720").rstrip("/")
SRC = Path(os.environ.get("RC10_SRC", "/ws/src"))
WORLD = Path(os.environ.get("WORLD_SDF", "/ws/src/rc10_simulation/worlds/workcell.sdf"))
STATIC = Path(__file__).resolve().parent / "static"
LIBRARY = Library(os.environ.get("ARTIFACTS", "/ws/artifacts"))
SKIP = {"camera", "wrist_camera", "j1_camera"}

app = FastAPI()


def control_key():
    path = Path(os.environ.get("RC10_CONTROL_KEY_FILE", "/run/rc10-control/key"))
    return path.read_text().strip()


def fetch(url, method="GET", body=None, timeout=8, headers=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(url, data=data, method=method)
    if url.startswith(BRIDGE + "/") and url != BRIDGE + "/health":
        req.add_header("Authorization", "Bearer " + control_key())
    for key, value in (headers or {}).items():
        req.add_header(key, value)
    if data is not None:
        req.add_header("Content-Type", "application/json")
    try:
        with urllib.request.urlopen(req, timeout=timeout) as response:
            payload = response.read()
            return response.status, response.headers.get("Content-Type", ""), payload
    except urllib.error.HTTPError as exc:
        return exc.code, exc.headers.get("Content-Type", ""), exc.read()
    except Exception as exc:
        raise HTTPException(status_code=502, detail=f"{url} unreachable: {exc}") from None


def fetch_json(url, method="GET", body=None, timeout=8, headers=None):
    code, _kind, payload = fetch(url, method, body, timeout, headers)
    try:
        parsed = json.loads(payload.decode() or "{}")
    except json.JSONDecodeError:
        parsed = {"message": payload.decode(errors="replace")[:240]}
    if code >= 400:
        raise HTTPException(status_code=code, detail=parsed.get("message") or parsed)
    return parsed


def world_boxes():
    if not WORLD.is_file():
        return []
    root = ET.parse(WORLD).getroot()
    boxes = []
    for model in root.findall("./world/model"):
        name = model.get("name") or ""
        if name in SKIP:
            continue
        pose = [float(v) for v in (model.findtext("pose") or "0 0 0 0 0 0").split()[:6]]
        for visual in model.findall("./link/visual"):
            size_text = visual.findtext("./geometry/box/size")
            if not size_text:
                continue
            size = [float(v) for v in size_text.split()[:3]]
            color_text = visual.findtext("./material/ambient") or "0.5 0.5 0.5 1"
            color = [float(v) for v in color_text.split()[:3]]
            boxes.append({
                "name": name, "source": "world-file",
                "pose": pose, "size": size, "color": color,
            })
    return boxes


@app.get("/api/health")
def health():
    out = {"ok": True, "bridge": None, "agent": None}
    try:
        out["bridge"] = fetch_json(BRIDGE + "/health", timeout=2)
    except HTTPException as exc:
        out["ok"] = False
        out["bridge"] = {"ok": False, "message": str(exc.detail)}
    try:
        out["agent"] = fetch_json(AGENT + "/health", timeout=2)
    except HTTPException as exc:
        out["ok"] = False
        out["agent"] = {"ok": False, "message": str(exc.detail)}
    return out


@app.get("/api/robot/description")
def description():
    code, kind, payload = fetch(BRIDGE + "/api/dashboard/description", timeout=60)
    if code >= 400:
        raise HTTPException(status_code=code, detail=payload.decode(errors="replace")[:240])
    return Response(payload, media_type="application/xml")


@app.get("/api/robot/state")
def state():
    return fetch_json(BRIDGE + "/api/dashboard/telemetry", timeout=3)


@app.get("/api/scene")
def scene():
    moveit = fetch_json(BRIDGE + "/api/dashboard/scene", timeout=8)
    moveit["world_file"] = world_boxes()
    moveit["world_file_note"] = "Cube poses are live. The table and bin stay where the world file put them."
    return moveit


@app.get("/api/cloud")
def cloud():
    return fetch_json(BRIDGE + "/api/dashboard/cloud?stride=16", timeout=20)


@app.get("/api/perception")
def perception():
    """PerceptionState for the page. Missing or refused payloads stay absent.

    World-file cubes and live simulator poses are not copied in here.
    """
    try:
        payload = fetch_json(BRIDGE + "/api/dashboard/perception", timeout=2)
    except HTTPException:
        payload = None
    return perception_view(payload)


@app.get("/api/cameras")
def cameras():
    state_payload = fetch_json(BRIDGE + "/api/dashboard/telemetry", timeout=3)
    return {"cameras": state_payload.get("cameras") or {}, "highlight": state_payload.get("highlight")}


@app.get("/api/cameras/{name}/stream")
def camera_stream(name: str, kind: str = "rgb"):
    if name not in {"wrist", "j1_mount", "scene"} or kind not in {"rgb", "depth"}:
        raise HTTPException(status_code=404, detail="unknown camera")
    url = f"{BRIDGE}/api/dashboard/stream/{name}?kind={kind}"

    def chunks():
        req = urllib.request.Request(url)
        req.add_header("Authorization", "Bearer " + control_key())
        with urllib.request.urlopen(req, timeout=10) as response:
            while True:
                block = response.read(65536)
                if not block:
                    break
                yield block

    return StreamingResponse(chunks(), media_type="multipart/x-mixed-replace; boundary=frame")


@app.get("/api/tasks/active")
def active_task():
    return fetch_json(AGENT + "/tasks/active", timeout=3)


@app.get("/api/tasks/{task_id}")
def task(task_id: str):
    return fetch_json(AGENT + f"/tasks/{task_id}", timeout=3)


@app.get("/api/tasks/{task_id}/events")
def events(task_id: str, after: int = 0):
    return fetch_json(AGENT + f"/tasks/{task_id}/events?after={after}", timeout=3)


@app.get("/api/tasks/{task_id}/events/stream")
def event_stream(task_id: str):
    def gen():
        last = 0
        idle = 0
        while True:
            try:
                payload = fetch_json(AGENT + f"/tasks/{task_id}/events?after={last}", timeout=5)
                info = fetch_json(AGENT + f"/tasks/{task_id}", timeout=5)
            except HTTPException as exc:
                yield f"event: error\ndata: {json.dumps({'message': str(exc.detail)})}\n\n"
                break
            batch = payload.get("events") or []
            for event in batch:
                last = event["id"]
                yield f"id: {event['id']}\ndata: {json.dumps(event)}\n\n"
            yield f"event: task\ndata: {json.dumps(info)}\n\n"
            if info.get("status") in {"completed", "failed", "cancelled"} and not batch:
                idle += 1
                if idle > 2:
                    break
            else:
                idle = 0
            time.sleep(0.25)

    return StreamingResponse(gen(), media_type="text/event-stream")


@app.post("/api/tasks")
def create_task(body: dict = Body(...)):
    return fetch_json(AGENT + "/tasks", method="POST", body=body, timeout=10)


@app.get("/api/run-options")
def run_options():
    return fetch_json(AGENT + "/run-options", timeout=3)


@app.get("/api/benchmark")
def benchmark():
    return LIBRARY.benchmark()


@app.post("/api/tasks/{task_id}/cancel")
def cancel_task(task_id: str):
    return fetch_json(AGENT + f"/tasks/{task_id}/cancel", method="POST", body={}, timeout=15)


@app.post("/api/stop")
def stop():
    motion = {}
    try:
        motion = fetch_json(BRIDGE + "/_episode/cancel", method="POST", body={}, timeout=15)
    except HTTPException as exc:
        motion = {"ok": False, "message": str(exc.detail)}
    active = {}
    try:
        active = fetch_json(AGENT + "/tasks/active", timeout=3)
    except HTTPException as exc:
        active = {"task": None, "message": str(exc.detail)}
    task_payload = active.get("task")
    cancelled = None
    if task_payload and task_payload.get("status") not in {"completed", "failed", "cancelled"}:
        try:
            cancelled = fetch_json(AGENT + f"/tasks/{task_payload['id']}/cancel", method="POST", body={}, timeout=15)
        except HTTPException as exc:
            cancelled = {"ok": False, "message": str(exc.detail)}
    return {
        "action": "episode_cancel",
        "upstream": "/_episode/cancel",
        "motion": motion,
        "task": cancelled,
    }


@app.get("/api/tasks/{task_id}/file")
def task_file(task_id: str, path: str):
    code, kind, payload = fetch(AGENT + f"/tasks/{task_id}/file?path={urllib.request.quote(path)}", timeout=8)
    if code >= 400:
        raise HTTPException(status_code=code, detail="not found")
    return Response(payload, media_type=kind or "image/png")


@app.websocket("/ws/telemetry")
async def telemetry(socket: WebSocket):
    await socket.accept()
    try:
        while True:
            try:
                payload = await asyncio.to_thread(
                    fetch_json, BRIDGE + "/api/dashboard/telemetry", "GET", None, 3, {"X-Lab-View": "1"})
            except HTTPException as exc:
                payload = {"ok": False, "error": str(exc.detail), "stamp": time.time()}
            await socket.send_json(payload)
            await asyncio.sleep(0.066)
    except WebSocketDisconnect:
        return


def _active_id():
    try:
        payload = fetch_json(AGENT + "/tasks/active", timeout=2)
    except HTTPException:
        return None
    task_payload = payload.get("task") or {}
    return task_payload.get("id")


@app.get("/api/history")
def history():
    return {"sessions": LIBRARY.list_sessions(_active_id())}


@app.get("/api/history/{session_id}")
def history_detail(session_id: str):
    try:
        return LIBRARY.detail(session_id, _active_id())
    except KeyError:
        raise HTTPException(status_code=404, detail="not found") from None


@app.get("/api/history/{session_id}/events")
def history_events(session_id: str):
    try:
        return {"events": LIBRARY.events_for(session_id)}
    except KeyError:
        raise HTTPException(status_code=404, detail="not found") from None


@app.get("/api/history/{session_id}/sample")
def history_sample(session_id: str, t: float = 0):
    try:
        return LIBRARY.sample(session_id, max(0.0, t))
    except KeyError:
        raise HTTPException(status_code=404, detail="not found") from None


@app.get("/api/history/{session_id}/frame")
def history_frame(session_id: str, file: str):
    try:
        path = LIBRARY.frame_path(session_id, file)
    except KeyError:
        raise HTTPException(status_code=404, detail="not found") from None
    return FileResponse(path, media_type="image/jpeg", headers={"Cache-Control": "public, max-age=86400"})


@app.get("/api/history/{session_id}/image")
def history_episode_image(session_id: str, path: str):
    try:
        file_path = LIBRARY.episode_image_path(session_id, path)
    except KeyError:
        raise HTTPException(status_code=404, detail="not found") from None
    ext = file_path.suffix.lower()
    media = "image/png" if ext == ".png" else "image/webp" if ext == ".webp" else "image/jpeg"
    return FileResponse(file_path, media_type=media, headers={"Cache-Control": "public, max-age=86400"})


@app.get("/api/history/{session_id}/logs")
def history_logs(session_id: str):
    try:
        payload = LIBRARY.logs_zip(session_id)
    except KeyError:
        raise HTTPException(status_code=404, detail="not found") from None
    return Response(payload, media_type="application/zip", headers={
        "Content-Disposition": f'attachment; filename="{session_id}-agent-logs.zip"',
        "Cache-Control": "no-store",
    })


@app.get("/packages/{pkg}/{rest:path}")
def package_file(pkg: str, rest: str):
    if pkg != "rc10_description" or ".." in rest.split("/"):
        raise HTTPException(status_code=404, detail="not found")
    root = (SRC / pkg).resolve()
    path = (root / rest).resolve()
    if not str(path).startswith(str(root) + os.sep) or not path.is_file():
        raise HTTPException(status_code=404, detail="not found")
    return FileResponse(path)


class FreshStatic(StaticFiles):
    async def get_response(self, path: str, scope):
        response: Response = await super().get_response(path, scope)
        if path.endswith((".html", ".css", ".js")) or path in {"", "."}:
            response.headers["Cache-Control"] = "no-cache"
        return response


app.mount("/", FreshStatic(directory=STATIC, html=True), name="static")

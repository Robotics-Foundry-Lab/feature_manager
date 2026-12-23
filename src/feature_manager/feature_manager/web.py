"""HTTP API and static web UI for the feature manager."""

import asyncio
import base64
import json
import logging
from pathlib import Path
import threading
import time
from typing import List, Optional

from fastapi import FastAPI, HTTPException, Request
from fastapi.responses import FileResponse, JSONResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from .controller import FeatureController
from .maps import MapStore
from .reconstruction import MAX_META, MAX_UPLOAD, ReconstructionStore
from .nav_goal import ACTIVE
from .power import HostPower
from .terminal import TerminalManager
from .trajectory import clean_name, Route, TrajectoryStore

LOG = logging.getLogger('feature_manager.web')

SSE_HEADERS = {'Cache-Control': 'no-cache', 'X-Accel-Buffering': 'no'}
KEEPALIVE_S = 15.0


def _sse(data, event: str = None) -> str:
    head = f'event: {event}\n' if event else ''
    return f'{head}data: {json.dumps(data)}\n\n'


class UncachedStaticFiles(StaticFiles):
    """Make browsers revalidate (cheap via ETag), so an update never mixes old and new files."""

    async def get_response(self, path, scope):
        response = await super().get_response(path, scope)
        response.headers['Cache-Control'] = 'no-cache'
        return response


MJPEG_BOUNDARY = 'frame'
MJPEG_POLL_S = 0.03


class Query(BaseModel):
    query: str


class Threshold(BaseModel):
    threshold: float


class TerminalOpen(BaseModel):
    target: str = 'local'
    cols: int = 80
    rows: int = 24


class TerminalInput(BaseModel):
    data: str


class TerminalSize(BaseModel):
    cols: int
    rows: int


TERMINAL_INPUT_MAX = 64 * 1024


class MapSave(BaseModel):
    name: str
    overwrite: bool = False


class Pose2D(BaseModel):
    x: float
    y: float
    yaw: float


class MapLoad(BaseModel):
    pose: Optional[Pose2D] = None  # None: find the robot with the lidar


class Goal(BaseModel):
    x: float
    y: float
    yaw: float = 0.0
    frame_id: str = 'map'


class Waypoint(BaseModel):
    x: float
    y: float


class Trajectory(BaseModel):
    waypoints: List[Waypoint]
    closed: bool = False
    repeat: bool = False  # only for closed loops: drive until stopped
    frame_id: str = 'map'
    name: str = ''

    def points(self):
        return [(w.x, w.y) for w in self.waypoints]


def create_app(controller: FeatureController, web_dir: Path, nav=None,
               trajectories: TrajectoryStore = None, detection=None,
               terminals: TerminalManager = None, power: HostPower = None,
               maps: MapStore = None, map_sensors=None,
               reconstruction: ReconstructionStore = None, camera_tilt=None) -> FastAPI:
    """`nav` / `detection` / `camera_tilt` are the clients of the ROS node.

    They are None when running without ROS. `terminals` is None when the shell is turned off.
    """
    app = FastAPI(title='Feature Manager', docs_url='/api/docs', redoc_url=None)

    def feature_or_404(feature_id: str):
        feature = controller.config.find(feature_id)
        if feature is None:
            raise HTTPException(404, f'Unknown feature: {feature_id}')
        return feature

    @app.get('/api/features')
    def list_features():
        return {
            'features': [f.to_dict() for f in controller.config.features.values()],
            'status': controller.snapshot(),
            'viewer': controller.config.viewer,
            'navigation': nav.snapshot() if nav else None,
            'terminal': terminals is not None,
            'power': power is not None and power.available,
            'reconstruction': reconstruction is not None,
            'camera_tilt': camera_tilt.snapshot() if camera_tilt else None,
        }

    @app.get('/api/status')
    def status():
        return controller.snapshot()

    @app.post('/api/features/{feature_id}/{action}', status_code=202)
    async def act(feature_id: str, action: str, request: Request):
        feature = feature_or_404(feature_id)
        body = {}
        if await request.body():
            try:
                body = await request.json()
            except ValueError:
                raise HTTPException(400, 'Body must be JSON')
        try:
            controller.request(feature.id, action, body.get('options'))
        except ValueError as exc:
            raise HTTPException(400, str(exc))
        except RuntimeError as exc:
            raise HTTPException(409, str(exc))
        return {'ok': True, 'feature': feature.id, 'action': action}

    def nav_or_503():
        if nav is None:
            raise HTTPException(503, 'The feature manager runs without ROS and cannot send goals.')
        return nav

    @app.get('/api/navigation')
    def navigation():
        return nav_or_503().snapshot()

    @app.post('/api/navigation/goal', status_code=202)
    def navigation_goal(goal: Goal):
        try:
            nav_or_503().send(goal.x, goal.y, goal.yaw, goal.frame_id)
        except ValueError as exc:
            raise HTTPException(400, str(exc))
        except RuntimeError as exc:
            raise HTTPException(409, str(exc))
        return {'ok': True}

    @app.post('/api/navigation/trajectory', status_code=202)
    def navigation_trajectory(trajectory: Trajectory):
        try:
            route = Route(trajectory.points(), trajectory.closed, trajectory.repeat)
            nav_or_503().send_trajectory(route, trajectory.frame_id, trajectory.name.strip())
        except ValueError as exc:
            raise HTTPException(400, str(exc))
        except RuntimeError as exc:
            raise HTTPException(409, str(exc))
        return {'ok': True}

    def store_or_503():
        if trajectories is None:
            raise HTTPException(503, 'No trajectory store configured.')
        return trajectories

    @app.get('/api/trajectories')
    def list_trajectories():
        return {'trajectories': store_or_503().list()}

    @app.put('/api/trajectories/{name}')
    def save_trajectory(name: str, trajectory: Trajectory):
        try:
            return store_or_503().save(name, trajectory.points(), trajectory.closed,
                                       trajectory.repeat, trajectory.frame_id)
        except ValueError as exc:
            raise HTTPException(400, str(exc))

    @app.delete('/api/trajectories/{name}')
    def delete_trajectory(name: str):
        try:
            name = clean_name(name)
        except ValueError as exc:
            raise HTTPException(400, str(exc))
        if not store_or_503().delete(name):
            raise HTTPException(404, f'No trajectory named {name!r}')
        return {'ok': True}

    @app.post('/api/navigation/cancel', status_code=202)
    def navigation_cancel():
        try:
            nav_or_503().cancel()
        except RuntimeError as exc:
            raise HTTPException(409, str(exc))
        return {'ok': True}

    @app.post('/api/navigation/reset_map', status_code=202)
    def navigation_reset_map():
        viewer = controller.config.viewer
        process = viewer.get('slam_process')
        if not process:
            raise HTTPException(501, 'No slam_process in the viewer section of features.yml')
        # Never drive on a map that is being replaced
        if nav and nav.snapshot()['status'] in ACTIVE:
            nav.cancel()
        try:
            ended = controller.kill_process(viewer.get('feature', 'navigation'), process)
        except (KeyError, RuntimeError) as exc:
            raise HTTPException(409, str(exc))
        if not ended:
            raise HTTPException(409, 'SLAM is not running. Turn on Lidar SLAM + Nav2.')
        if nav:
            # Old obstacles go now; once more after the respawned SLAM published its first map
            nav.clear_costmaps()
            threading.Timer(5.0, nav.clear_costmaps).start()
        return {'ok': True}

    @app.post('/api/camera_tilt/measure', status_code=202)
    def camera_tilt_measure():
        """Set the camera angle of the robot model from the camera IMU; the result is an event."""
        if camera_tilt is None:
            raise HTTPException(503, 'The feature manager runs without ROS.')
        try:
            camera_tilt.measure()
        except RuntimeError as exc:
            raise HTTPException(409, str(exc))
        return {'ok': True}

    @app.post('/api/power/off', status_code=202)
    def power_off(request: Request):
        # Browsers send JSON cross-site only after a CORS preflight, which this server never
        # allows: without this check any web page could switch off the robot
        if request.headers.get('content-type', '').split(';')[0].strip() != 'application/json':
            raise HTTPException(415, 'Content-Type must be application/json')
        if power is None or not power.available:
            raise HTTPException(503, 'The feature manager cannot switch off the Jetson.')
        if nav and nav.snapshot()['status'] in ACTIVE:
            try:
                nav.cancel()
            except RuntimeError as exc:
                LOG.warning('Could not cancel the navigation goal before power off: %s', exc)
        try:
            power.off()
        except RuntimeError as exc:
            raise HTTPException(500, str(exc))
        return {'ok': True}

    # ------------------------------------------------------------------ stored maps

    def maps_or_503():
        if maps is None:
            raise HTTPException(503, 'No map folder configured.')
        return maps

    def slam_or_409():
        if map_sensors is None:
            raise HTTPException(503, 'The feature manager runs without ROS.')
        feature = controller.config.viewer.get('feature', 'navigation')
        status = controller.snapshot()['features'].get(feature) or {}
        if not status.get('running') or \
                (status.get('active_options') or {}).get('USE_NAVIGATION') is False:
            raise HTTPException(409, 'Start Navigation with Lidar SLAM + Nav2 first.')

    @app.get('/api/maps')
    def list_maps():
        store = maps_or_503()
        return {'maps': store.list(), 'loaded': store.loaded}

    @app.get('/api/maps/{name}/image')
    def map_image(name: str):
        try:
            path = maps_or_503().preview(name)
        except ValueError as exc:
            raise HTTPException(400, str(exc))
        return FileResponse(path, media_type='image/png', headers={'Cache-Control': 'no-cache'})

    @app.post('/api/maps', status_code=201)
    def save_map(spec: MapSave):
        store = maps_or_503()
        slam_or_409()
        try:
            if not spec.overwrite and store.exists(spec.name):
                raise HTTPException(409, f'A map named {spec.name.strip()!r} exists already.')
            return store.save(spec.name, map_sensors.occupancy())
        except ValueError as exc:
            raise HTTPException(400, str(exc))
        except RuntimeError as exc:
            raise HTTPException(409, str(exc))

    @app.post('/api/maps/{name}/load')
    def load_map(name: str, spec: MapLoad):
        """Load a map and put the robot on it.

        Without a pose the robot is found with the lidar. If it cannot be found for sure, nothing
        is loaded and the answer has loaded=false and the best guess, to be confirmed with a pose.
        """
        store = maps_or_503()
        slam_or_409()
        if nav and nav.snapshot()['status'] in ACTIVE:
            try:
                nav.cancel()   # never drive on a map that is being replaced
            except RuntimeError:
                pass
        pose = spec.pose.dict() if spec.pose else None
        try:
            if pose is None:
                match = store.locate(name, map_sensors.scan)
                if not match.ok or match.ambiguous:
                    return {'loaded': False, 'name': name, 'match': match.to_dict()}
                pose = {'x': match.x, 'y': match.y, 'yaw': match.yaw}
                result = store.load(name, pose, match)
            else:
                result = store.load(name, pose)
        except KeyError as exc:
            raise HTTPException(404, str(exc).strip("'"))
        except ValueError as exc:
            raise HTTPException(400, str(exc))
        except RuntimeError as exc:
            raise HTTPException(409, str(exc))
        if nav:
            # Obstacles of the old map go now, once more after slam_toolbox published the new one
            nav.clear_costmaps()
            threading.Timer(5.0, nav.clear_costmaps).start()
        return {'loaded': True, **result}

    @app.delete('/api/maps/{name}')
    def delete_map(name: str):
        try:
            found = maps_or_503().delete(name)
        except ValueError as exc:
            raise HTTPException(400, str(exc))
        if not found:
            raise HTTPException(404, f'No map named {name!r}')
        return {'ok': True}

    # ---------------------------------------------------------------- 3D scans

    def reconstruction_or_503():
        if reconstruction is None:
            raise HTTPException(503, 'No reconstruction folders configured.')
        return reconstruction

    def recording_now() -> bool:
        feature = controller.config.reconstruction.get('feature', 'env_reconstruction')
        return bool((controller.snapshot()['features'].get(feature) or {}).get('running'))

    @app.get('/api/reconstruction')
    def reconstruction_state():
        store = reconstruction_or_503()
        running = recording_now()
        return {'recordings': store.list_recordings(running), 'models': store.list_models(),
                'recording': running, 'disk_free': store.disk_free()}

    @app.get('/api/reconstruction/recordings/{rec_id}/files/{rel:path}')
    def recording_file(rec_id: str, rel: str):
        try:
            path = reconstruction_or_503().recording_file(rec_id, rel)
        except ValueError as exc:
            raise HTTPException(400, str(exc))
        return FileResponse(path, media_type='application/octet-stream')

    @app.delete('/api/reconstruction/recordings/{rec_id}')
    def delete_recording(rec_id: str):
        store = reconstruction_or_503()
        try:
            newest = store.list_recordings(recording_now())
            if newest and newest[0]['id'] == rec_id and newest[0]['state'] == 'recording':
                raise HTTPException(409, 'This recording is still running: stop Environment '
                                         'Reconstruction first.')
            store.delete_recording(rec_id)
        except ValueError as exc:
            raise HTTPException(400, str(exc))
        return {'ok': True}

    @app.get('/api/reconstruction/models/{name}/{file}')
    def model_file(name: str, file: str, download: bool = False):
        """download=1: as attachment named after the model, e.g. for CloudCompare."""
        try:
            path = reconstruction_or_503().model_file(name, file)
        except ValueError as exc:
            raise HTTPException(400, str(exc))
        media = {'.json': 'application/json', '.jpg': 'image/jpeg'}.get(path.suffix,
                                                                        'application/octet-stream')
        return FileResponse(path, media_type=media, headers={'Cache-Control': 'no-cache'},
                            filename=f'{path.parent.name}{path.suffix}' if download else None)

    @app.put('/api/reconstruction/models/{name}/{file}', status_code=201)
    async def upload_model_file(name: str, file: str, request: Request):
        """Raw body upload from the host pipeline (curl -T works as well)."""
        store = reconstruction_or_503()
        try:
            part = store.upload_target(name, file)
        except ValueError as exc:
            raise HTTPException(400, str(exc))
        limit = MAX_META if file == 'meta.json' else MAX_UPLOAD
        size = 0
        try:
            with open(part, 'wb') as fh:
                async for chunk in request.stream():
                    size += len(chunk)
                    if size > limit:
                        raise HTTPException(413, f'{file} is larger than {limit // 1024 ** 2} MB')
                    await asyncio.to_thread(fh.write, chunk)
            await asyncio.to_thread(store.finish_upload, part, size)
        except ValueError as exc:
            raise HTTPException(400, f'{file} is no valid JSON: {exc}')
        finally:
            part.unlink(missing_ok=True)
            try:
                part.parent.rmdir()  # only if empty: a failed first upload leaves no model behind
            except OSError:
                pass
        return {'ok': True, 'size': size}

    @app.delete('/api/reconstruction/models/{name}')
    def delete_model(name: str):
        try:
            reconstruction_or_503().delete_model(name)
        except ValueError as exc:
            raise HTTPException(400, str(exc))
        return {'ok': True}

    @app.post('/api/reconstruction/models/{name}/rename')
    def rename_model(name: str, spec: MapSave):
        try:
            reconstruction_or_503().rename_model(name, spec.name)
        except ValueError as exc:
            raise HTTPException(400, str(exc))
        except FileExistsError as exc:
            raise HTTPException(409, str(exc))
        return {'ok': True}

    @app.get('/api/reconstruction/pipeline.tar.gz')
    def pipeline_tarball():
        data = reconstruction_or_503().pipeline_tarball()
        return Response(data, media_type='application/gzip', headers={
            'Content-Disposition': 'attachment; filename="env_reconstruction_host.tar.gz"'})

    def detection_or_503():
        if detection is None:
            raise HTTPException(503, 'The feature manager runs without ROS and shows no images.')
        return detection

    @app.get('/api/detection')
    def detection_state():
        return detection_or_503().snapshot()

    @app.post('/api/detection/query')
    def detection_query(query: Query):
        try:
            return {'ok': True, 'query': detection_or_503().set_query(query.query)}
        except ValueError as exc:
            raise HTTPException(400, str(exc))

    @app.post('/api/detection/threshold')
    def detection_threshold(threshold: Threshold):
        try:
            return {'ok': True,
                    'threshold': detection_or_503().set_threshold(threshold.threshold)}
        except ValueError as exc:
            raise HTTPException(400, str(exc))

    @app.get('/api/detection/stream')
    async def detection_stream(request: Request):
        """Newest annotated frame as MJPEG, for an <img> tag. Sends only frames it has not sent."""
        view = detection_or_503()

        async def stream():
            sent = None
            while not await request.is_disconnected():
                frame, seq = view.latest()
                if frame is None or seq == sent:
                    await asyncio.sleep(MJPEG_POLL_S)
                    continue
                sent = seq
                yield (f'--{MJPEG_BOUNDARY}\r\nContent-Type: image/jpeg\r\n'
                       f'Content-Length: {len(frame)}\r\n\r\n').encode() + frame + b'\r\n'
        return StreamingResponse(
            stream(), media_type=f'multipart/x-mixed-replace; boundary={MJPEG_BOUNDARY}',
            headers=SSE_HEADERS)

    @app.get('/api/events')
    async def events(request: Request):
        async def stream():
            yield 'retry: 3000\n\n'
            last_version, last_nav, last_tilt, last_sent = None, None, None, 0.0
            while not await request.is_disconnected():
                now = time.monotonic()
                if nav and nav.version != last_nav:
                    last_nav, last_sent = nav.version, now
                    yield _sse(nav.snapshot(), 'navigation')
                if camera_tilt and camera_tilt.version != last_tilt:
                    last_tilt, last_sent = camera_tilt.version, now
                    yield _sse(camera_tilt.snapshot(), 'camera_tilt')
                if controller.version != last_version:
                    last_version, last_sent = controller.version, now
                    yield _sse(controller.snapshot(), 'status')
                elif now - last_sent > KEEPALIVE_S:
                    last_sent = now
                    yield ': keepalive\n\n'
                await asyncio.sleep(0.5)
        return StreamingResponse(stream(), media_type='text/event-stream', headers=SSE_HEADERS)

    @app.get('/api/features/{feature_id}/logs')
    def logs(feature_id: str, tail: int = 200):
        feature = feature_or_404(feature_id)
        return {'feature': feature.id, 'lines': controller.logs(feature.id, min(tail, 5000))}

    @app.get('/api/features/{feature_id}/logs/stream')
    async def logs_stream(feature_id: str, request: Request, tail: int = 200):
        feature = feature_or_404(feature_id)
        loop = asyncio.get_running_loop()
        queue: asyncio.Queue = asyncio.Queue(maxsize=5000)
        docker_stream, lines = await asyncio.to_thread(
            controller.follow_logs, feature.id, min(tail, 5000))

        def pump():
            # docker's log iterator blocks, so it runs in its own thread
            try:
                for line in lines:
                    loop.call_soon_threadsafe(queue.put_nowait, line)
            except Exception:  # noqa: B902 - stream closed or container removed
                pass
            finally:
                loop.call_soon_threadsafe(queue.put_nowait, None)

        threading.Thread(target=pump, name=f'logs-{feature.id}', daemon=True).start()

        async def stream():
            yield 'retry: 3000\n\n'
            yield _sse({'reset': True, 'exists': docker_stream is not None}, 'meta')
            try:
                while not await request.is_disconnected():
                    try:
                        line = await asyncio.wait_for(queue.get(), timeout=KEEPALIVE_S)
                    except asyncio.TimeoutError:
                        yield ': keepalive\n\n'
                        continue
                    if line is None:
                        yield _sse({'ended': True}, 'meta')
                        break
                    batch = [line]
                    while not queue.empty() and len(batch) < 500:
                        nxt = queue.get_nowait()
                        if nxt is None:
                            queue.put_nowait(None)
                            break
                        batch.append(nxt)
                    yield _sse(batch, 'lines')
            finally:
                if docker_stream is not None:
                    docker_stream.close()
        return StreamingResponse(stream(), media_type='text/event-stream', headers=SSE_HEADERS)

    # ------------------------------------------------------------------ terminal
    # Keystrokes come as JSON POSTs: browsers send those cross-site only after a CORS preflight,
    # which this server never allows, so another web page cannot type into a shell.

    def terminals_or_404():
        if terminals is None:
            raise HTTPException(404, 'The terminal is turned off (--no-terminal).')
        return terminals

    def terminal_or_404(session_id: str):
        try:
            return terminals_or_404().get(session_id)
        except KeyError as exc:
            raise HTTPException(404, str(exc).strip("'"))

    @app.get('/api/terminal')
    def terminal_list():
        manager = terminals_or_404()
        return {'sessions': manager.list(), 'targets': manager.targets()}

    @app.post('/api/terminal', status_code=201)
    def terminal_open(spec: TerminalOpen):
        try:
            return terminals_or_404().create(spec.target, spec.cols, spec.rows).to_dict()
        except ValueError as exc:
            raise HTTPException(400, str(exc))
        except RuntimeError as exc:
            raise HTTPException(409, str(exc))
        except OSError as exc:
            raise HTTPException(500, f'Could not start the shell: {exc}')

    @app.delete('/api/terminal/{session_id}')
    def terminal_close(session_id: str):
        terminal_or_404(session_id)
        terminals.remove(session_id)
        return {'ok': True}

    @app.post('/api/terminal/{session_id}/input')
    async def terminal_input(session_id: str, body: TerminalInput):
        session = terminal_or_404(session_id)
        data = body.data.encode('utf-8', errors='replace')
        if len(data) > TERMINAL_INPUT_MAX:
            raise HTTPException(413, 'Input too long, paste in smaller parts.')
        try:
            # A shell that does not read can block the write: keep it off the event loop
            await asyncio.to_thread(session.write, data)
        except (RuntimeError, OSError) as exc:
            raise HTTPException(409, str(exc))
        return {'ok': True}

    @app.post('/api/terminal/{session_id}/resize')
    def terminal_resize(session_id: str, size: TerminalSize):
        terminal_or_404(session_id).resize(size.cols, size.rows)
        return {'ok': True}

    @app.get('/api/terminal/{session_id}/stream')
    async def terminal_stream(session_id: str, request: Request, offset: int = 0):
        session = terminal_or_404(session_id)
        loop = asyncio.get_running_loop()
        changed = asyncio.Event()

        def wake():
            loop.call_soon_threadsafe(changed.set)

        async def stream():
            pos = offset
            session.add_waiter(wake)
            try:
                yield 'retry: 2000\n\n'
                while not await request.is_disconnected():
                    changed.clear()
                    data, end = session.read(pos)
                    if data:
                        # base64: the browser hands raw bytes to xterm, which joins UTF-8
                        # characters split between two reads
                        yield _sse({'offset': end,
                                    'data': base64.b64encode(data).decode('ascii')}, 'data')
                    pos = end
                    if session.exited:
                        yield _sse({'exit_code': session.exit_code}, 'exit')
                        break
                    try:
                        await asyncio.wait_for(changed.wait(), timeout=KEEPALIVE_S)
                    except asyncio.TimeoutError:
                        yield ': keepalive\n\n'
                        continue
                    await asyncio.sleep(0.01)  # gather a burst of output into one event
            finally:
                session.remove_waiter(wake)
        return StreamingResponse(stream(), media_type='text/event-stream', headers=SSE_HEADERS)

    @app.exception_handler(KeyError)
    async def key_error(_request, exc):
        return JSONResponse({'detail': str(exc)}, status_code=404)

    app.mount('/', UncachedStaticFiles(directory=str(web_dir), html=True), name='web')
    return app

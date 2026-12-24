"""Recordings of Environment Recording and the 3D models made from them.

A recording is what the env_reconstruction container writes while it runs:
  <recordings>/<id>/bag/            rosbag2 (mcap): compressed color and depth images, TF
  <recordings>/<id>/recording.json  id, start time, settings; `ended` once the bag is closed
The PC with the GPU downloads a recording over this API, builds the model with the pipeline in
env_reconstruction/host (also served here as a tarball) and uploads the result:
  <models>/<name>/meta.json         name, source recording, point count, camera path, ...
  <models>/<name>/cloud.ply         point cloud (NVBLOX dots): float x y z, uchar red green blue
  <models>/<name>/preview.jpg       optional thumbnail
  <models>/<name>/scene.json        optional: floor, walls, identified objects with 3D boxes
  <models>/<name>/points.bin        with scene.json: segment and "first seen" of every point
  <models>/<name>/photo_0012.jpg    with scene.json: photos the objects were found in ("views")
"""

import io
import json
import logging
from pathlib import Path
import re
import shutil
import tarfile
from typing import Any, Dict, List, Optional

import yaml

LOG = logging.getLogger('feature_manager.reconstruction')

CLOUD_FILE = 'cloud.ply'  # what the 3D Scans tab draws
SCENE_FILES = ('scene.json', 'points.bin')
MODEL_FILES = ('meta.json', CLOUD_FILE, 'preview.jpg', *SCENE_FILES)
PHOTO_FILE = re.compile(r'^photo_[0-9]{4}\.jpg$')
MAX_UPLOAD = 8 * 1024 ** 3
MAX_META = 16 * 1024 ** 2
RECORDING_ID = re.compile(r'^[0-9A-Za-z][0-9A-Za-z_.-]{0,80}$')
MODEL_NAME = re.compile(r'^[0-9A-Za-z][0-9A-Za-z _.()-]{0,59}$')
PIPELINE_SKIP = {'work', '__pycache__', '.cache', '.git'}


def clean_model_name(name: str) -> str:
    name = ' '.join(str(name).split())
    if not MODEL_NAME.match(name) or name.endswith('.'):
        raise ValueError('Model names have 1-60 characters: letters, digits, spaces and - _ . ( )')
    return name


def _is_model_file(file: str) -> bool:
    return file in MODEL_FILES or bool(PHOTO_FILE.fullmatch(file))


def _dir_size(path: Path) -> int:
    return sum(f.stat().st_size for f in path.rglob('*') if f.is_file())


class ReconstructionStore:
    def __init__(self, recordings: Path, models: Path, pipeline: Path):
        self.recordings = recordings
        self.models = models
        self.pipeline = pipeline

    # ------------------------------------------------------------ recordings

    def _recording_dir(self, rec_id: str) -> Path:
        if not RECORDING_ID.match(rec_id):
            raise ValueError(f'Invalid recording id {rec_id!r}')
        path = self.recordings / rec_id
        if not path.is_dir():
            raise KeyError(f'No recording {rec_id!r}')
        return path

    def list_recordings(self, recording_now: bool = False) -> List[Dict[str, Any]]:
        """recording_now: the env_reconstruction container runs, so its newest recording grows."""
        if not self.recordings.is_dir():
            return []
        dirs = sorted((d for d in self.recordings.iterdir()
                       if d.is_dir() and RECORDING_ID.match(d.name)), key=lambda d: d.name)
        by_recording: Dict[str, List[str]] = {}
        for m in self.list_models():
            by_recording.setdefault(m.get('recording'), []).append(m['name'])
        out = []
        for i, d in enumerate(dirs):
            info: Dict[str, Any] = {}
            try:
                info = json.loads((d / 'recording.json').read_text())
            except (OSError, ValueError):
                pass
            bag = d / 'bag'
            meta = self._bag_meta(bag)
            active = recording_now and i == len(dirs) - 1 and not info.get('ended')
            state = 'recording' if active else ('complete' if meta else 'incomplete')
            out.append({
                'id': d.name,
                'started': info.get('started'),
                'ended': info.get('ended'),
                'color_profile': info.get('color_profile'),
                'state': state,
                'size': _dir_size(d) if d.exists() else 0,
                'duration': meta.get('duration') if meta else None,
                'messages': meta.get('messages') if meta else {},
                'files': self.recording_files(d.name) if not active else [],
                'models': by_recording.get(d.name, []),
            })
        return list(reversed(out))

    @staticmethod
    def _bag_meta(bag: Path) -> Optional[Dict[str, Any]]:
        try:
            raw = yaml.safe_load((bag / 'metadata.yaml').read_text())
            raw = raw['rosbag2_bagfile_information']
        except (OSError, KeyError, TypeError, yaml.YAMLError):
            return None
        counts = {}
        for t in raw.get('topics_with_message_count') or []:
            counts[t['topic_metadata']['name']] = t.get('message_count', 0)
        duration = raw.get('duration', {}).get('nanoseconds', 0) / 1e9
        return {'duration': duration, 'messages': counts}

    def recording_files(self, rec_id: str) -> List[Dict[str, Any]]:
        """List the files to download for a recording, relative to its folder."""
        root = self._recording_dir(rec_id)
        return [{'path': str(f.relative_to(root)), 'size': f.stat().st_size}
                for f in sorted(root.rglob('*')) if f.is_file()]

    def recording_file(self, rec_id: str, rel: str) -> Path:
        root = self._recording_dir(rec_id).resolve()
        path = (root / rel).resolve()
        if root not in path.parents or not path.is_file():
            raise KeyError(f'No file {rel!r} in recording {rec_id!r}')
        return path

    def delete_recording(self, rec_id: str):
        shutil.rmtree(self._recording_dir(rec_id))
        LOG.info('Deleted recording %s', rec_id)

    # ------------------------------------------------------------ models

    def _model_dir(self, name: str, create: bool = False) -> Path:
        name = clean_model_name(name)
        path = self.models / name
        if create:
            path.mkdir(parents=True, exist_ok=True)
        elif not path.is_dir():
            raise KeyError(f'No model {name!r}')
        return path

    def list_models(self) -> List[Dict[str, Any]]:
        if not self.models.is_dir():
            return []
        out = []
        for d in self.models.iterdir():
            if not d.is_dir() or not MODEL_NAME.match(d.name):
                continue
            cloud = d / CLOUD_FILE
            if not cloud.is_file() or not (d / 'meta.json').is_file():
                continue  # upload not finished
            try:
                meta = json.loads((d / 'meta.json').read_text())
            except (OSError, ValueError):
                meta = {}
            # The camera path can be large: the viewer gets it from meta.json itself
            summary = {k: v for k, v in meta.items() if k not in ('cameras', 'path')}
            out.append({**summary, 'name': d.name, 'file': CLOUD_FILE,
                        'size': cloud.stat().st_size,
                        'preview': (d / 'preview.jpg').is_file(),
                        'scene': all((d / f).is_file() for f in SCENE_FILES),
                        'modified': cloud.stat().st_mtime})
        return sorted(out, key=lambda m: m['modified'], reverse=True)

    def model_file(self, name: str, file: str) -> Path:
        if not _is_model_file(file):
            raise KeyError(f'No file {file!r}')
        path = self._model_dir(name) / file
        if not path.is_file():
            raise KeyError(f'Model {name!r} has no {file}')
        return path

    def upload_target(self, name: str, file: str) -> Path:
        """Where an upload goes; written to a .part file first, see finish_upload."""
        if not _is_model_file(file):
            raise ValueError(f'Allowed files: {", ".join(MODEL_FILES)}, photo_0000.jpg')
        return self._model_dir(name, create=True) / f'.{file}.part'

    def finish_upload(self, part: Path, size: int):
        target = part.with_name(part.name[1:-len('.part')])
        if target.suffix == '.json':
            json.loads(part.read_text())  # refuse broken JSON
        part.replace(target)
        if target.name == CLOUD_FILE:
            # the old analysis belongs to the old points; a new one is uploaded after the cloud
            for old in SCENE_FILES:
                (target.parent / old).unlink(missing_ok=True)
            for old in target.parent.glob('photo_*.jpg'):
                old.unlink()
        LOG.info('Model %s: received %s (%.1f MB)', target.parent.name, target.name, size / 1e6)

    def delete_model(self, name: str):
        shutil.rmtree(self._model_dir(name))
        LOG.info('Deleted model %s', name)

    def rename_model(self, name: str, new_name: str):
        src = self._model_dir(name)
        dst = self.models / clean_model_name(new_name)
        if dst.exists():
            raise FileExistsError(f'A model named {dst.name!r} exists already')
        src.rename(dst)
        meta_path = dst / 'meta.json'
        try:
            meta = json.loads(meta_path.read_text())
            meta['name'] = dst.name
            meta_path.write_text(json.dumps(meta))
        except (OSError, ValueError):
            pass

    # ------------------------------------------------------------ pipeline

    def pipeline_tarball(self) -> bytes:
        """Pack the host pipeline (env_reconstruction/host) as .tar.gz, to set it up on a PC."""
        if not self.pipeline.is_dir():
            raise KeyError(f'Pipeline folder {self.pipeline} not found')
        buf = io.BytesIO()

        def skip(info: tarfile.TarInfo):
            parts = Path(info.name).parts
            if any(p in PIPELINE_SKIP for p in parts) or info.name.endswith('.pyc'):
                return None
            info.uid = info.gid = 0
            info.uname = info.gname = ''
            return info

        with tarfile.open(fileobj=buf, mode='w:gz') as tar:
            tar.add(self.pipeline, arcname='env_reconstruction_host', filter=skip)
        return buf.getvalue()

    def disk_free(self) -> Optional[int]:
        for path in (self.recordings, self.recordings.parent, self.recordings.parent.parent):
            try:
                return shutil.disk_usage(path).free
            except OSError:
                continue
        return None

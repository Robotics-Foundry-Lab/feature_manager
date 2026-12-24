"""Recordings and models of the 3D Scans tab (feature_manager.reconstruction)."""

import io
import json
import tarfile

import pytest

from feature_manager.reconstruction import clean_model_name, ReconstructionStore

BAG_META = """rosbag2_bagfile_information:
  duration:
    nanoseconds: 63000000000
  topics_with_message_count:
    - topic_metadata:
        name: /camera0/color/image_raw/compressed
      message_count: 944
"""


@pytest.fixture
def store(tmp_path):
    rec = tmp_path / 'recordings'
    for rec_id, closed in (('0001_20261222-100000', True), ('0002_20261222-110000', False)):
        bag = rec / rec_id / 'bag'
        bag.mkdir(parents=True)
        (bag / 'bag_0.mcap').write_bytes(b'x' * 100)
        (rec / rec_id / 'recording.json').write_text(json.dumps({'id': rec_id}))
        if closed:
            (bag / 'metadata.yaml').write_text(BAG_META)
    pipeline = tmp_path / 'host'
    (pipeline / 'envrec').mkdir(parents=True)
    (pipeline / 'envrec' / '__main__.py').write_text('print(1)\n')
    (pipeline / 'work' / 'big').mkdir(parents=True)
    return ReconstructionStore(rec, tmp_path / 'models', pipeline)


def upload(store, name, file, data: bytes):
    part = store.upload_target(name, file)
    part.write_bytes(data)
    store.finish_upload(part, len(data))


def test_recordings_newest_first_with_state(store):
    recs = store.list_recordings(recording_now=True)
    assert [r['id'] for r in recs] == ['0002_20261222-110000', '0001_20261222-100000']
    assert recs[0]['state'] == 'recording' and recs[0]['files'] == []
    assert recs[1]['state'] == 'complete'
    assert recs[1]['duration'] == 63.0
    assert recs[1]['messages']['/camera0/color/image_raw/compressed'] == 944
    assert {f['path'] for f in recs[1]['files']} == {'bag/bag_0.mcap', 'bag/metadata.yaml',
                                                     'recording.json'}
    # without the container running, an unclosed bag is incomplete
    assert store.list_recordings(recording_now=False)[0]['state'] == 'incomplete'


def test_recording_file_stays_inside(store):
    assert store.recording_file('0001_20261222-100000', 'bag/bag_0.mcap').name == 'bag_0.mcap'
    with pytest.raises(KeyError):
        store.recording_file('0001_20261222-100000', '../0002_20261222-110000/recording.json')
    with pytest.raises(ValueError):
        store.recording_file('../x', 'recording.json')


def test_model_upload_lists_only_complete_models(store):
    upload(store, 'Kitchen', 'cloud.ply', b'ply')
    assert store.list_models() == []  # no meta.json yet
    upload(store, 'Kitchen', 'meta.json', json.dumps({'recording': '0001_20261222-100000',
                                                      'points': 5, 'path': [[0] * 6]}).encode())
    models = store.list_models()
    assert [m['name'] for m in models] == ['Kitchen']
    assert models[0]['file'] == 'cloud.ply' and models[0]['size'] == 3
    assert 'path' not in models[0]
    assert store.list_recordings()[1]['models'] == ['Kitchen']
    # a newer upload replaces the old file
    upload(store, 'Kitchen', 'cloud.ply', b'newer')
    assert [m['size'] for m in store.list_models()] == [5]


def test_scene_analysis_belongs_to_its_cloud(store):
    upload(store, 'Kitchen', 'cloud.ply', b'ply')
    upload(store, 'Kitchen', 'meta.json', b'{}')
    assert store.list_models()[0]['scene'] is False
    upload(store, 'Kitchen', 'scene.json', b'{}')
    upload(store, 'Kitchen', 'points.bin', b'1234')
    assert store.list_models()[0]['scene'] is True
    upload(store, 'Kitchen', 'cloud.ply', b'other points')
    assert store.list_models()[0]['scene'] is False


def test_photos_of_objects(store):
    upload(store, 'Kitchen', 'cloud.ply', b'ply')
    upload(store, 'Kitchen', 'photo_0012.jpg', b'jpeg')
    assert store.model_file('Kitchen', 'photo_0012.jpg').read_bytes() == b'jpeg'
    for bad in ('photo_12.jpg', 'photo_0012.jpg.sh', 'photo_0012.jpg\n', '../photo_0012.jpg'):
        with pytest.raises(ValueError):
            store.upload_target('Kitchen', bad)
        with pytest.raises(KeyError):
            store.model_file('Kitchen', bad)
    upload(store, 'Kitchen', 'cloud.ply', b'other points')  # the photos belong to the old analysis
    with pytest.raises(KeyError):
        store.model_file('Kitchen', 'photo_0012.jpg')


def test_model_upload_refuses_bad_input(store):
    with pytest.raises(ValueError):
        store.upload_target('Kitchen', 'run.sh')
    with pytest.raises(ValueError):
        store.upload_target('../etc', 'meta.json')
    part = store.upload_target('Kitchen', 'meta.json')
    part.write_text('{broken')
    with pytest.raises(ValueError):
        store.finish_upload(part, 7)
    assert not (store.models / 'Kitchen' / 'meta.json').exists()


def test_rename_and_delete_model(store):
    upload(store, 'Kitchen', 'cloud.ply', b'ply')
    upload(store, 'Kitchen', 'meta.json', b'{"name": "Kitchen"}')
    store.rename_model('Kitchen', 'Living room')
    assert [m['name'] for m in store.list_models()] == ['Living room']
    meta = json.loads((store.models / 'Living room' / 'meta.json').read_text())
    assert meta['name'] == 'Living room'
    store.delete_model('Living room')
    assert store.list_models() == []


def test_pipeline_tarball_skips_work(store):
    names = tarfile.open(fileobj=io.BytesIO(store.pipeline_tarball())).getnames()
    assert 'env_reconstruction_host/envrec/__main__.py' in names
    assert not any('work' in n for n in names)


def test_model_names():
    assert clean_model_name('  Scan  0002 2026-12-22 ') == 'Scan 0002 2026-12-22'
    for bad in ('', '.hidden', 'a/b', 'x' * 61, 'name.'):
        with pytest.raises(ValueError):
            clean_model_name(bad)

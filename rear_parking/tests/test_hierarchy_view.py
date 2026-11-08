import json
from parking_rl.hierarchy_view import latest_model,learner_label


def complete(path):
    path.mkdir()
    for name in ['model.zip','metadata.json','config.yaml','vecnormalize.pkl']:(path/name).write_text('{}')


def test_viewer_uses_only_completed_checkpoints_and_does_not_write(tmp_path):
    complete(tmp_path/'round_001');(tmp_path/'round_002').mkdir();(tmp_path/'round_002/model.zip').write_text('incomplete')
    (tmp_path/'status.json').write_text(json.dumps(dict(phase='training',pid=999999999,resume=str(tmp_path/'round_001'))))
    before={str(p):p.read_bytes() for p in tmp_path.rglob('*') if p.is_file()}
    assert latest_model(tmp_path)==tmp_path/'round_001'
    assert not learner_label(tmp_path)['alive']
    assert before=={str(p):p.read_bytes() for p in tmp_path.rglob('*') if p.is_file()}

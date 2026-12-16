import json
from types import SimpleNamespace
import pygame
from parking_rl.manual import ManualSession,manual


def session(config,tmp_path,monkeypatch):
    monkeypatch.setenv('SDL_VIDEODRIVER','dummy')
    result=ManualSession(config,1,tmp_path/'manual.json');result.reset()
    result.env.clock=SimpleNamespace(tick=lambda fps:None)
    return result


def test_timeout_keeps_window_and_never_steps_ended_episode(config,tmp_path,monkeypatch):
    config['simulation']['horizon']=.1
    s=session(config,tmp_path,monkeypatch)
    try:
        s.advance([0,0]);assert s.reason=='timeout' and s.env.done
        clock=s.env.elapsed
        for _ in range(3):s.advance([0,1])
        assert s.env.elapsed==clock and pygame.display.get_surface() is not None
        assert len(json.loads(s.path.read_text())['steps'])==1
        s.reset();assert not s.env.done and s.reason=='running' and s.env.elapsed==0
    finally:s.env.close()


def test_success_screen_persists_and_preserves_previous_user_record(config,tmp_path,monkeypatch):
    original='{"previous_success": true}\n';path=tmp_path/'manual.json';path.write_text(original)
    s=session(config,tmp_path,monkeypatch)
    try:
        s.env.reset(seed=123,options={'state':dict(x=-1.345,gear=-1)})
        for _ in range(6):s.advance([0,0])
        assert s.reason=='success' and s.env.manual_hud['reason']=='success'
        before=s.env.elapsed;s.advance([0,1]);assert s.env.elapsed==before
        history=list((tmp_path/'manual_history').glob('*.json'))
        assert len(history)==1 and history[0].read_text()==original
    finally:s.env.close()


def test_pause_freezes_physics(config,tmp_path,monkeypatch):
    s=session(config,tmp_path,monkeypatch)
    try:
        s.paused=True;s.advance([0,1]);assert s.env.elapsed==0 and not s.steps
        s.paused=False;s.advance([0,1]);assert s.env.elapsed>0
    finally:s.env.close()


def test_event_loop_accepts_restart_then_escape_after_timeout(config,tmp_path,monkeypatch):
    monkeypatch.setenv('SDL_VIDEODRIVER','dummy');config['simulation']['horizon']=.1
    events=iter([[],[],[pygame.event.Event(pygame.KEYDOWN,key=pygame.K_r)],
                 [pygame.event.Event(pygame.KEYDOWN,key=pygame.K_ESCAPE)]])
    monkeypatch.setattr(pygame.event,'get',lambda:next(events))
    manual(config,1,tmp_path/'manual.json')
    assert json.loads((tmp_path/'manual.json').read_text())['reason']=='timeout'
    assert len(list((tmp_path/'manual_history').glob('*.json')))==1
    assert pygame.display.get_surface() is None

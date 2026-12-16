import csv
import json
from pathlib import Path
import numpy as np
import yaml
from parking_rl.env import ParkingEnv
from parking_rl.live_grid import ReplayGrid,GridWindow


def recorded_grid(config,tmp_path,count=4):
    config['simulation']['horizon']=.3;config['training']['num_envs']=count
    (tmp_path/'initial').mkdir();(tmp_path/'initial/config.yaml').write_text(yaml.safe_dump(config))
    expected=[]
    for worker in range(count):
        directory=tmp_path if worker==0 else tmp_path/'workers'/f'env_{worker:03d}'
        directory.mkdir(parents=True,exist_ok=True)
        env=ParkingEnv(config);env.reset(seed=123+worker)
        (directory/'start_states.jsonl').write_text(json.dumps(dict(step=1,env_id=worker,
            target_id=env.bay['id'],state=env.initial_state,start_kind=env.start_kind))+'\n')
        fields=['step','global_step','env_id','action_steer','action_speed','actual_speed','actual_steer','actual_gear',
            'actual_x','actual_y','actual_yaw','elapsed','gear_switches','line_contact_seconds','line_crossings','line_hit_ids','reason']
        with (directory/'reward_terms.csv').open('w') as stream:
            writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader()
            action=[worker*.05,.3 if worker%2 else -.3]
            for i in range(3):
                _,_,_,_,info=env.step(action);s=env.state
                writer.writerow(dict(step=i+1,global_step=i*count+worker+1,env_id=worker,
                    action_steer=action[0],action_speed=action[1],actual_speed=s.speed,actual_steer=s.steer,actual_gear=s.gear,
                    actual_x=s.x,actual_y=s.y,actual_yaw=s.yaw,
                    **{key:info[key] for key in ('elapsed','gear_switches','line_contact_seconds','line_crossings')},
                    line_hit_ids=json.dumps(info['line_hit_ids']),reason=info['reason']))
        expected.append(env.state.pose().copy());env.close()
    return expected


def test_four_cells_show_their_own_logged_state_without_advancing_the_simulator(config,tmp_path,monkeypatch):
    expected=recorded_grid(config,tmp_path);grid=ReplayGrid(tmp_path)
    try:
        for replay in grid.replays:
            monkeypatch.setattr(replay,'step_row',lambda row:(_ for _ in ()).throw(AssertionError('Live view must use recorded state')))
        grid.update(now=1.)
        rows=grid.snapshot();assert len(rows)==4 and all(row['ready'] for row in rows)
        for i,(replay,pose) in enumerate(zip(grid.replays,expected)):
            np.testing.assert_array_equal(replay.env.state.pose(),pose)
            assert rows[i]['env_id']==i and rows[i]['global_step']==9+i
        grid.paused=True;grid.update(now=2.)
        assert grid.snapshot()==rows
    finally:grid.close()


def test_four_recorded_episodes_replay_exact_physics(config,tmp_path):
    expected=recorded_grid(config,tmp_path);grid=ReplayGrid(tmp_path)
    try:
        grid.update(now=1.);grid.recorded();assert grid.follow==[False]*4
        for replay in grid.replays:
            for _ in range(3):replay.advance_slow()
        for replay,pose in zip(grid.replays,expected):
            np.testing.assert_allclose(replay.env.state.pose(),pose,atol=1e-10)
            assert replay.max_verified_error<1e-8
        grid.latest();grid.update(now=3.);assert grid.follow==[True]*4
    finally:grid.close()


def test_guarded_training_view_shows_p_and_replays_logged_frames_without_simulation(config,tmp_path,monkeypatch):
    config['generalization_training']={'schema':'parking_generalization_v1'}
    expected=recorded_grid(config,tmp_path)
    for worker in range(4):
        directory=tmp_path if worker==0 else tmp_path/'workers'/f'env_{worker:03d}'
        path=directory/'start_states.jsonl';start=json.loads(path.read_text());start['state']['gear']=0
        path.write_text(json.dumps(start)+'\n')
    grid=ReplayGrid(tmp_path)
    try:
        for replay in grid.replays:
            monkeypatch.setattr(replay.env,'step',lambda action:(_ for _ in ()).throw(
                AssertionError('Guarded log view must not invent actuator timing')))
        grid.update(now=1.)
        grid.recorded()
        assert all(replay.env.state.gear==0 for replay in grid.replays)
        for replay,pose in zip(grid.replays,expected):
            for _ in range(3):replay.advance_slow()
            np.testing.assert_array_equal(replay.env.state.pose(),pose)
            assert replay.logged_state_mode
    finally:grid.close()


def test_rendering_and_round_cleanup_preserve_the_shared_grid_window(config,tmp_path,monkeypatch):
    import pygame
    pygame.display.quit();monkeypatch.setenv('SDL_VIDEODRIVER','dummy')
    recorded_grid(config,tmp_path);grid=ReplayGrid(tmp_path);grid.update(now=1.)
    window=GridWindow((1280,900))
    try:
        window.draw(grid,dict(phase='training',training=True,label='TRAINING - 4 environments'))
        assert len(window.cache)==4 and pygame.display.get_surface() is window.screen
        grid.close()
        assert pygame.display.get_init() and pygame.display.get_surface() is window.screen
    finally:pygame.display.quit()


def test_eight_environments_are_all_visible(config,tmp_path,monkeypatch):
    import pygame
    pygame.display.quit();monkeypatch.setenv('SDL_VIDEODRIVER','dummy')
    expected=recorded_grid(config,tmp_path,count=8);grid=ReplayGrid(tmp_path);grid.update(now=1.)
    window=GridWindow((1600,960))
    try:
        window.draw(grid,dict(phase='training',training=True,label='TRAINING - 8 environments'))
        assert len(grid.snapshot())==8 and len(window.cache)==8
        for row,pose in zip(grid.snapshot(),expected):np.testing.assert_array_equal([row['state'][k] for k in ('x','y','yaw')],pose)
    finally:grid.close();pygame.display.quit()


def test_stage_filters_keep_live_and_recorded_workers_separate(config,tmp_path):
    recorded_grid(config,tmp_path)
    for worker,kind in enumerate(('entry_lower_middle','entry_medium_boundary_recovery','entry_parallel_aligned','entry_easy')):
        directory=tmp_path if worker==0 else tmp_path/'workers'/f'env_{worker:03d}'
        path=directory/'start_states.jsonl'
        start=json.loads(path.read_text());start['start_kind']=kind
        path.write_text(json.dumps(start)+'\n')
    grid=ReplayGrid(tmp_path)
    try:
        grid.update()
        for tier,worker in ((2,0),(3,1),(6,2),(1,3)):
            grid.tier=tier;grid.latest();grid.update()
            assert grid.visible_workers()==[worker]
            assert grid.recorded() and grid.visible_workers()==[worker]
            grid.replays[worker].advance_slow()
            assert grid.replays[worker].slow_index==1
        grid.tier=5;grid.latest();grid.update()
        assert grid.visible_workers()==[] and not grid.recorded()
        grid.tier=0;grid.latest();assert grid.visible_workers()==[0,1,2,3]
    finally:
        grid.close()

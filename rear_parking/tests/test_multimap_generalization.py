import copy
import json
import numpy as np
import pytest
from parking_rl.generalization_maps import synthetic_layout,build_catalog,digest
from parking_rl.multimap_env import MultiMapParkingEnv
from parking_rl.geometry import intersects,box
from parking_rl.model import footprint


def configured(config,tmp_path):
    c=copy.deepcopy(config);bays=copy.deepcopy(c['layout']['bays'][:3])
    for bay,key in zip(bays,['bay_15','angled_01','bay_26']):bay['id']=key;bay.pop('parking_style',None)
    bays[-1]['parking_style']='parallel';c['layout']['bays']=bays
    c['direct_ppo']=dict(target_ids=[b['id']for b in bays],training_starts=[])
    layout,bounds=synthetic_layout(c,501);c['layout']=layout;c['simulation'].update(bounds=bounds,maneuver_drivable=True,exclude_other_bays=True)
    c['generalization_training']=dict(schema='parking_generalization_v1',position_jitter_m=.1,yaw_jitter_deg=2.,park_start_probability=0.)
    c['observation']=dict(paint_rays=True,drivable_rays=True,goal_frame_features=True,control_history=True)
    c['line_rules']=dict(enabled=True,exclude_target_entrance=True)
    c['boundary_clearance_training']=dict(schema='parking_boundary_clearance_v1',target_ids=c['direct_ppo']['target_ids'],soft_margin_m=.12,penalty_rate=-.25)
    catalog=build_catalog(c,tmp_path/'maps',train_seeds=(601,),validation_seeds=(701,),test_seeds=(801,))
    c['multimap_training']=dict(catalog=str(catalog),start_stage=0)
    return c


def test_maps_have_real_geometry_variation_and_disjoint_splits(config,tmp_path):
    c=configured(config,tmp_path);catalog=json.loads(open(c['multimap_training']['catalog']).read())
    hashes=[e['layout_sha256']for e in catalog['entries']]
    assert len(hashes)==len(set(hashes))==4
    main=json.loads(open(catalog['entries'][0]['path']).read());aux=json.loads(open(catalog['entries'][1]['path']).read())
    assert main['layout']['bays'][0]['width']!=aux['layout']['bays'][0]['width']
    assert main['layout']['aisle_polygons']!=aux['layout']['aisle_polygons']


def test_training_sampler_is_reproducible_and_never_uses_validation_maps(config,tmp_path):
    c=configured(config,tmp_path);a=MultiMapParkingEnv(c);b=MultiMapParkingEnv(c);maps=[]
    try:
        for i in range(100):
            left,li=a.reset(seed=123 if i==0 else None);right,ri=b.reset(seed=123 if i==0 else None)
            np.testing.assert_array_equal(left,right);assert li['state']==ri['state']
            assert li['map_split']=='train'and not a.parking_geometry()and not a._outside()and not a._collision()
            maps.append(li['map_key'])
        assert .60<maps.count('main')/len(maps)<.90 and 'aux_0'in maps
    finally:a.close();b.close()


def test_explicit_eval_pose_and_map_are_not_randomized(config,tmp_path):
    c=configured(config,tmp_path);e=MultiMapParkingEnv(c)
    try:
        _,info=e.reset(seed=15);options=dict(state=info['state'],bay_index=0,map_key=e.current_map)
        # Locate the exact active target, rather than changing the pose's bay.
        options['bay_index']=next(i for i,b in enumerate(e.config['layout']['bays'])if b['id']==info['target_id'])
        a,ai=e.reset(seed=1,options=options);b,bi=e.reset(seed=900,options=options)
        np.testing.assert_array_equal(a,b);assert ai['state']==bi['state']==options['state']
    finally:e.close()


def test_maneuver_costs_are_training_only_and_do_not_change_vehicle_commands(config,tmp_path):
    from parking_rl.action_codec import encode
    c=configured(config,tmp_path)
    c['multimap_training']['maneuver_quality']=dict(position_tolerance_m=.18,yaw_tolerance_deg=1.,
        cycle_cost=1.,missed_stop_cost=4.,free_repeats=2)
    env=MultiMapParkingEnv(c)
    try:
        _,info=env.reset(seed=153)
        assert env.maneuver_quality is not None
        opt=dict(stage=3,state=info['state'],map_key=env.current_map,
            bay_index=next(i for i,b in enumerate(env.config['layout']['bays'])if b['id']==info['target_id']))
        action=encode(c,np.array([0.,0.],np.float32))
        _,reward,_,_,step=env.step(action)
        assert 'maneuver_cycle' in step['reward_terms']
        assert reward==pytest.approx(sum(step['reward_terms'].values()))
        env.reset(seed=153,options=opt)
        assert env.maneuver_quality is None
        assert 'maneuver_cycle' not in env.step(action)[4]['reward_terms']
    finally:env.close()


def test_successful_start_replay_uses_training_states_and_preserves_explicit_evaluation(config,tmp_path):
    import hashlib
    c=configured(config,tmp_path);source=MultiMapParkingEnv(c);bank=[]
    try:
        for i in range(40):
            _,info=source.reset(seed=900+i)
            bank.append(dict(stage=3,map_key=source.current_map,
                bay_index=next(j for j,b in enumerate(source.config['layout']['bays'])if b['id']==info['target_id']),
                start_kind='maneuver_replay',randomize_guard=True,state=info['state']))
    finally:source.close()
    path=tmp_path/'replay.json';path.write_text(json.dumps(bank))
    c['multimap_training'].update(start_stage=2,successful_start_replay=dict(path=str(path),
        sha256=hashlib.sha256(path.read_bytes()).hexdigest(),probability=.5,position_m=.01,yaw_deg=.2))
    env=MultiMapParkingEnv(c);count=0
    try:
        for i in range(50):
            _,info=env.reset(seed=1300+i)
            assert info['map_split']=='train' and not env._outside()
            count+=info['start_kind']=='maneuver_replay'
        assert count>=5
        opt=bank[0];_,info=env.reset(seed=1,options=opt)
        assert info['state']==opt['state'] and env.current_map==opt['map_key']
    finally:env.close()


def test_difficulty_change_waits_for_episode_reset_and_full_starts_are_outside(config,tmp_path):
    c=configured(config,tmp_path);e=MultiMapParkingEnv(c)
    try:
        e.reset(seed=21);before=e.training_snapshot();e.queue_curriculum_stage(3)
        assert e.curriculum_stage==0 and e.training_snapshot()['digest']==before['digest']
        e.reset();assert e.curriculum_stage==3
        assert not intersects(footprint(e.state,e.c),box(e.bay))
    finally:e.close()


def test_changed_geometry_is_rejected(config,tmp_path):
    c=configured(config,tmp_path);catalog=json.loads(open(c['multimap_training']['catalog']).read())
    with open(catalog['entries'][0]['path'],'a')as f:f.write(' ')
    with pytest.raises(ValueError,match='hash changed'):MultiMapParkingEnv(c)


def test_later_curriculum_keeps_practising_previous_stages(config,tmp_path):
    c=configured(config,tmp_path)
    c['multimap_training'].update(start_stage=1,previous_stage_replay_probability=.2)
    env=MultiMapParkingEnv(c);kinds=[]
    try:
        for i in range(100):
            _,info=env.reset(seed=77 if i==0 else None)
            kinds.append(info['start_kind'])
            assert not env.parking_geometry()
        assert 5<kinds.count('partial_finish')<40
        assert 'partial_correction'in kinds
    finally:env.close()


def test_next_stage_is_mixed_without_dropping_current_or_retention(config,tmp_path):
    c=configured(config,tmp_path)
    c['multimap_training'].update(start_stage=1,previous_stage_replay_probability=.2,next_stage_probability=.3)
    env=MultiMapParkingEnv(c);stages=[]
    try:
        for i in range(160):
            _,info=env.reset(seed=933 if i==0 else None)
            assert info['curriculum_stage']==1 and info['map_split']=='train'
            assert not env.parking_geometry()and not env._outside()and not env._collision()
            stages.append(info['sampled_curriculum_stage'])
        assert 10<stages.count(0)<55
        assert 45<stages.count(1)<110
        assert 25<stages.count(2)<80
    finally:env.close()


def test_stage_preview_does_not_change_explicit_validation_pose(config,tmp_path):
    c=configured(config,tmp_path);a=MultiMapParkingEnv(c)
    try:
        _,info=a.reset(seed=93)
        index=next(i for i,b in enumerate(a.config['layout']['bays'])if b['id']==info['target_id'])
        options=dict(state=info['state'],bay_index=index,map_key=info['map_key'],curriculum_stage=0)
        expected,_=a.reset(seed=1,options=options)
        c['multimap_training'].update(start_stage=1,previous_stage_replay_probability=0.,next_stage_probability=1.)
        b=MultiMapParkingEnv(c)
        try:
            actual,bi=b.reset(seed=1,options=options)
            np.testing.assert_array_equal(expected,actual)
            assert bi['state']==options['state']and bi['sampled_curriculum_stage']==0
        finally:b.close()
    finally:a.close()


def test_curriculum_probabilities_must_be_valid(config,tmp_path):
    c=configured(config,tmp_path)
    c['multimap_training'].update(previous_stage_replay_probability=.8,next_stage_probability=.3)
    with pytest.raises(ValueError,match='exceed one'):MultiMapParkingEnv(c)


def test_boundary_recovery_is_training_only_and_fixed_starts_keep_their_state(config,tmp_path):
    import hashlib
    c=configured(config,tmp_path)
    c['multimap_training']['start_stage']=2
    original=MultiMapParkingEnv(c)
    manifest=tmp_path/'recovery.json'
    try:
        for seed in range(300):
            obs,info=original.reset(seed=seed)
            if info['map_key']=='main' and info['parking_style']=='parallel':
                break
        else:
            pytest.fail('No parallel training episode')
        idx=next(i for i,b in enumerate(original.config['layout']['bays']) if b['id']==info['target_id'])
        row_target=info['target_id']
        row=dict(map_key='main',bay_index=idx,state=info['state'],stage=3,start_kind='parallel_boundary_recovery',randomize_guard=True)
        manifest.write_text(json.dumps([row]))
        rule=dict(starts=str(manifest),sha256=hashlib.sha256(manifest.read_bytes()).hexdigest(),probability=.9)
        c['multimap_training']['boundary_recovery']=rule
        changed=MultiMapParkingEnv(c)
        try:
            fixed=dict(row,start_kind='partial_entry')
            a,ai=original.reset(seed=20,options=fixed)
            b,bi=changed.reset(seed=20,options=fixed)
            np.testing.assert_array_equal(a,b)
            assert ai['state']==bi['state'] and bi['start_kind']=='partial_entry'
            seen=[]
            for i in range(30):
                _,info=changed.reset(seed=i)
                if info['start_kind']=='parallel_boundary_recovery':
                    assert info['map_key']=='main' and info['target_id']==row_target and info['state']!=row['state']
                    seen.append(info['state'])
            assert seen
        finally:changed.close()
    finally:original.close()


def test_entry_tiers_mix_within_stage_and_do_not_change_explicit_cases(config,tmp_path):
    c=configured(config,tmp_path)
    c['multimap_training'].update(start_stage=2,entry_mix=dict(probabilities=[.25,.55,.2]))
    env=MultiMapParkingEnv(c)
    counts=dict(entry_easy=0,entry_medium=0,entry_hard=0)
    try:
        for i in range(200):
            _,info=env.reset(seed=345 if i==0 else None)
            kind=info['start_kind']
            counts[kind]+=1
            assert info['sampled_curriculum_stage']==2 and info['map_split']=='train'
            if kind=='entry_hard':
                assert not intersects(footprint(env.state,env.c),box(env.bay))
        assert 25<counts['entry_easy']<75 and 80<counts['entry_medium']<145 and 15<counts['entry_hard']<68
        idx=next(i for i,b in enumerate(env.config['layout']['bays']) if b['id']==info['target_id'])
        fixed=dict(state=info['initial_state'],stage=3,bay_index=idx,map_key=info['map_key'])
        a,_=env.reset(seed=581,options=fixed)
        env.set_entry_mix_level(3)
        b,_=env.reset(seed=581,options=fixed)
        np.testing.assert_array_equal(a,b)
        env.map_rng=np.random.default_rng(12)
        assert .32 < sum(env._entry_tier()=='hard' for _ in range(5000))/5000 < .38
    finally:env.close()


def test_four_tier_entry_adds_an_aligned_outside_start(config,tmp_path):
    c=configured(config,tmp_path)
    c['multimap_training'].update(start_stage=2,entry_mix=dict(probabilities=[.25,.45,.20,.10]))
    env=MultiMapParkingEnv(c)
    try:
        families=set()
        for i in range(180):
            _,info=env.reset(seed=99231 if i==0 else None)
            if info['start_kind']!='entry_upper_middle':
                continue
            angle=abs((env.state.yaw-env.bay['yaw']+np.pi)%(2*np.pi)-np.pi)
            parallel=env.bay.get('parking_style')=='parallel'
            assert (6 if parallel else 12)-1e-6 <= np.rad2deg(angle) <= (24 if parallel else 30)+1e-6
            assert not intersects(footprint(env.state,env.c),box(env.bay))
            assert not env._outside() and not env._collision()
            families.add('parallel' if parallel else 'angled' if env.bay['id'].startswith('angled_') else 'ordinary')
        assert families=={'angled','ordinary','parallel'}
        for level,target in [(0,.1),(3,.25)]:
            env.set_entry_mix_level(level)
            hist=[env._entry_tier() for _ in range(5000)]
            assert abs(hist.count('hard')/5000-target)<.025
            assert abs(hist.count('upper_middle')/5000-.2)<.025
    finally:env.close()


def test_reverse_progress_applies_to_training_starts_only(config,tmp_path):
    c=configured(config,tmp_path)
    c['multimap_training'].update(start_stage=2,entry_mix=dict(probabilities=[.25,.45,.2,.1]),
        target_entry_bonus=20.,repeated_short_shift=dict(distance_m=.2,max_cost=.75),
        reverse_entry_progress=dict(start_kinds=['entry_medium','entry_upper_middle','entry_hard'],
        min_forward_m=.06,min_correction_deg=1.5,credit_clearance_m=.08,boundary_margin_m=.35,
        boundary_cost_per_m=4.,reward_per_m=3.,max_bonus=4.))
    env=MultiMapParkingEnv(c)
    try:
        for seed in range(32):
            _,start=env.reset(seed=seed)
            if start['start_kind']=='entry_medium':break
        assert env.reverse_entry is not None
        index=next(i for i,b in enumerate(env.config['layout']['bays']) if b['id']==start['target_id'])
        action=np.zeros(env.action_space.shape,dtype=env.action_space.dtype)
        _,_,_,_,info=env.step(action)
        assert 'reverse_entry_progress' in info['reward_terms']
        assert 'target_entry_progress' in info['reward_terms']
        assert info['reward_terms']['repeated_short_shift'] == 0.
        explicit=dict(stage=3,map_key=start['map_key'],bay_index=index,state=start['state'],start_kind='entry_medium')
        env.reset(seed=seed,options=explicit)
        _,_,_,_,info=env.step(action)
        assert env.reverse_entry is None and 'reverse_entry_progress' not in info['reward_terms']
        assert env.bay_entry is None and 'target_entry_progress' not in info['reward_terms']
        assert env.actuator.shift_penalty is None and 'repeated_short_shift' not in info['reward_terms']
    finally:env.close()


def test_only_consecutive_short_drive_reverse_legs_add_a_penalty():
    from parking_rl.generalization_env import RepeatedShiftPenalty
    shifts=RepeatedShiftPenalty(.2,.75)
    shifts.shift(1,4)
    shifts.shift(4,2)
    shifts.travel=.08
    shifts.shift(2,4)
    assert shifts.total_cost == 0.
    shifts.travel=.10
    shifts.shift(4,2)
    assert shifts.total_cost == pytest.approx(.375)
    shifts.travel=.2
    shifts.shift(2,4)
    shifts.shift(4,2)
    assert shifts.total_cost == pytest.approx(.375)
    shifts.shift(2,4)
    assert shifts.total_cost == pytest.approx(1.125)
    shifts.shift(4,1)
    shifts.shift(1,2)
    shifts.shift(2,4)
    shifts.shift(4,2)
    assert shifts.total_cost == pytest.approx(1.125)


def test_five_tier_sampler_uses_aligned_reverse_only_for_parallel(config, tmp_path):
    c = configured(config, tmp_path)
    c['multimap_training'].update(start_stage=2, entry_mix=dict(probabilities=[.2,.25,.3,.15,.1]))
    env = MultiMapParkingEnv(c)
    try:
        for level, (low, high) in enumerate(((0.,1.), (1.,3.), (3.,5.))):
            env.set_parallel_alignment_level(level)
            found = set()
            for i in range(180):
                _, info = env.reset(seed=20261122 if level == 0 and i == 0 else None)
                kind = info['start_kind']
                if kind == 'entry_parallel_aligned':
                    assert env.bay.get('parking_style') == 'parallel' and env.state.gear == -1
                    distance, angle = env.errors()
                    assert distance > env.sim['success_position'] and not env.aligned_start_touches_paint()
                    assert low-1e-6 <= np.degrees(angle) <= high+1e-6
                    assert not env.parking_geometry()
                    found.add('parallel')
                elif kind == 'entry_lower_middle':
                    assert env.bay.get('parking_style') != 'parallel'
                    found.add('angled' if env.bay['id'].startswith('angled_') else 'ordinary')
                if len(found) == 3:
                    break
            assert found == {'ordinary','angled','parallel'}
    finally:
        env.close()


def test_editor_changes_reach_running_medium_sampler_only(config,tmp_path,monkeypatch):
    from parking_rl.medium_start_editor import MediumEditor
    from parking_rl.medium_starts import saved_starts
    c=configured(config,tmp_path)
    store=tmp_path/'poses.json'
    c['multimap_training'].update(start_stage=2,entry_mix=dict(probabilities=[.25,.55,.2]),
                                  editable_medium_starts=str(store))
    env=MultiMapParkingEnv(c)
    editor=MediumEditor(c)
    monkeypatch.setattr(env,'_choose_map',lambda:'main')
    monkeypatch.setattr(env,'_entry_tier',lambda:'medium')
    try:
        assert not store.exists() and not editor.problem
        editor.save(whole_family=True)
        saved=saved_starts(store)
        assert 'main' in saved and not set(saved).intersection({'validation_map_0','test_map_0'})
        _,info=env.reset(seed=91)
        assert info['start_kind']=='entry_medium_manual' and info['state']==editor.state
        fixed=dict(map_key='main',bay_index=editor.index,start_kind='entry_medium',stage=3,
                   state=dict(editor.state),curriculum_stage=2)
        before,_=env.reset(seed=15,options=fixed)
        editor.move(angle=1.)
        assert not editor.problem
        editor.save()
        after,_=env.reset(seed=15,options=fixed)
        np.testing.assert_array_equal(before,after)
        _,info=env.reset(seed=92)
        assert info['state']==editor.state and info['start_kind']=='entry_medium_manual'
        previous=saved_starts(store)
        editor.move(xy=np.array([1e6,1e6]));editor.save()
        assert editor.problem and previous==saved_starts(store)
        editor.restore()
        for _ in range(3):
            _,info=env.reset()
            assert info['start_kind']=='entry_medium'
    finally:
        env.close();editor.env.close()


@pytest.mark.parametrize('edited_tier',['upper_middle','hard'])
def test_editor_accepts_partial_entry_and_keeps_tiers_separate(config,tmp_path,monkeypatch,edited_tier):
    from parking_rl.medium_start_editor import MediumEditor
    from parking_rl.medium_starts import saved_starts
    c=configured(config,tmp_path)
    c['multimap_training'].update(start_stage=2,entry_mix=dict(probabilities=[.2,.4,.25,.15]),
        editable_medium_starts=str(tmp_path/'medium.json'))
    c['multimap_training'][f'editable_{edited_tier}_starts']=str(tmp_path/f'{edited_tier}.json')
    medium=MediumEditor(c)
    edited=MediumEditor(c,edited_tier)
    env=MultiMapParkingEnv(c)
    monkeypatch.setattr(env,'_choose_map',lambda:'main')
    try:
        medium.save(whole_family=True)
        medium_rows=saved_starts(medium.store)
        assert not edited.problem
        edited.at_entrance()
        edited.move(delta=np.array([-.3,0.]))
        assert not edited.problem
        assert intersects(footprint(edited.env.state,edited.env.c),box(edited.bay))
        edited.save(whole_family=True)
        for tier,editor in [('medium',medium),(edited_tier,edited)]:
            env.map_episode_counts.clear()
            monkeypatch.setattr(env,'_entry_tier',lambda: tier)
            _,info=env.reset(seed=91)
            assert info['start_kind']==f'entry_{tier}_manual'
            assert info['target_id']==editor.bay['id'] and info['state']==editor.state
        assert set(saved_starts(edited.store)) <= set(edited.maps)
        old=saved_starts(edited.store)
        edited.move(xy=np.array([1e6,1e6]))
        assert edited.problem
        edited.save()
        assert saved_starts(edited.store)==old
        edited.restore()
        env.map_episode_counts.clear()
        _,info=env.reset(seed=92)
        assert info['start_kind']==f'entry_{edited_tier}'
        assert saved_starts(medium.store)==medium_rows
    finally:
        env.close();medium.env.close();edited.env.close()


def test_min_other_bay_start_clearance_filters_sampled_starts_only(config,tmp_path):
    c=configured(config,tmp_path)
    c['simulation']['exclude_other_bays']=True
    c['multimap_training'].update(start_stage=2,min_other_bay_start_clearance_m=0.18,
                                  entry_mix=dict(probabilities=[.2,.4,.25,.15]))
    env=MultiMapParkingEnv(c)
    try:
        for seed in range(20):
            env.reset(seed=seed)
            s=env.drivable.shapely
            body_poly=s.Polygon(footprint(env.state,env.c)).buffer(0.179)
            assert not any(body_poly.intersects(region) for _,region in env.drivable.forbidden_bays)
    finally:
        env.close()


def test_opt_in_target_weights_aisle_turn_and_mirror_diversity(config,tmp_path,monkeypatch):
    c_base=configured(config,tmp_path/'base')
    c_opt=configured(config,tmp_path/'opt')
    # 1. Exact backward compatibility when omitted
    env_a=MultiMapParkingEnv(c_base)
    env_b=MultiMapParkingEnv(copy.deepcopy(c_base))
    try:
        obs_a,info_a=env_a.reset(seed=77)
        obs_b,info_b=env_b.reset(seed=77)
        assert np.array_equal(obs_a,obs_b) and info_a['target_id']==info_b['target_id'] and info_a['state']==info_b['state']
    finally:
        env_a.close();env_b.close()

    # 2. Invalid config rejection
    bad=copy.deepcopy(c_opt)
    bad['multimap_training']['target_sampling_weights']={'bay_21':0.}
    with pytest.raises(ValueError):
        MultiMapParkingEnv(bad)
    bad2=copy.deepcopy(c_opt)
    bad2['multimap_training']['rear_recovery']=dict(probability=.2,unwind_share=.5,dock_share=.3,aisle_turn_share=.3)
    with pytest.raises(ValueError):
        MultiMapParkingEnv(bad2)

    # 3. target_sampling_weights + aisle_turn_share + mirror_goal_probability
    c4=copy.deepcopy(config);bays4=copy.deepcopy(c4['layout']['bays'][:4])
    for bay,key in zip(bays4,['bay_15','bay_21','angled_01','bay_26']):bay['id']=key;bay.pop('parking_style',None)
    bays4[-1]['parking_style']='parallel';c4['layout']['bays']=bays4
    c4['direct_ppo']=dict(target_ids=[b['id']for b in bays4],training_starts=[])
    lay4,bnds4=synthetic_layout(c4,501);c4['layout']=lay4;c4['simulation'].update(bounds=bnds4,maneuver_drivable=True,exclude_other_bays=True)
    c4['generalization_training']=dict(schema='parking_generalization_v1',position_jitter_m=.1,yaw_jitter_deg=2.,park_start_probability=0.)
    c4['observation']=dict(paint_rays=True,drivable_rays=True,goal_frame_features=True,control_history=True)
    c4['line_rules']=dict(enabled=True,exclude_target_entrance=True)
    cat4=build_catalog(c4,tmp_path/'maps4',train_seeds=(601,),validation_seeds=(701,),test_seeds=(801,))
    c4['multimap_training']=dict(
        catalog=str(cat4),
        start_stage=2,
        exclude_parallel_targets=True,
        min_other_bay_start_clearance_m=0.15,
        target_sampling_weights={'bay_21':9.0,'bay_15':1.0},
        rear_recovery=dict(probability=.5,unwind_share=.1,dock_share=.1,aisle_turn_share=.8),
        start_diversity=dict(automatic_probability=0.,exact_probability=.5,position_m=.1,yaw_deg=4.,mirror_goal_probability=1.),
    )
    env=MultiMapParkingEnv(c4)
    try:
        targets=[]
        kinds=set()
        for s in range(40):
            _,info=env.reset(seed=500+s)
            targets.append(info['target_id'])
            kinds.add(info['start_kind'])
            assert not env._collision() and not env._outside()
        assert 'rear_aisle_turn' in kinds
        assert targets.count('bay_21')>targets.count('bay_15')
        assert 'bay_26' not in targets
    finally:
        env.close()


def test_soft_bay_intrusion_is_training_only_and_bounded(config,tmp_path):
    from parking_rl.model import State
    c=configured(config,tmp_path)
    bad=copy.deepcopy(c);bad['multimap_training']['soft_bay_intrusion']=dict(max_depth_m=.9,cost_per_s=1.,depth_cost_per_m_s=1.,max_seconds=3.)
    with pytest.raises(ValueError):MultiMapParkingEnv(bad)
    c['multimap_training']['soft_bay_intrusion']=dict(max_depth_m=.3,cost_per_s=3.,depth_cost_per_m_s=20.,max_seconds=4.)
    env=MultiMapParkingEnv(c)
    try:
        _,info=env.reset(seed=11)
        assert env._soft_active()
        start=State(**info['state'])
        region=env.drivable.forbidden_bays[0][1]
        cx,cy=region.centroid.x,region.centroid.y
        # Deep intrusion (vehicle centred in another bay) is still out of bounds.
        env.state=State(cx,cy,start.yaw,gear=start.gear)
        assert env.bay_intrusion_depth()>.3 and env._outside()
        # Find the first pose along the line into the neighbour that the strict rule rejects.
        found=False
        for t in np.linspace(0.,1.,201):
            env.state=State(start.x+(cx-start.x)*t,start.y+(cy-start.y)*t,start.yaw,gear=start.gear)
            if super(MultiMapParkingEnv,env)._outside():
                d=env.bay_intrusion_depth()
                if 0.<d<=.25 and env._soft_allowed(footprint(env.state,env.c)):
                    assert not env._outside();found=True
                break
        # Explicit (evaluation) episodes keep the strict rule.
        opts=dict(state=info['state'],map_key=env.current_map,
                  bay_index=next(i for i,b in enumerate(env.config['layout']['bays']) if b['id']==info['target_id']))
        env.reset(seed=11,options=opts)
        assert not env._soft_active()
        if found:
            env.state=State(start.x+(cx-start.x)*t,start.y+(cy-start.y)*t,start.yaw,gear=start.gear)
            assert env._outside()
    finally:
        env.close()

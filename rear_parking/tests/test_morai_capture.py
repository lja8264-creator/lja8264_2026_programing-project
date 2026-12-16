from parking_rl.morai_capture import summary


def test_stationary_live_like_capture_cannot_be_treated_as_calibration():
    e=[]
    for i in range(3):
        e.extend([dict(topic='/vehicle/state',data=dict(header=dict(stamp=dict(sec=10,nanosec=i*50000000)),twist=dict(linear=dict(x=0.)))),
            dict(topic='/vehicle/parking_telemetry',data=dict(gear=4,front_steer_angle_deg_raw=-6.)),
            dict(topic='/safety/status',data=dict(longitudinal_mode='acceleration',sent_stamp_s=10.+i*.05))])
    s=summary(e)
    assert s['state_samples']==3 and s['measured_steering_samples']==3 and s['actual_send_stamps']==3
    assert not s['fit_ready']
    assert 'INSUFFICIENT_SPEED_EXCITATION' in s['fit_blockers']
    assert 'ACCELERATION_MODE_DIFFERS_FROM_PARKING_VELOCITY_MODEL' in s['fit_blockers']
    assert 'POSE_REFERENCE_NOT_CONFIRMED' in s['fit_blockers']


def test_empty_or_malformed_telemetry_never_produces_measurements():
    s=summary([dict(topic='/vehicle/parking_telemetry',data={'decode_error':True})])
    assert s['state_samples']==0 and s['measured_steering_samples']==0 and not s['fit_ready']
    assert 'NO_ACTUAL_SEND_TELEMETRY' in s['fit_blockers']


def test_probe_plan_is_low_speed_and_uses_separate_validation_commands():
    from parking_rl.morai_drive_probe import phases
    a=phases();b=phases(True)
    assert a!=b
    assert all(0<t<=4 and abs(v)<=.7 and abs(s)<=.3 and g in (2,4) for _,t,v,s,g in a+b)
    assert any(v<0 and g==2 for _,_,v,_,g in a)


def test_offline_alignment_never_applies_future_command(tmp_path):
    import json
    from parking_rl.morai_probe_analysis import aligned_samples
    events=[dict(kind='command',host_ros_ns=100000000000,data={'target_speed':.3}),
        dict(kind='command',host_ros_ns=101000000000,data={'target_speed':.7}),
        dict(kind='telemetry',data=dict(stamp_sec=100.5,gear=4,front_steer_angle_deg_raw=0.)),
        dict(kind='state',phase='test',data=dict(status=1,header=dict(stamp=dict(sec=100,nanosec=500000000)),
            pose=dict(position=dict(x=1.,y=2.),orientation=dict(x=0.,y=0.,z=0.,w=1.)),twist=dict(linear=dict(x=.2))))]
    path=tmp_path/'events.jsonl';path.write_text('\n'.join(json.dumps(e) for e in events))
    samples=aligned_samples(path)
    assert len(samples)==1 and samples[0]['command']['target_speed']==.3

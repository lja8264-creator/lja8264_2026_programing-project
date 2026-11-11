from lane_metrics import Metrics
from test_center_follow import lane


def test_detection_estimated_and_held_have_separate_denominators():
    metrics=Metrics()
    for index,status in enumerate(('detected','estimated','held','not found')):
        data=lane(stamp=1000.+index*.05);data['status']=status
        if status=='estimated':data['right']=None
        if status=='held':data['left']=data['right']=None
        if status=='not found':data['left']=data['right']=data['center']=None
        metrics.add(data,1000.+index*.05)
    report=metrics.result(1.)
    assert report['counts']['processed_frames']==4
    assert report['both_lanes_and_center_detection_percent']==25.
    assert report['estimated_center_percent']==report['held_center_percent']==25.
    assert report['longest_pair_detection_miss_frames']==3
    assert report['precision']is None and report['ground_truth_available']is False


def test_duplicate_and_stale_reports_do_not_inflate_frame_count():
    metrics=Metrics();data=lane()
    metrics.add(data,1000.);metrics.add(data,1000.)
    metrics.add(dict(status='STALE'));metrics.add(dict(status='WAITING'))
    result=metrics.result(2.)
    assert result['counts']['processed_frames']==1
    assert result['counts']['duplicate_frames']==1
    assert result['counts']['non_frame_reports']==2
    assert result['both_lanes_and_center_detection_percent']==100.


def test_no_frames_is_unmeasurable_instead_of_zero_percent():
    report=Metrics().result(2.)
    assert report['both_lanes_and_center_detection_percent']is None
    assert report['mean_processing_ms']is None


def test_late_recognition_is_distinct_from_currently_usable_recognition():
    metrics=Metrics();metrics.add(lane(),1001.)
    report=metrics.result(2.)
    assert report['both_lanes_and_center_detection_percent']==100.
    assert report['fresh_both_lanes_and_center_percent']==0.
    assert report['counts']['delayed_or_future_frame_reports']==1


def test_other_camera_and_malformed_inputs_are_not_camera1_frames():
    metrics=Metrics();data=lane();data['frame_id']='Camera-2'
    metrics.add(data);metrics.add(None)
    assert metrics.result(1.)['both_lanes_and_center_detection_percent']is None

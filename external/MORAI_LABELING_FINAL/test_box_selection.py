import ast,copy,time
from pathlib import Path
from types import SimpleNamespace
import cv2
import numpy as np
import pytest
from box_selection import boxes_overlap,keep_best_nonoverlapping


def detection(name,score,box,source='traffic'):
    return dict(class_name=name,confidence=score,box=box,source=source)


@pytest.mark.parametrize('first,second',[
    ([0,0,100,100],[90,90,190,190]), # Tiny intersection: old IoU .45 keeps both.
    ([0,0,100,100],[40,40,45,45]), # Nested small box: low IoU but same region.
    ([0,0,100,100],[0,0,100,100]),
])
def test_overlapping_classes_keep_only_highest_confidence(first,second):
    boxes=[detection('red',.7,first),detection('green',.95,second)]
    untouched=copy.deepcopy(boxes);result=keep_best_nonoverlapping(boxes)
    assert [d['class_name']for d in result]==['green']
    assert boxes==untouched


def test_distinct_objects_and_touching_edges_remain_visible():
    boxes=[detection('red',.9,[0,0,10,10]),detection('red',.8,[10,0,20,10]),detection('green',.7,[100,0,110,10])]
    assert len(keep_best_nonoverlapping(boxes))==3


def test_model_boundaries_do_not_allow_two_overlapping_boxes():
    boxes=[detection('red',.8,[0,0,10,10]),detection('speed_110',.9,[9,9,15,15],'sign')]
    result=keep_best_nonoverlapping(boxes)
    assert len(result)==1 and result[0]['class_name']=='speed_110'


def test_overlap_chain_does_not_erase_a_separate_object():
    boxes=[detection('A',.9,[0,0,10,10]),detection('B',.8,[9,0,19,10]),detection('C',.7,[18,0,28,10])]
    result=keep_best_nonoverlapping(boxes)
    assert [b['class_name']for b in result]==['A','C']
    assert not boxes_overlap(result[0]['box'],result[1]['box'])


def test_equal_confidence_is_stable_and_invalid_boxes_are_ignored():
    boxes=[detection('red',.9,[0,0,10,10]),detection('green',.9,[0,0,10,10]),
        detection('nan',float('nan'),[0,0,10,10]),detection('empty',1.,[0,0,0,1])]
    assert [d['class_name']for d in keep_best_nonoverlapping(boxes)]==['red']


def test_real_display_function_filters_both_models_before_drawing_and_publish():
    # Execute the actual rendering functions without loading YOLO, opening
    # UDP, or a GUI. This catches filtering after draw and mixed coordinates.
    source=Path(__file__).with_name('LABELING_FINAL.py');tree=ast.parse(source.read_text())
    functions=[n for n in tree.body if isinstance(n,ast.FunctionDef)and n.name in ('detect_signs','draw_detection','detect_traffic_light')]
    events=[];rectangles=[];published=[]
    def box(cls,confidence,xyxy):
        return SimpleNamespace(cls=np.array([cls]),conf=np.array([confidence]),xyxy=np.array([xyxy],float))
    def traffic_predict(**kwargs):
        events.append('traffic');assert kwargs['source'].shape==(480,640,3)
        return [SimpleNamespace(boxes=[box(0,.60,[10,10,30,30]),box(2,.93,[20,20,40,40]),box(0,.80,[200,10,220,30])])]
    def sign_predict(**kwargs):
        events.append('sign');assert kwargs['source'].shape==(1080,1920,3)
        assert not kwargs['source'].any() # Model sees the original clean image.
        return [SimpleNamespace(boxes=[box(0,.98,[65,50,125,95]),box(1,.40,[100,80,130,110])])]
    def rectangle(frame,a,b,color,width):events.append('draw');rectangles.append((a,b))
    fake_cv=SimpleNamespace(resize=cv2.resize,rectangle=rectangle,putText=lambda *a:None,FONT_HERSHEY_SIMPLEX=0)
    namespace=dict(model=SimpleNamespace(predict=traffic_predict),sign_model=SimpleNamespace(predict=sign_predict,names={0:'speed_110',1:'parking'}),
        cv2=fake_cv,CONFIDENCE=.35,DEVICE='cpu',CLASS_NAMES={0:'red',2:'green'},CLASS_COLORS={},
        sign_output=SimpleNamespace(publish=lambda *a:published.append(a)),keep_best_nonoverlapping=keep_best_nonoverlapping,
        last_print_time=0.,audit_dir=None,audit_saved_overlap=False,audit_frame_count=0,time=time)
    exec(compile(ast.Module(body=functions,type_ignores=[]),str(source),'exec'),namespace)
    namespace['detect_traffic_light'](np.zeros((1080,1920,3),np.uint8),123.)
    assert events==['traffic','sign','draw','draw']
    assert rectangles==[((65,50),(125,95)),((600,22),(660,67))]
    signs,stamp,width,height=published[0]
    assert [d['class_name']for d in signs]==['speed_110']
    assert signs[0]['box']==[65,50,125,95]and (stamp,width,height)==(123.,1920,1080)

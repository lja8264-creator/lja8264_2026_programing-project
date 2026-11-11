"""Display policy: one strongest detection for directly overlapping boxes."""
import math


def boxes_overlap(a,b):
    """Positive-area intersection; touching edges alone are not overlap."""
    return min(a[2],b[2])>max(a[0],b[0])and min(a[3],b[3])>max(a[1],b[1])


def keep_best_nonoverlapping(detections):
    """Class/model agnostic greedy suppression, in original-image pixels.

    No IoU threshold: partial overlap and nested boxes are suppressed too.
    Independent objects remain visible. Inputs are never modified.
    """
    candidates=[]
    for index,detection in enumerate(detections):
        try:
            box=list(map(float,detection['box']));confidence=float(detection['confidence'])
            if (len(box)!=4 or not all(math.isfinite(v)for v in [*box,confidence])
                    or not 0<=confidence<=1 or box[2]<=box[0]or box[3]<=box[1]):continue
        except (KeyError,TypeError,ValueError):continue
        candidates.append((index,dict(detection,box=box,confidence=confidence)))
    candidates.sort(key=lambda item:(-item[1]['confidence'],item[0]))
    kept=[]
    for _,detection in candidates:
        if not any(boxes_overlap(detection['box'],other['box'])for other in kept):kept.append(detection)
    return kept

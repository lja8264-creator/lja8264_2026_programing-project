"""Keep execution phase and curvature policy across the existing LocalPlan wire.

The explicit return variant uses the unchanged string status field. Older
executors interpret an unknown variant conservatively as a local curve. The
diagnostic execution_state stays RETURN_GLOBAL in either case.
"""

GLOBAL_RETURN_STATUS='RETURN_GLOBAL_GLOBAL_REFERENCE'


def path_status(state,path):
    if state=='RETURN_GLOBAL' and path is not None and path.get('global_follow',False):
        return GLOBAL_RETURN_STATUS
    return state


def global_reference(status):
    return status in ('FOLLOW_GLOBAL',GLOBAL_RETURN_STATUS)

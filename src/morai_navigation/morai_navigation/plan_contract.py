"""Keep execution phase and curvature policy across the existing LocalPlan wire.

The explicit return variant uses the unchanged string status field. Older
executors interpret an unknown variant conservatively as a local curve. The
diagnostic execution_state stays RETURN_GLOBAL in either case.
"""

GLOBAL_RETURN_STATUS='RETURN_GLOBAL_GLOBAL_REFERENCE'
BRAKING_PREFIX_SUFFIX=':BRAKING_PREFIX'
CLOSE_RECOVERY_SUFFIX=':CLOSE_RECOVERY'
RECOVERY_TARGET_MPS=1.
RECOVERY_MAX_MEASURED_MPS=1.5
RECOVERY_TRACKING_BUFFER_M=.2


def _parts(status):
    flags=set()
    while True:
        flag=next((value for value in (BRAKING_PREFIX_SUFFIX,CLOSE_RECOVERY_SUFFIX) if status.endswith(value)),None)
        if flag is None:return status,flags
        flags.add(flag);status=status.removesuffix(flag)


def path_status(state,path):
    state,flags=_parts(state)
    if state=='RETURN_GLOBAL' and path is not None and path.get('global_follow',False):
        state=GLOBAL_RETURN_STATUS
    if path is not None and path.get('close_recovery',False):state+=CLOSE_RECOVERY_SUFFIX
    if path is not None and path.get('braking_prefix',False):
        state+=BRAKING_PREFIX_SUFFIX
    return state


def global_reference(status):
    base,flags=_parts(status)
    return CLOSE_RECOVERY_SUFFIX not in flags and base in ('FOLLOW_GLOBAL',GLOBAL_RETURN_STATUS)


def braking_prefix(status):
    base,flags=_parts(status)
    return BRAKING_PREFIX_SUFFIX in flags and base in ('FOLLOW_GLOBAL','FOLLOW_LOCAL','RETURN_GLOBAL',GLOBAL_RETURN_STATUS)


def close_recovery(status):
    base,flags=_parts(status)
    return CLOSE_RECOVERY_SUFFIX in flags and base in ('FOLLOW_LOCAL','RETURN_GLOBAL')

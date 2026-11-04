"""Linux 64-bit UDP receipt metadata, without a fresh-now fallback."""
import socket
import struct
import sys


def enable_kernel_timing(sock):
    if sys.platform!='linux' or struct.calcsize('l')!=8:
        raise ValueError('Linux 64-bit kernel receipt timestamps required')
    # Linux x86-64/arm64 UAPI, absent from Ubuntu's Python socket constants.
    sock.setsockopt(socket.SOL_SOCKET,35,1)  # SO_TIMESTAMPNS
    sock.setsockopt(socket.SOL_SOCKET,40,1)  # SO_RXQ_OVFL


def kernel_metadata(ancillary,*,timestamp_type=35,overflow_type=40):
    stamp=None;drops=None
    for level,kind,data in ancillary:
        if level!=socket.SOL_SOCKET:continue
        if kind==timestamp_type and len(data)>=16:
            sec,nsec=struct.unpack_from('=qq',data)
            if sec>0 and 0<=nsec<10**9:stamp=sec*10**9+nsec
        elif kind==overflow_type and len(data)>=4:drops=struct.unpack_from('=I',data)[0]
    if stamp is None:raise ValueError('MISSING_KERNEL_TIMESTAMP')
    return stamp,drops

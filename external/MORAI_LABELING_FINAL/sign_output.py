"""Small local sign feed; image reception time survives slow inference."""
import json,socket,struct,time


TIMESTAMPNS=getattr(socket,'SO_TIMESTAMPNS',35)


def kernel_stamp(ancillary):
    for level,kind,data in ancillary:
        if level==socket.SOL_SOCKET and kind==TIMESTAMPNS and len(data)>=16:
            sec,ns=struct.unpack('qq',data[:16]);return sec+ns/1e9
    return 0.


class SignOutput:
    def __init__(self,port):
        self.address=('127.0.0.1',port);self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        self.sock.setblocking(False)

    def publish(self,detections,stamp,width,height):
        if not 0<stamp<=time.time()or time.time()-stamp>.5:return False
        payload=dict(source='LABELING_FINAL_SIGN',image_stamp_s=stamp,width=int(width),height=int(height),detections=detections)
        try:self.sock.sendto(json.dumps(payload,allow_nan=False).encode(),self.address);return True
        except (OSError,ValueError,TypeError):return False

    def close(self):self.sock.close()

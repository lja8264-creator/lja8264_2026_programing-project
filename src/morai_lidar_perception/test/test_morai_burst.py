import socket
import struct

import pytest

from morai_lidar_perception.morai_burst import BurstAssembler,kernel_metadata


def packet(index,tick=123):
    data=bytearray(1206)
    for block in range(12):
        struct.pack_into('<HH',data,block*100,0xeeff,index*480+block*40)
        # Preserve nontrivial range/intensity bytes as well as azimuths.
        data[block*100+4:block*100+100]=bytes([index+1])*96
    struct.pack_into('<I',data,1200,tick);data[-2:]=bytes([0x37,0x22])
    return bytes(data)


def frame(assembler,indices=range(75),tick=123,start=10**18):
    out=[]
    for i in indices:
        result=assembler.feed(packet(i,tick),start+i*1000)
        if result is not None:out.append(result)
    return out


def test_complete_frame_is_immediate_and_preserves_every_byte_and_kernel_time():
    a=BurstAssembler();out=frame(a)
    assert len(out)==1 and out[0].sensor_tick==123 and len(out[0].packets)==75
    assert out[0].packets==tuple((packet(i),10**18+i*1000)for i in range(75))
    assert a.counts==dict(complete=1,incomplete=0,invalid=0,unsynchronized=0)


@pytest.mark.parametrize('missing',[0,1,37,73,74])
def test_packet_loss_never_produces_partial_or_mixed_frames_and_next_frame_recovers(missing):
    a=BurstAssembler();assert frame(a,[i for i in range(75)if i!=missing])==[]
    out=frame(a,tick=124,start=10**18+10**8)
    assert len(out)==1 and all(raw==packet(i,124)for i,(raw,_)in enumerate(out[0].packets))


@pytest.mark.parametrize('indices',[
    [0,1,1,*range(2,75)], [0,2,1,*range(3,75)], list(range(74,-1,-1))])
def test_duplicate_or_out_of_order_packets_never_complete(indices):
    a=BurstAssembler();assert frame(a,indices)==[]
    assert len(frame(a,tick=125,start=10**18+10**8))==1


def test_distinct_frame_ticks_cannot_mix_even_with_correct_azimuths():
    a=BurstAssembler()
    assert frame(a,range(37),tick=1)==[]
    assert frame(a,range(37,75),tick=2)==[]
    assert len(frame(a,tick=3,start=10**18+10**8))==1


def test_tick_wrap_is_allowed_between_complete_frames():
    a=BurstAssembler()
    assert len(frame(a,tick=2**32-1))==1
    assert len(frame(a,tick=0,start=10**18+10**8))==1


@pytest.mark.parametrize('change', ['short','long','header','angle','footer','model','backwards_stamp'])
def test_corrupt_packet_discards_current_frame(change):
    a=BurstAssembler();frame(a,range(10));data=bytearray(packet(10));stamp=10**18+10000
    if change=='short':data.pop()
    elif change=='long':data.append(0)
    elif change=='header':data[500]=0
    elif change=='angle':data[502]=0
    elif change=='footer':data[1204]=0x38
    elif change=='model':data[1205]=0
    else:stamp=1
    assert a.feed(data,stamp) is None
    assert frame(a,range(11,75))==[]
    assert len(frame(a,tick=124,start=10**18+10**8))==1


def test_kernel_timestamp_and_drop_metadata_preserved_exactly():
    ancillary=[(socket.SOL_SOCKET,35,struct.pack('=qq',123,456)),
               (socket.SOL_SOCKET,40,struct.pack('=I',57))]
    assert kernel_metadata(ancillary)==(123000000456,57)


@pytest.mark.parametrize('ancillary',[[],[(1,35,b'bad')],[(1,35,struct.pack('=qq',1,10**9))],
                                      [(1,35,struct.pack('=qq',0,100))]])
def test_missing_or_invalid_kernel_time_has_no_fresh_now_fallback(ancillary):
    with pytest.raises(ValueError,match='MISSING_KERNEL_TIMESTAMP'):kernel_metadata(ancillary)

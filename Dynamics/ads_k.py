"""TwinCAT ADS client. No symbol writes except MAIN.Dyn.Reply."""
import ctypes as C
from pathlib import Path
import numpy as np
from static_k import MAGIC, N, HEADER, REPLY_SIZE

U = C.c_uint32


class Address(C.Structure):
    _pack_ = 1
    _fields_ = [("net", C.c_ubyte*6), ("port", C.c_uint16)]


def check(err):
    if err:
        raise OSError(f"ADS error {err:#x}")


class ADS:
    def __init__(self, net_id):
        net = bytes(map(int,net_id.split('.')))
        if len(net)!=6:
            raise ValueError("Six-part AMS Net ID required")
        self.addr = Address((C.c_ubyte*6)(*net),851)
        path = Path('C:/TwinCAT/AdsApi/TcAdsDll')
        if C.sizeof(C.c_void_p)==8:
            path /= 'x64'
        self.dll = dll = C.WinDLL(str(path/'TcAdsDll.dll'))
        common = [C.c_long,C.POINTER(Address),U,U,U,C.c_void_p]
        dll.AdsSyncReadReqEx2.argtypes = common+[C.POINTER(U)]
        dll.AdsSyncReadWriteReqEx2.argtypes = common+[U,C.c_void_p,C.POINTER(U)]
        dll.AdsSyncWriteReqEx.argtypes = common
        self.port = dll.AdsPortOpenEx()
        if not self.port:
            raise OSError("Could not open ADS port")
        self.args = self.port,C.byref(self.addr)
        self.handles = {}
        try:
            for key in ('Published','Frame','Reply'):
                name = ('MAIN.Dyn.'+key).encode('ascii')+b'\0'
                handle, count = U(),U()
                check(dll.AdsSyncReadWriteReqEx2(*self.args,0xF003,0,4,C.byref(handle),
                                                len(name),name,C.byref(count)))
                if count.value!=4:
                    raise OSError('ADS symbol handle truncated')
                self.handles[key] = handle
        except Exception:
            self.close()
            raise

    def close(self):
        for handle in self.handles.values():
            self.dll.AdsSyncWriteReqEx(*self.args,0xF006,0,4,C.byref(handle))
        self.dll.AdsPortCloseEx(self.port)

    def read(self,key,n):
        buf,count = np.empty(n,dtype=np.float64), U()
        check(self.dll.AdsSyncReadReqEx2(*self.args,0xF005,self.handles[key],buf.nbytes,
                                         buf.ctypes.data,C.byref(count)))
        if count.value!=buf.nbytes:
            raise OSError(f"ADS short read: {key}")
        return buf

    def poll(self,last):
        stamp = self.read('Published',1)[0]
        if stamp==0 or stamp==last:
            return None
        data = self.read('Frame',len(HEADER)+10*N)
        if data[0]!=MAGIC:
            raise ValueError("Wrong static-test protocol")
        if data[1]==stamp==self.read('Published',1)[0]:
            return data

    def publish(self,out):
        if out.shape!=(REPLY_SIZE,) or not np.isfinite(out).all() or out[0]!=out[-1]:
            raise ValueError("Invalid result")
        if self.read('Published',1)[0] != out[0]:
            return False
        buf = np.ascontiguousarray(out,dtype=np.float64)
        check(self.dll.AdsSyncWriteReqEx(*self.args,0xF005,self.handles['Reply'],
                                         buf.nbytes,buf.ctypes.data))
        return True


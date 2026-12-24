import struct, sqlite3, glob, os
class CDR:
    def __init__(self, data):
        assert data[:2]==b'\x00\x01', data[:4]
        self.d=data; self.o=4; self.endian='<' if data[1]==1 else '>'
    def align(self,n):
        r=self.o%n
        if r: self.o+=n-r
    def u8(self):
        v=self.d[self.o]; self.o+=1; return v
    def u32(self):
        self.align(4); v=struct.unpack_from(self.endian+'I',self.d,self.o)[0]; self.o+=4; return v
    def i32(self):
        self.align(4); v=struct.unpack_from(self.endian+'i',self.d,self.o)[0]; self.o+=4; return v
    def f64(self):
        self.align(8); v=struct.unpack_from(self.endian+'d',self.d,self.o)[0]; self.o+=8; return v
    def string(self):
        n=self.u32(); s=self.d[self.o:self.o+n]; self.o+=n; return s.rstrip(b'\x00').decode('utf8','replace')
    def header(self):
        return self.i32(), self.u32(), self.string()
def parse_log(data):
    c=CDR(data); sec,nsec,name=c.header(); level=c.u8(); msg=c.string(); return name,msg
def parse_clock(data):
    c=CDR(data); return c.i32()+c.u32()*1e-9
def parse_pose(data):
    c=CDR(data); sec,nsec,frame=c.header(); x,y,z,qx,qy,qz,qw=[c.f64() for _ in range(7)]; return sec+nsec*1e-9,(x,y,z),(qx,qy,qz,qw),frame
def parse_model_states(data):
    c=CDR(data); sec,nsec,_=c.header(); n=c.u32(); names=[c.string() for _ in range(n)]
    m=c.u32(); poses=[]
    for _ in range(m):
        p=[c.f64() for _ in range(7)]; poses.append(p)
    return sec+nsec*1e-9,names,poses
def open_db(bag):
    db=glob.glob(os.path.join(bag,'*.db3'))[0]
    con=sqlite3.connect('file:'+db+'?immutable=1',uri=True)
    return con

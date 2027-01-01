import sys,collections
def frames(b):
    def crc(d):
        c=0
        for x in d:
            c^=x<<16
            for _ in range(8):
                c<<=1
                if c&0x1000000:c^=0x1864CFB
        return c
    i=0
    while i+6<len(b):
        if b[i]!=0xD3: i+=1;continue
        n=((b[i+1]&3)<<8)|b[i+2]
        if i+n+6<=len(b) and crc(b[i:i+3+n])==int.from_bytes(b[i+3+n:i+6+n],'big'):
            yield b[i+3:i+3+n]; i+=n+6
        else:i+=1
if __name__=="__main__":
    for f in sys.argv[1:]:
        c=collections.Counter((m[0]<<4)|(m[1]>>4) for m in frames(open(f,'rb').read()))
        print(f,sorted(c.items()))

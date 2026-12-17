"""Offline CDR decode of the simulated front scan at a stopped Star 2 run."""
import struct, sys
from audit import *

def scan_audit(folder,k,release=None):
    n=read(folder/'plan.json')['robot_ids'][k]
    db=next((folder/'bag').glob('*.db3'))
    with (folder/'events.csv').open() as f:events=list(csv.DictReader(f))
    if release:
        events=[e for e in events if release in e['batch'].split('+')]
    stop=float(events[-1]['wall_s'])
    start=max(float(e['wall_s']) for e in events if e['event']=='begin')
    with sqlite3.connect(db.as_uri()+'?mode=ro',uri=True) as con:
        sql='SELECT timestamp,data FROM messages JOIN topics ON topic_id=topics.id WHERE name=?'
        child=(n+'/base_scan').encode()+b'\0'
        data=next(d for _,d in con.execute(sql,('/tf_static',)) if child in d)
        offset=(data.index(child)+len(child)-4+7)//8*8+4
        dx,dy,_,qx,qy,qz,qw=struct.unpack_from('<7d',data,offset)
        assert abs(qx)+abs(qy)+abs(qz)<1e-8 and abs(qw-1)<1e-8
        rows=[]
        for ts,d in con.execute(sql+' AND timestamp BETWEEN ? AND ? ORDER BY timestamp',('/'+n+'/scan',round(start*1e9),round(stop*1e9))):
            assert d[:2]==b'\x00\x01'
            sec,ns,length=struct.unpack_from('<iII',d,4)
            assert d[16:16+length]==child
            off=(16+length+3)//4*4
            angle,_,delta,_,_,lo,hi,num=struct.unpack_from('<7fI',d,off)
            ranges=struct.unpack_from(f'<{num}f',d,off+32)
            def clearance(i):
                x=dx+ranges[i]*math.cos(angle+i*delta)
                y=dy+ranges[i]*math.sin(angle+i*delta)
                return math.hypot(max(0,abs(x)-.15),max(0,abs(y)-.15))
            gap,beam=min((clearance(i),i) for i,r in enumerate(ranges) if lo<=r<hi)
            rows.append(dict(sim_ns=sec*10**9+ns,wall_before_stop_s=stop-ts*1e-9,padded_gap_mm=gap*1000,beam=beam))
    summary=dict(scan_mount=[dx,dy],min_sample=min(rows,key=lambda r:r['padded_gap_mm']),last_samples=rows[-12:])
    filename='scan-'+release+'-'+k+'.json' if release else 'stop-scan.json'
    (folder/filename).write_text(json.dumps(summary,indent=2))
    print(summary['min_sample'])
if __name__=='__main__':scan_audit(OUT/sys.argv[1],*sys.argv[2:])

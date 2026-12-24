#!/usr/bin/env python3
"""汇总 repeat_yawpose_runs.py 产生的 10 组结果。
用法: python3 summarize_repeat.py [results_dir]
结果目录需包含 run_00.json..run_09.json 和 an/yaw_00.txt..、an/start_00.txt..
默认目录: $REPEAT_OUT 或 /tmp/opencode/repeat_yawpose
"""
import re,json,glob,statistics,os,sys
base=sys.argv[1] if len(sys.argv)>1 else os.environ.get('REPEAT_OUT','/tmp/opencode/repeat_yawpose')
def parse_yaw(txt):
    d={}
    cur=None
    for line in txt.splitlines():
        m=re.match(r'(DESC|HOLD|FINAL|LAND|ACTIVE) xy cm.*?med=([\d.]+) p95=([\d.]+) max=([\d.]+)',line)
        if m:
            cur=m.group(1); d[cur]={'xy_med':float(m.group(2)),'xy_p95':float(m.group(3)),'xy_max':float(m.group(4))}
            continue
        m=re.match(r'\s+(cmd-cart|drone-cart|drone-cmd) deg.*?med=([-\d.]+) p95=([-\d.]+)',line)
        if m and cur:
            d[cur][m.group(1)]=(float(m.group(2)),float(m.group(3)))
        m=re.match(r'pose n (\d+) gap med ([\d.]+) max ([\d.]+) gaps>0\.5 \[(.*)\]',line)
        if m:
            d['pose']={'n':int(m.group(1)),'gap_med':float(m.group(2)),'gap_max':float(m.group(3)),'gaps_gt05':m.group(4).strip()}
        m=re.match(r'LAND xy cm.*?med=([\d.]+) p95=([\d.]+).*?dz cm.*?med=([\d.]+)',line)
        if m:
            d.setdefault('LAND',{})
            d['LAND']['med']=float(m.group(1)); d['LAND']['p95']=float(m.group(2)); d['LAND']['dz']=float(m.group(3))
    return d
def parse_start(txt):
    d={}
    for w in ['0-1s','1-2s','2-4s','4-8s']:
        m=re.search(rf'{re.escape(w)}: v med ([\d.]+) max ([\d.]+) ; a med ([\d.]+) p95 ([\d.]+) max ([\d.]+) ; yawrange ([-\d.]+)\.\.([-\d.]+) ; yawrate med ([-\d.]+) minmax ([-\d.]+),([-\d.]+)',txt)
        if m:
            d[w]={'vmax':float(m.group(2)),'amax':float(m.group(5)),'yaw_min':float(m.group(6)),'yaw_max':float(m.group(7)),'yr_med':float(m.group(8)),'yr_min':float(m.group(9)),'yr_max':float(m.group(10))}
    d['success']='已落地并上锁' in txt
    d['timeout']='降落超时' in txt or '失败' in txt
    m=re.search(r'落点校验: 转 PX4 LAND 时水平误差 ([\d.]+) cm',txt)
    if m: d['land_check']=float(m.group(1))
    return d
rows=[]
for n in range(10):
    i=f'{n:02d}'
    rec=json.load(open(f'{base}/run_{i}.json'))
    y=parse_yaw(open(f'{base}/an/yaw_{i}.txt').read())
    s=parse_start(open(f'{base}/an/start_{i}.txt').read())
    rows.append((i,rec,y,s))
    print(f"run{i} phase={rec['phase']:3} R={rec['radius']} v={rec['speed']:.2f} bag={os.path.basename(rec['bag'])} success={s['success']} timeout={s['timeout']} land_check={s.get('land_check')} | DESC {y['DESC']['xy_med']:.2f}/{y['DESC']['xy_p95']:.2f} HOLD {y['HOLD']['xy_med']:.2f}/{y['HOLD']['xy_p95']:.2f} FINAL {y['FINAL']['xy_med']:.2f}/{y['FINAL']['xy_p95']:.2f} LAND {y['LAND']['med']:.2f}/{y['LAND']['p95']:.2f} | yaw FINAL cmd-cart {y['FINAL']['cmd-cart'][0]:.2f} drone-cart {y['FINAL']['drone-cart'][0]:.2f} drone-cmd {y['FINAL']['drone-cmd'][0]:.2f} | pose maxgap {y['pose']['gap_max']:.2f} gt05={y['pose']['gaps_gt05']} | start vmax {s['0-1s']['vmax']:.3f} amax {s['0-1s']['amax']:.3f} yawrange {s['0-1s']['yaw_min']:.1f}..{s['0-1s']['yaw_max']:.1f}")
print('\nAGG med (range):')
def agg(vals): return f'{statistics.median(vals):.2f} ({min(vals):.2f}-{max(vals):.2f})'
for ph in ['DESC','HOLD','FINAL']:
    print(ph,'xy_med',agg([y[ph]['xy_med'] for _,_,y,_ in rows]),'xy_p95',agg([y[ph]['xy_p95'] for _,_,y,_ in rows]))
print('LAND med',agg([y['LAND']['med'] for _,_,y,_ in rows]),'p95',agg([y['LAND']['p95'] for _,_,y,_ in rows]))
for phase in ['DESC','HOLD','FINAL']:
    for key in ['cmd-cart','drone-cart','drone-cmd']:
        print(phase,key,agg([y[phase][key][0] for _,_,y,_ in rows]))
print('start vmax',agg([s['0-1s']['vmax'] for _,_,_,s in rows]))
print('start amax',agg([s['0-1s']['amax'] for _,_,_,s in rows]))
print('success',sum(s['success'] for _,_,_,s in rows),'timeout',sum(s['timeout'] for _,_,_,s in rows))

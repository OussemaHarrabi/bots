# usage: python tools/paired.py tagA:fileA tagB:fileB ... --ranks a,b,c --seeds s1,s2
import json,os,sys,urllib.request,time,re
API='https://www.codingame.com/api/v1'; CH='odc-2026-qualifications-moj684'
tok=open(os.path.expanduser('~/.config/codingame/token')).read().strip()
def req(url,body=None):
    r=urllib.request.Request(url,data=(json.dumps(body).encode() if body is not None else None),headers={'Authorization':'Bearer '+tok,'Content-Type':'application/json'},method='POST' if body is not None else 'GET')
    try:
        with urllib.request.urlopen(r,timeout=90) as f: return f.status,f.read().decode()
    except urllib.error.HTTPError as e: return e.code,e.read().decode()
    except Exception as e: return 0,str(e)
args=sys.argv[1:]; bots=[a.split(':',1) for a in args if ':' in a and not a.startswith('--')]
ranks=[int(x) for x in args[args.index('--ranks')+1].split(',')]; seeds=args[args.index('--seeds')+1].split(',')
st,txt=req(f'{API}/challenges/{CH}/opponents'); ops=[r for r in json.loads(txt)['opponents'] if r.get('rank')]
byr={}
for o in ops: byr.setdefault(o['rank'],o['agent_id'])
pool=[]
for rk in ranks:
    for d in range(10):
        if rk+d in byr and byr[rk+d] not in pool: pool.append(byr[rk+d]); break
if '--ids' in args: pool=[int(x) for x in args[args.index('--ids')+1].split(',')]
print('pool',pool,flush=True)
codes={t:open(f).read() for t,f in bots}
tot={t:[0,0,0] for t,_ in bots}
for seed in seeds:
  for opp in pool:
    for t,_ in bots:
        body={'language':'C++','code':codes[t],'opponents':[opp],'game_options':f'seed={seed}'}
        for a in range(40):
            st,txt=req(f'{API}/challenges/{CH}/test-games?wait=30',body)
            if st in (409,429,0) or 'No code machine' in txt: time.sleep(6); continue
            break
        try: d=json.loads(txt)
        except: d={}
        n=0
        while d.get('status') not in ('done','failed') and d.get('test_game_id') and n<20:
            n+=1; st,txt=req(f"{API}/test-games/{d['test_game_id']}?wait=30")
            try: d=json.loads(txt)
            except: d={'status':'done','log':txt}
        log=d.get('log') or ''
        m=re.search(r'scores: 0=(-?\d+) 1=(-?\d+)',log)
        if not m: print(t,opp,seed,'ERR',(txt or '')[:120],flush=True); continue
        a,b=int(m.group(1)),int(m.group(2))
        tot[t][0]+= a>b; tot[t][1]+= a<b; tot[t][2]+= a-b
        print(t,opp,seed,a,b,flush=True)
for t,v in tot.items(): print(f'PAIRED {t}: W{v[0]} L{v[1]} margin {v[2]}',flush=True)

"""Which surveyed arms can do which real task? Reads research/requirements/robots.csv; needs come from work_data.csv (ids given).
A pass means "the published numbers do not exclude it", never "it works": payload definitions differ between makers."""
import csv, sys
sys.path.insert(0,'tools')
ROOT='research/requirements/'
GRIP=1.0      # kg, ASSUMED gripper + camera: no measured value was found (requirements.md section 3)
# task: object kg, reach m, not used, sources. Pushing tasks (clip 70 N, sanding 48 N) are left out: a payload says nothing about a push sideways or for hours.
TASKS={'Small parts, tester or tray':(1.0,.65,0,'F01: 17 of 19 parts; reach assumed'),
 'Web-shop items, 78 %':(2.0,.65,0,'W01-W03; reach assumed'),
 'Web-shop items, 88 %':(5.0,.65,0,'W03; reach assumed'),
 'Load a small lathe':(0.5,.65,0,'F01 lathe cell; reach assumed'),
 'Lift parts, line to pallet':(3.5,.65,0,'F15 upper part mass; reach assumed'),
 'Serve two machines, 3.5 kg':(3.5,1.0,0,'F15 mass, J12 reach'),
 'Grocery cases, 90 %':(10.6,1.44,0,'W06, W30')}
EUR=1.0       # prices are compared as printed (EUR and USD mixed): only classes, no ranking
def num(s):
    try: return float(s)
    except ValueError: return None
R=list(csv.DictReader(open(ROOT+'robots.csv',encoding='utf-8')))
arms=[dict(id=r['id'],group=r['group'],kg=num(r['payload_rated_kg']),m=(num(r['reach_mm']) or 0)/1000 or None,mass=num(r['mass_kg']),price=num(r['price']),stop=r['stop_data'].strip()) for r in R]
def need(t): return TASKS[t][0]+GRIP
def ok(a,t): return a['kg'] is not None and a['m'] is not None and a['kg']>=need(t)-1e-9 and a['m']>=TASKS[t][1]
def table(grip=GRIP):
    global GRIP; GRIP=grip; out=[]
    for t in TASKS:
        p=[a for a in arms if ok(a,t)]; pr=[a for a in p if a['price']]
        f=lambda c:sorted((a for a in p if c(a)),key=lambda a:a['price'] or 1e9)
        out.append(dict(task=t,need_kg=round(need(t),1),reach_m=TASKS[t][1],passing=len(p),below_5000=[a['id'] for a in f(lambda a:a['price'] and a['price']<5000)],
            below_10000=len(f(lambda a:a['price'] and a['price']<1e4)),light_10kg=[a['id'] for a in f(lambda a:a['mass'] and a['mass']<=10)],source=TASKS[t][3]))
    return out
if __name__=='__main__':
    print('arms with payload and reach:',sum(a['kg'] is not None and a['m'] is not None for a in arms),'of',len(arms),'; with price',sum(a['price'] is not None for a in arms))
    for g in (.5,1.,1.5):
        print(f'\ngripper allowance {g} kg (assumed)')
        for r in table(g): print(f"{r['task']:30} need {r['need_kg']:4} kg at {r['reach_m']} m: {r['passing']:2} arms | <5000: {', '.join(r['below_5000']) or '-'} | <10000: {r['below_10000']} | arm mass <=10 kg: {', '.join(r['light_10kg']) or '-'}")

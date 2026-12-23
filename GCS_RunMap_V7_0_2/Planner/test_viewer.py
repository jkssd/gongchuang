import csv, tempfile
from types import SimpleNamespace
from viewer import App,tk,filedialog
from engine import ROOT,FREE
root=tk.Tk()
root.withdraw()
app=App(root)
root.update()
with (ROOT/'V7_ARM.csv').open(encoding='utf-8-sig') as f:
    expected=list(csv.reader(f))[1:]
assert len(expected)==len(app.steps)
for row,s in zip(expected,app.steps):
    assert list(map(float,row[1:5]))==[s.phase,s.x,s.y,s.yaw]
    assert int(row[6])==s.zone and row[5]==s.action
    assert tuple(tuple(map(float,q.split())) for q in row[8].split(' | ') if q)==s.via
print('ELF vs ARM CSV',len(expected))
assert app.e.point and app.steps[1].action=='出库斜移'
if 3 in app.e.default:
    assert app.steps[2].action=='左转90°'
else:
    assert app.steps[2].action=='倒退' and app.steps[2].zone==2
assert all(a.x==b.x or a.y==b.y for a,b in zip(app.steps[1:],app.steps[2:]))
app.profile.current(1);app.change_profile()
assert not app.e.point and app.steps[2].action=='库内左移'
app.profile.current(0);app.change_profile()
assert app.e.point and len(app.steps)==len(expected)
print('PASS profile switch and direct departure')
def click(z):
    i,j=next(q for q,v in app.e.cells.items() if v==z)
    if app.flip:i,j=4-i,4-j
    app.click(SimpleNamespace(x=app.ox+(i+.5)*app.cell,y=app.oy+(j+.5)*app.cell))
    root.update()
app.reset(set())
click(3);click(5)
assert not app.steps and app.error and str(app.export['state'])=='disabled'
app.rotate()
click(3);click(5)
assert app.steps and not app.selected
for z in (7,11,17,2,6):click(z)
assert app.selected=={7,11,17} and app.steps
assert not app.e.read('v7_visited','I')[0]&app.e.read('v7_blocked','I')[0]
for i in range(6):
    app.choices.current(i);app.refresh()
    app.table.selection_set(str(app.ids[-1]));root.update()
    assert app.focus==app.ids[-1]
with tempfile.TemporaryDirectory() as tmp:
    path=tmp+'/result.csv'
    filedialog.asksaveasfilename=lambda **kw:path
    app.save()
    with open(path,encoding='utf-8-sig') as f:assert len(list(csv.reader(f)))==len(app.steps)+1
app.reset(FREE)
assert not app.steps
app.reset(app.e.default)
assert len(app.steps)==len(expected)
app.demo()
root.update()
assert app.selected=={3,12} and not app.error and app.choices.current()==1
assert any(s.action=='前进回04' and s.y==960 for s in app.steps)
assert any(app.e.crossed(a,b)==[4,5,14,15,24] for a,b in zip(app.steps,app.steps[1:]))
assert any(s.action=='左转90°' for s in app.steps)
for mode in range(3):
    app.mode.current(mode);app.calculate()
    root.update()
    assert not app.error and bool(app.e.event)==bool(mode)
    for a,b in zip(app.steps,app.steps[1:]):
        assert (a.x==b.x or a.y==b.y or (b.action=="出库斜移" and a is app.steps[0])) and b.yaw%90==0
        if b.action.startswith('库内'):assert a.zone==b.zone==4 and b.phase in (2,6) and a.y==b.y and abs(a.x-b.x)<=75
    assert any(b.job and b.zone==2 for b in app.steps)
side,err=app.e.plan({5},2)
assert not err and any(s.retreat and s.action=='倒退回04' for s in side)
app.reset({3,5})
assert app.error and app.steps[-1].action=='前进回04' and str(app.export['state'])=='disabled'
app.defaults()
app.hover(SimpleNamespace(x=app.ox+2.5*app.cell,y=app.oy+4.5*app.cell))
assert '工位' in app.info['text']
print('PASS 12/03 blind preview, early and late recovery, no unsafe export, station hover')
root.destroy()
print('PASS clicks, rotation, blocked exits, three posts, all posts, filters, selection and export')

# Independent grid reachability for all three-obstacle inputs.
from itertools import combinations
from collections import Counter
from engine import WALL
e=app.e
totals=Counter()
for obs in combinations(sorted(FREE),3):
    seen={4}
    for _ in range(25):
        for (i,j),z in e.cells.items():
            if z not in WALL and z not in obs and any(e.cells.get(q) in seen for q in ((i-1,j),(i+1,j),(i,j-1),(i,j+1))):
                seen.add(z)
    steps,err=e.plan(obs)
    assert bool(steps)==({4,14,10,2,22}<=seen),(obs,err)
    for u,v in zip(steps,steps[1:]):
        pts=[(u.x,u.y)]+list(v.via)+[(v.x,v.y)]
        for (x,y),(X,Y) in zip(pts,pts[1:]):
            if x!=X and y!=Y:
                assert u is steps[0] and v.action=='出库斜移' and v.zone==4
                assert e.call('v7_zone',0,x,y)==e.call('v7_zone',0,X,Y)
            for i in range(101):
                col=min(4,int((1200+x+(X-x)*i/100)/480))
                row=min(4,int((1200-y-(Y-y)*i/100)/480))
                assert e.cells[col,row] not in set(obs)|WALL
    totals[bool(steps)]+=1
assert totals=={True:380,False:75}
print('PASS three-post layouts',totals)

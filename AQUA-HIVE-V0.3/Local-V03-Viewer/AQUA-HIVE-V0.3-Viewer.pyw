import csv,json,bisect,math,time,sys,tkinter as tk
from tkinter import ttk
from pathlib import Path
from collections import Counter,defaultdict
rootdir=Path(__file__).resolve().parent.parent
runs=rootdir/'runs'
cases={}
groups=[('Hardware','hardware-180'),('Fleet','fleet-180'),('12 boats','fleet-12-layouts'),('Grid / clear','grid-clear'),('Grid / hydraulic','hydraulic-grid')]
for group,folder in groups:
    for p in sorted((runs/folder).glob('*/trajectories.csv')):
        cases[f'{group}: {p.parent.name}']=p
if (runs/'depth-smoke'/'trajectories.csv').exists():
    cases['Short depth smoke']=runs/'depth-smoke'/'trajectories.csv'
default='Hardware: baffles' if 'Hardware: baffles' in cases else next(iter(cases))
def load(label):
    path=cases[label]
    frames=defaultdict(dict)
    with path.open(newline='') as fp:
        for r in csv.DictReader(fp):
            frames[float(r['time_s'])][(r['kind'].strip().lower(),int(r['id']))]=tuple(float(r[k]) for k in ('x_m','y_m','vx_m_s','vy_m_s'))+(r['status'],)
    return sorted(frames),frames

if '--check' in sys.argv:
    for label in cases:
        times,frames=load(label)
        print(label,len(times),times[0],times[-1],len(frames[times[0]]))
    sys.exit()

NAVY='#0b1d2b'; BG='#122e42'; GRID='#244861'; TEXT='#eaf6ff'; DIM='#a3bfd4'
root=tk.Tk();root.title('AQUA-HIVE V0.3 | Depth-averaged replay')
root.configure(bg=NAVY);root.minsize(700,500);root.state('zoomed')
def banner(win,title,desc):
    tk.Label(win,text=title,font=('Segoe UI',23,'bold'),fg=TEXT,bg=NAVY,pady=7).pack(anchor='w',padx=20)
    tk.Label(win,text=desc,font=('Segoe UI',11),fg=DIM,bg=NAVY).pack(anchor='w',padx=21,pady=(0,7))
banner(root,'AQUA-HIVE V0.3 | Basin replay','Saved depth-averaged solver trajectories. The separate 3D OpenFOAM view is a startup pilot.')
footer=tk.Label(root,bg=NAVY,fg=TEXT,font=('Segoe UI',12));footer.pack(side='bottom',anchor='w',padx=22,pady=9)
bar=tk.Frame(root,bg=NAVY);bar.pack(side='bottom',fill='x',padx=20)
canvas=tk.Canvas(root,bg=NAVY,highlightthickness=0);canvas.pack(fill='both',expand=True,padx=18)
cv=tk.StringVar(value=default); sp=tk.StringVar(value='1x'); sv=tk.DoubleVar(value=0)
choice=ttk.Combobox(bar,textvariable=cv,values=list(cases),state='readonly',width=27);choice.pack(side='left',padx=(0,8))
run=False; drag=False; t=0.; prev=time.monotonic()
ts,frames=load(cv.get())
def toggle():
    global t,run,prev
    if t>=ts[-1]:t=0
    run=not run;prev=time.monotonic(); play.configure(text='Pause' if run else 'Play')
play=ttk.Button(bar,text='Play',command=toggle,width=8);play.pack(side='left')
def reset(*args):
    global ts,frames,t,run,drag
    ts,frames=load(cv.get());t=ts[0];run=False;drag=False;sv.set(t);slider.configure(to=ts[-1]);play.configure(text='Play')
ttk.Button(bar,text='Restart',command=reset,width=8).pack(side='left',padx=5)
slider=ttk.Scale(bar,from_=0,to=ts[-1],variable=sv);slider.pack(side='left',fill='x',expand=True,padx=10)
def start_drag(e):
    global drag
    drag=True
def stop_drag(e):
    global drag,t,prev
    t=sv.get();drag=False;prev=time.monotonic()
slider.bind('<ButtonPress-1>',start_drag);slider.bind('<ButtonRelease-1>',stop_drag)
ttk.Combobox(bar,textvariable=sp,values=('0.5x','1x','2x','4x','8x'),width=5,state='readonly').pack(side='right')
choice.bind('<<ComboboxSelected>>',reset)
root.bind('<space>',lambda e:toggle())
root.bind('<F11>',lambda e:root.attributes('-fullscreen',not root.attributes('-fullscreen')))
def draw():
    global t,prev,run
    now=time.monotonic()
    if run and not drag:
        t=min(ts[-1],t+(now-prev)*float(sp.get()[:-1]));sv.set(t)
        if t==ts[-1]:run=False;play.configure(text='Replay')
    prev=now
    tt=sv.get() if drag else t
    w,h=canvas.winfo_width(),canvas.winfo_height()
    ca=canvas
    if w>200 and h>150:
        ca.delete('all')
        s=min((w-92)/52,(h-36)/34); ox=(w-s*52)/2;oy=(h-s*34)/2
        def xy(x,y): return ox+x*s,oy+(34-y)*s
        ca.create_rectangle(*xy(0,34),*xy(52,0),fill=BG,outline='#7ca0b9',width=2)
        for i in range(5,52,5):
            ca.create_line(*xy(i,0),*xy(i,34),fill=GRID)
            x,y=xy(i,0);ca.create_text(x,y+12,text=str(i),fill=DIM)
        for i in range(5,34,5):
            ca.create_line(*xy(0,i),*xy(52,i),fill=GRID)
            x,y=xy(0,i);ca.create_text(x-15,y,text=str(i),fill=DIM)
        ca.create_text(*xy(48,17),text='Collector',fill='#73ecaf',anchor='w',font=('Segoe UI',10))
        ca.create_line(*xy(46,16.25),*xy(46,17.75),width=5,fill='#73ecaf')
        if cv.get()=='Hardware: baffles':
            for x,y,x2,y2 in ((36,8,40,12),(36,26,40,22)):
                ca.create_line(*xy(x,y),*xy(x2,y2),width=5,fill='#bda4ff')
        j=max(0,bisect.bisect_right(ts,tt)-1);l=ts[j];r=ts[min(j+1,len(ts)-1)]
        frac=0 if l==r else (tt-l)/(r-l)
        counts=Counter()
        for k,v in frames[l].items():
            kind,i=k;x,y,vx,vy,status=v
            nx,ny,*_=frames[r].get(k,v);x+=(nx-x)*frac;y+=(ny-y)*frac
            px,py=xy(x,y)
            if kind=='debris':
                counts[status]+=1
                if status=='escaped':continue
                color={'captured':'#73ecaf','stranded':'#ed8ac8'}.get(status,'#ffca68')
                ca.create_oval(px-4,py-4,px+4,py+4,fill=color,outline='')
            else:
                ca.create_oval(px-7,py-7,px+7,py+7,fill='#5de6fb',outline=TEXT)
                if math.hypot(vx,vy)>.02:
                    n=math.hypot(vx,vy);ca.create_line(px,py,px+16*vx/n,py-16*vy/n,fill='#5de6fb',arrow='last',width=2)
                ca.create_text(px,py-15,text=str(i+1),fill=TEXT)
        footer.configure(text=f'{tt:05.1f} / {ts[-1]:g} s   |   Cyan: boats   Amber: debris   |   Captured {counts["captured"]}   Floating {counts["floating"]}   Escaped {counts["escaped"]}   Stranded {counts["stranded"]}')
    root.after(60,draw)

table=tk.Toplevel(root);table.title('AQUA-HIVE V0.3 | Comparison results');table.configure(bg=NAVY);table.geometry('875x545+50+60')
banner(table,'V0.3 | Comparison results','Rows are named like the replay dropdown. Energy is modeled, not measured.')
nb=ttk.Notebook(table);nb.pack(fill='both',expand=True,padx=16,pady=(6,16))
cols=('Case','Fleet','Seconds','Captured','Escaped','Floating','Stranded','Energy (Wh)')
def tab(name,rows):
    fr=ttk.Frame(nb);nb.add(fr,text=name)
    tv=ttk.Treeview(fr,columns=cols,show='headings');tv.pack(fill='both',expand=True)
    for c in cols:tv.heading(c,text=c);tv.column(c,width=75 if c!='Case' else 150,anchor='center')
    for row in rows: tv.insert('','end',values=row)
for group,folder in groups:
    rows=[]
    for label,path in cases.items():
        if path.parent.parent.name!=folder:continue
        m=json.loads(path.with_name('summary.json').read_text(encoding='utf-8')); c=m.get('counts',{})
        rows.append([label,m.get('fleet',''),m.get('duration_s','')]+[c.get(x,'') for x in ('captured','escaped','floating','stranded')]+[round(m.get('energy_wh',0),2)])
    if rows:tab(group,rows)

ev=tk.Toplevel(root);ev.title('AQUA-HIVE V0.3 | OpenFOAM and hydraulic evidence');ev.configure(bg=NAVY);ev.geometry('930x650+110+100')
banner(ev,'V0.3 | Solver evidence','3D and depth-averaged runs are separate. The 3D moving startup stops at 0.12 s.')
eb=ttk.Notebook(ev);eb.pack(fill='both',expand=True,padx=16,pady=(6,16))
for name,path in [('Results report',rootdir/'RESULTS.md'),('3D qualification',runs/'evidence'/'3d-qualification.json'),('Hydraulic grid',runs/'depth-refinement.json'),('Pump increment',runs/'evidence'/'depth-pump-increment.json')]:
    if not path.is_file(): continue
    pp=ttk.Frame(eb);eb.add(pp,text=name)
    scroll=ttk.Scrollbar(pp);scroll.pack(side='right',fill='y')
    box=tk.Text(pp,wrap='word',yscrollcommand=scroll.set,bg='#f5f8fb',fg='#18354b',font=('Consolas',10),padx=14,pady=8)
    scroll.configure(command=box.yview);box.pack(fill='both',expand=True);box.insert('1.0',path.read_text(encoding='utf-8'));box.configure(state='disabled')
png=runs/'evidence'/'three-usv-velocity.png'
if png.is_file():
    im=ttk.Frame(eb);eb.add(im,text='Saved 3D flow image')
    photo=tk.PhotoImage(file=png)
    if photo.width()>950:photo=photo.subsample(2)
    ttk.Label(im,image=photo).pack(expand=True)
def show(win):
    win.deiconify();win.lift();win.focus_force()
for name,win in [('Comparison results',table),('Solver evidence',ev)]:
    ttk.Button(bar,text=name,command=lambda u=win:show(u)).pack(side='right',padx=3)
root.update()
show(root);root.attributes('-topmost',True);root.after(1100,lambda:root.attributes('-topmost',False))
Path(__file__).with_name('opened.json').write_text(json.dumps([{'title':w.title(),'mapped':bool(w.winfo_ismapped())} for w in (root,table,ev)]),encoding='utf-8')
draw();root.mainloop()


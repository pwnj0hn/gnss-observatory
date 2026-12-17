#!/usr/bin/env python3
"""Live terminal GNSS observatory. No persistent data collection."""
import argparse
import math
import statistics as stats
import threading
import time
from collections import deque
from datetime import datetime, timezone
from rich.text import Text
from textual.app import App, ComposeResult
from textual.containers import Horizontal, VerticalScroll
from textual.widgets import Static, Footer, TabbedContent, TabPane, Input, Button
import engine as e

GREEN = '#68ffc2'
TABS = ('radar','signals','position','integrity','timing','nmea','statistics','settings')

def fmt(v, spec='.2f', suffix=''):
    return '—' if v is None else format(v,spec)+suffix

def rgb(c): return '#%02x%02x%02x' % c

def satname(k): return e.PALETTE[k[0]][0]+k[1].zfill(2)

def offsets(points):
    if not points: return []
    _,lat,lon,_ = points[0]
    return [(6371008.8*math.radians((p[2]-lon+180)%360-180)*math.cos(math.radians(lat)),6371008.8*math.radians(p[1]-lat)) for p in points]

def percentile(values, p):
    a=sorted(values)
    if not a: return None
    i=(len(a)-1)*p; j=int(i)
    return a[j]+(a[min(j+1,len(a)-1)]-a[j])*(i-j)

def graph(vals, width=60, lo=0, hi=50):
    return ''.join('·' if v is None else e.SPARKS[max(0,min(7,round((v-lo)/max(hi-lo,.01)*7)))] for v in vals[-width:]).rjust(width,'·')

def scatter(points, w=45, h=17):
    if not points: return Text('Waiting for valid position…')
    scale=max(2,max(max(abs(x),abs(y)) for x,y in points))*1.1
    grid=[[' ']*w for _ in range(h)]
    for i in range(w): grid[h//2][i]='─'
    for i in range(h): grid[i][w//2]='│'
    def cell(x,y): return max(0,min(w-1,round((x/scale+1)*(w-1)/2))),max(0,min(h-1,round((1-y/scale)*(h-1)/2)))
    for x,y in points:
        c,r=cell(x,y); grid[r][c]='·' if grid[r][c]!='·' else '•'
    grid[h//2][w//2]='+'
    c,r=cell(*points[-1]); grid[r][c]='●'
    return Text(f'North ↑   ±{scale:.1f} m\n'+'\n'.join(''.join(row) for row in grid)+'\nWest ←                     → East',style=GREEN)

class Observatory(App):
    TITLE='GNSS OBSERVATORY'
    CSS='''
    Screen { background: #080d12; color: #b1c8bc; }
    #status { height: 1; color: #68ffc2; background: #14241f; }
    TabbedContent { height: 1fr; }
    TabPane { padding: 0; }
    .panel { border: round #285440; padding: 0 1; height: auto; }
    #sky { width: 43%; height: 1fr; }
    #right { width: 57%; height: 1fr; }
    #nav { height: auto; }
    #bars { height: auto; }
    #radarrow { height: 1fr; }
    #events { height: 4; }
    #settings Input { margin: 0 0 1 0; }
    Footer { background: #14241f; }
    '''
    BINDINGS=[(str(i+1),f'tab_{name}',name.title()) for i,name in enumerate(TABS)]+[('q','quit','Quit'),('f','freeze','Freeze'),('r','reset_history','Reset stats')]
    def __init__(self, port, baud, fps):
        super().__init__(); self.port=port; self.baud=baud; self.fps=fps
        self.stop=threading.Event(); self.thread=None; self.started=time.monotonic(); self.last_sample=0
        self.history=deque(maxlen=300); self.events=deque(maxlen=100); self.previous=None; self.frozen=False
        self.last_checks={}; self.threshold_drop=6.; self.threshold_hdop=3.; self.threshold_speed=100.; self.threshold_clock=2.; self.peak=0; self.fix_seconds=0; self.sample_time=None; self.trails={}
    def compose(self)->ComposeResult:
        yield Static('GNSS OBSERVATORY  |  Connecting…',id='status',markup=False)
        with TabbedContent(initial='radar'):
            with TabPane('1 Radar',id='radar'):
                with Horizontal(id='radarrow'):
                    yield Static(id='sky',classes='panel',markup=False)
                    with VerticalScroll(id='right'):
                        yield Static(id='nav',classes='panel',markup=False)
                        yield Static(id='bars',classes='panel',markup=False)
                yield Static(id='events',classes='panel',markup=False)
            for name in TABS[1:-1]:
                with TabPane(f'{TABS.index(name)+1} {name.title()}',id=name):
                    with VerticalScroll(): yield Static(id=f'{name}_body',classes='panel',markup=False)
            with TabPane('8 Settings',id='settings'):
                with VerticalScroll():
                    yield Static('SERIAL CONNECTION\nChanges apply when you press Reconnect.',markup=False)
                    yield Input(value=self.port,placeholder='Serial device',id='port')
                    yield Input(value=str(self.baud),placeholder='Baud rate',id='baud',type='integer')
                    yield Button('Reconnect',id='reconnect',variant='success')
                    yield Static('INTEGRITY THRESHOLDS · heuristic warnings',markup=False)
                    for key, label, value in [('drop','Common C/N₀ drop (dB)',6),('hdop','HDOP',3),('speed','Apparent speed (m/s)',100),('clock','Clock discontinuity (s)',2)]:
                        yield Static(label,markup=False)
                        yield Input(value=str(value),id='threshold_'+key,type='number')
                    yield Button('Apply thresholds',id='thresholds')
                    yield Static('Analysis: 300 signal samples (≈5 min), 3600 position samples (≈1 h).\nAll data stays in RAM. No recordings, replay or demo.\nF: freeze display only. R: reset analysis history.',markup=False)
        yield Footer()
    def on_mount(self):
        self.start_reader(); self.set_interval(1/self.fps,self.tick)
    def start_reader(self):
        self.stop=threading.Event(); self.thread=threading.Thread(target=e.reader,args=(self.port,self.baud,self.stop),daemon=True); self.thread.start()
    def on_unmount(self): self.stop.set()
    def on_button_pressed(self,event):
        if event.button.id=='thresholds':
            try:
                values=[float(self.query_one('#threshold_'+key,Input).value) for key in ('drop','hdop','speed','clock')]
                if not all(math.isfinite(v) and v>0 for v in values): raise ValueError
            except ValueError: self.notify('Thresholds must be positive numbers',severity='error'); return
            self.threshold_drop,self.threshold_hdop,self.threshold_speed,self.threshold_clock=values
            self.notify('Thresholds updated'); return
        if event.button.id!='reconnect': return
        try:
            port=self.query_one('#port',Input).value.strip(); baud=int(self.query_one('#baud',Input).value)
            if not port or baud<=0: raise ValueError
        except ValueError: self.notify('Enter a valid device and baud rate',severity='error'); return
        self.stop.set(); self.thread.join(timeout=1.5)
        if self.thread.is_alive(): self.notify('Reader is still stopping; retry.',severity='warning'); return
        self.port,self.baud=port,baud
        with e.lock:
            e.state.update(last_rx=0,last_fix=0,last_speed=0,last_gst=0,gsa_at=0,clock_at=0,error='Connecting…')
            e.state['sats_view'].clear(); e.state['used_groups'].clear(); e.state['raw'].clear(); e.state['types'].clear(); e.state['packets']=0; e.state['bad']=0
        self.action_reset_history(); self.start_reader()
    def action_freeze(self): self.frozen=not self.frozen; self.notify('Display frozen' if self.frozen else 'Live display')
    def action_reset_history(self):
        self.history.clear(); self.events.clear(); self.trails.clear(); self.previous=None; self.last_checks.clear(); self.peak=0; self.fix_seconds=0; self.sample_time=None; self.started=time.monotonic()
        with e.lock: e.state['positions'].clear(); e.state['gst_hist'].clear()
    def event(self, message): self.events.append(f'{datetime.now(timezone.utc):%H:%M:%S}  {message}')
    def sample(self,d,now):
        view=d['view']; values={k:v['snr'] for k,v in view.items()}; self.history.append((now,values))
        if self.sample_time is not None and d['fix'] and self.previous and self.previous['fix']: self.fix_seconds+=min(2,now-self.sample_time)
        self.sample_time=now; self.peak=max(self.peak,len(view))
        for k in list(self.trails):
            if k not in view: del self.trails[k]
        for k,v in view.items(): self.trails.setdefault(k,deque(maxlen=120)).append((v['az'],v['el']))
        p=self.previous; checks={}
        checks['Receiver link']='OK' if d['alive'] else 'NO DATA'
        checks['Position fix']='OK' if d['fix'] else 'NO FIX'
        try: checks['HDOP']='WARN: high HDOP' if float(d['hdop'])>self.threshold_hdop else 'OK'
        except (ValueError,TypeError): checks['HDOP']='NO DATA'
        checks['Signal consistency']='NO DATA' if not d['alive'] else 'BASELINE' if len(self.history)<10 else 'OK'
        if len(self.history)>=10 and d['alive']:
            old=self.history[-10][1]; common=[old[k]-v for k,v in values.items() if v is not None and old.get(k) is not None]
            if len(common)<4: checks['Signal consistency']='INSUFFICIENT DATA'
            elif stats.median(common)>=self.threshold_drop: checks['Signal consistency']=f'WARN: common C/N₀ drop ≥{self.threshold_drop:g} dB'
        checks['Position continuity']='NO DATA'
        checks['Clock continuity']='NO DATA'
        if p and d['fix'] and p['fix'] and d['lat'] is not None and p['lat'] is not None:
            dx,dy=offsets([(0,p['lat'],p['lon'],None),(0,d['lat'],d['lon'],None)])[-1]; dt=max(.1,now-p['time']); speed=math.hypot(dx,dy)/dt
            checks['Position continuity']=f'WARN: apparent speed >{self.threshold_speed:g} m/s' if speed>self.threshold_speed else 'OK'
        if p and d['clock'] and p['clock']:
            a,b=d['clock']; c,z=p['clock']; checks['Clock continuity']='WARN: UTC discontinuity' if abs((a-c)-(b-z))>self.threshold_clock else 'OK'
        if p:
            for k in sorted(view.keys()-p['view'].keys()): self.event(satname(k)+' acquired')
            for k in sorted(p['view'].keys()-view.keys()): self.event(satname(k)+' lost')
        for k,v in checks.items():
            if v!=self.last_checks.get(k) and (v.startswith('WARN') or (k in ('Receiver link','Position fix'))): self.event(k+': '+v)
        self.last_checks=checks; self.previous=dict(d,time=now)
    def tick(self):
        now=time.monotonic(); d=e.snapshot()
        if now-self.last_sample>=1:
            self.last_sample=now; self.sample(d,now)
        if self.frozen: return
        self.query_one('#status',Static).update(Text(f' GNSS OBSERVATORY  |  {"● LIVE" if d["alive"] else "○ WAIT"}  |  UTC {d["utc"]:8}  |  {self.port} @ {self.baud}  |  NMEA {d["packets"]}',style=GREEN))
        active=self.query_one(TabbedContent).active
        if active=='radar': self.radar(d,now)
        elif active in TABS[1:-1]: self.query_one(f'#{active}_body',Static).update(getattr(self,'show_'+active)(d,now))
    def radar(self,d,now):
        widget=self.query_one('#sky',Static); w=max(9,min(65,widget.size.width-4)); h=max(5,min(widget.size.height-4,w//2));
        # Older radar renderer uses equal dot-space aspect and fits its panel.
        art=e.render_radar(d['view'],d['used'],now*72%360,now,w,h,self.trails)
        widget.update(Text('SKY VIEW  ·  elevation rings 0°/30°/60°\n',style=GREEN)+Text.from_ansi('\n'.join(art)))
        # Panel headings and live fields have stable widths.
        t=Text('NAVIGATION STATUS\n',style=GREEN)
        fix=e.FIX_LABELS.get(d['fix'],str(d['fix'])); dim={'2':'2D','3':'3D'}.get(d['dimension'],'')
        t.append(f'{fix} {dim}\nPOS  {fmt(d["lat"],".6f")} / {fmt(d["lon"],".6f")}\nALT  {fmt(d["alt"],suffix=" m MSL")}   SPD {fmt(d["spd_kmh"],suffix=" km/h")}\nUSED {fmt(d["sats_total"],"d")}   DOP P:{d["pdop"]} H:{d["hdop"]} V:{d["vdop"]}\n')
        for name,(code,col) in e.PALETTE.items():
            if name=='Unknown' and not any(k[0]==name for k in d['view']): continue
            t.append(f'{code} {sum(k[0]==name for k in d["used"])}/{sum(k[0]==name for k in d["view"])}  ',style=rgb(col))
        t.append('\nGST 3D σ '+fmt(d['gst'][3] if d['gst'] else None,suffix=' m'))
        if d['error']: t.append('\n'+d['error'],style='yellow')
        self.query_one('#nav',Static).update(t)
        bar=Text('C/N₀ dB-Hz    ● used   ○ visible\n',style=GREEN); width=max(4,min(45,self.query_one('#bars').size.width-17))
        for k,v in sorted(d['view'].items(),key=lambda kv: (-(kv[1]['snr'] if kv[1]['snr'] is not None else -1),kv[0])):
            val=v['snr']; bar.append(f'{"●" if k in d["used"] else "○"} {satname(k):4} ',style=rgb(v['rgb'])); bar.append(e.smooth_bar(val,50,width) if val is not None else '·'*width,style=rgb(v['rgb'])); bar.append(f' {fmt(val,"2d")}\n')
        self.query_one('#bars',Static).update(bar)
        self.query_one('#events',Static).update(Text('EVENT LOG\n'+'\n'.join(list(self.events)[-2:]),style=GREEN))
    def show_signals(self,d,now):
        width=max(12,min(100,self.query_one('#signals_body').size.width-20)); t=Text('CONSTELLATION C/N₀ HISTORY   0–50 dB-Hz\n',style=GREEN)
        for name,(code,col) in e.PALETTE.items():
            values=[]
            for _,sample in self.history:
                v=[v for k,v in sample.items() if k[0]==name and v is not None]; values.append(stats.mean(v) if v else None)
            t.append(f'{name:8} {graph(values,width)} {fmt(values[-1] if values else None,".1f")}\n',style=rgb(col))
        t.append('\nSATELLITE WATERFALL  ·  dark to bright = 0–50 dB-Hz; blank = no measurement\n',style=GREEN)
        for k in sorted(d['view']):
            t.append(f'{satname(k):5} ',style=rgb(d['view'][k]['rgb']))
            for _,sample in list(self.history)[-width:]:
                v=sample.get(k)
                if v is None: t.append(' ')
                else:
                    f=max(0,min(1,v/50)); t.append(' ',style=f'on #{int(210*f):02x}{int(45+180*f):02x}{int(100-70*f):02x}')
            t.append(f' {fmt(d["view"][k]["snr"],"d")}\n')
        t.append('\nSKY SECTOR C/N₀ · rolling samples, 8 azimuth sectors × 3 elevation bands\n',style=GREEN)
        sectors={}
        for _, sample in self.history:
            for k,v in sample.items():
                if v is not None and k in d['view']:
                    info=d['view'][k]; sector=(min(2,info['el']//30),int((info['az']+22.5)%360//45)); sectors.setdefault(sector,[]).append(v)
        t.append('           N    NE     E    SE     S    SW     W    NW\n')
        for band in (2,1,0):
            t.append(f'{band*30:02}–{(band+1)*30:02}°  ')
            for az in range(8):
                vals=sectors.get((band,az),[]); v=stats.mean(vals) if vals else None
                t.append(f'{fmt(v,".0f"):>6}',style=GREEN if v is not None else 'grey50')
            t.append('\n')
        t.append('Sector values use current satellite angles.\n\nCURRENT SIGNALS / ELEVATION / AZIMUTH / TRACK CHANGE\n',style=GREEN)
        for k,v in sorted(d['view'].items()):
            sig=' '.join(f'{s or "legacy"}:{fmt(x[0],"d")}' for s,x in v['signals'].items()); trail=self.trails.get(k); delta=((v['az']-trail[0][0]+180)%360-180) if trail else 0
            t.append(f'{satname(k):5} EL {v["el"]:2}° AZ {v["az"]:3}° ΔAZ {delta:+4}°  {sig}\n')
        return t
    def show_position(self,d,now):
        p=offsets(d['positions']); t=Text('POSITION SCATTER  ·  relative to first valid sample\n',style=GREEN); t.append_text(scatter(p,max(15,min(55,self.query_one('#position_body').size.width-5))))
        if p:
            x,y=zip(*p); mx,my=stats.mean(x),stats.mean(y); radii=[math.hypot(a-mx,b-my) for a,b in p]; drift=[math.hypot(a,b) for a,b in p]
            t.append(f'\n\nSamples: {len(p)}\nMean offset: {math.hypot(mx,my):.2f} m\nR50 / R95 around mean: {percentile(radii,.5):.2f} / {percentile(radii,.95):.2f} m\nMax drift from first: {max(drift):.2f} m\nEast / North σ: {stats.pstdev(x):.2f} / {stats.pstdev(y):.2f} m\n\nAssumes stationary receiver. Not absolute accuracy. R resets reference.')
        return t
    def show_integrity(self,d,now):
        t=Text('GNSS INTEGRITY  ·  heuristic checks, not attack confirmation\n\n',style=GREEN)
        for k,v in self.last_checks.items():
            t.append(f'{k:24} '); t.append(v+'\n',style='yellow' if v.startswith('WARN') else GREEN if v=='OK' else 'grey70')
        t.append('\nEVENT LOG\n',style=GREEN); t.append('\n'.join(reversed(self.events))); return t
    def show_timing(self,d,now):
        t=Text('GNSS TIMING\n\n',style=GREEN); t.append(f'System UTC  {datetime.now(timezone.utc):%Y-%m-%d %H:%M:%S}\nGGA UTC     {d["utc"]}\n')
        if d['clock']:
            gnss,host=d['clock']; t.append(f'RMC UTC     {datetime.fromtimestamp(gnss,timezone.utc):%Y-%m-%d %H:%M:%S.%f}\nHost − GNSS at receipt: {host-gnss:+.3f} s\n')
        else: t.append('Waiting for valid dated RMC…\n')
        t.append('\nSerial message latency and host scheduling affect offset. Not a PPS measurement.'); return t
    def show_nmea(self,d,now):
        t=Text('LIVE NMEA  ·  latest validated sentences\n\n',style=GREEN); t.append('\n'.join(reversed(d['raw'][-60:]))); t.append('\n\nMESSAGE COUNTS\n'+'  '.join(f'{k}: {v}' for k,v in sorted(d['types'].items()))); return t
    def show_statistics(self,d,now):
        duration=now-self.started; t=Text('SESSION STATISTICS\n\n',style=GREEN); t.append(f'Analysis elapsed: {duration:.0f} s\nObserved fix time: {self.fix_seconds:.0f} s\nPeak visible: {self.peak}\nCurrent visible: {len(d["view"])}\nValid NMEA: {d["packets"]}\nRejected/parse errors: {d["bad"]}\n\n')
        for name,(code,col) in e.PALETTE.items():
            vals=[v for _,sample in self.history for k,v in sample.items() if k[0]==name and v is not None]
            if vals: t.append(f'{name:10} C/N₀ mean {stats.mean(vals):.1f}  min {min(vals)}  max {max(vals)} dB-Hz\n',style=rgb(col))
        t.append('\nSignal statistics cover the rolling five-minute sample window.'); return t

for name in TABS:
    def go(self, tab=name): self.query_one(TabbedContent).active=tab
    setattr(Observatory,'action_tab_'+name,go)

def main():
    p=argparse.ArgumentParser(description='Live GNSS Observatory TUI'); p.add_argument('-p','--port',default='/dev/ttyUSB0'); p.add_argument('-b','--baud',type=int,default=115200); p.add_argument('--fps',type=int,default=8); a=p.parse_args()
    if a.baud<=0 or not 1<=a.fps<=20: p.error('positive baud and FPS 1–20 required')
    Observatory(a.port,a.baud,a.fps).run()

if __name__=='__main__': main()

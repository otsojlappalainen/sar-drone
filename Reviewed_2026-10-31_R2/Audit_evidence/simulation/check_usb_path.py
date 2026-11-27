"""Bounded DC topology check, not a complete USB/transceiver/charger model.

ST USBLC6-2 DS4260 Rev7, Fig15/16 supplies diode orientation and parameters.
Unspecified diode parameters use ngspice defaults. Wiring R/L parasitics are
irrelevant to this DC check. Actual charger input leakage is NOT modeled;
the load sweep explicitly shows sensitivity to the unknown VBUS load.
"""
from pathlib import Path
import ctypes as c, os, json, csv
HERE=Path(__file__).resolve().parent
os.chdir(HERE)
dll_dir=os.add_dll_directory('C:/Program Files/KiCad/10.0/bin')
ng=c.CDLL('C:/Program Files/KiCad/10.0/bin/ngspice.dll')
messages=[]
CHAR=c.CFUNCTYPE(c.c_int,c.c_char_p,c.c_int,c.c_void_p)
EXIT=c.CFUNCTYPE(c.c_int,c.c_int,c.c_bool,c.c_bool,c.c_int,c.c_void_p)
DATA=c.CFUNCTYPE(c.c_int,c.c_void_p,c.c_int,c.c_int,c.c_void_p)
INIT=c.CFUNCTYPE(c.c_int,c.c_void_p,c.c_int,c.c_void_p)
BG=c.CFUNCTYPE(c.c_int,c.c_bool,c.c_int,c.c_void_p)
@CHAR
def log(msg,*args): messages.append(msg.decode('utf8',errors='replace'));return 0
@EXIT
def stop(*args): return 0
@DATA
def data(*args): return 0
@INIT
def init(*args): return 0
@BG
def bg(*args): return 0
ng.ngSpice_Init.argtypes=[CHAR,CHAR,EXIT,DATA,INIT,BG,c.c_void_p]
ng.ngSpice_Command.argtypes=[c.c_char_p]
ng.ngSpice_Circ.argtypes=[c.POINTER(c.c_char_p)]
assert ng.ngSpice_Init(log,log,stop,data,init,bg,None)==0
def command(s): return ng.ngSpice_Command(s.encode())
rows=[]
for old in [True,False]:
 for load in [385000,10000,1000]:
  stem=f'usb_{"rail_clamp" if old else "no_vbus_pin"}_{load}'
  net=f'''USB unplugged, live 3.31V USB pullup, conditional DC topology study
Vlogic logic 0 3.31
Rpullup logic dp 1500
Rload vbus 0 {load}
Rdefine dp 0 1e12
{'Dhigh dp vbus DHIGH' if old else '* replacement has no VBUS connection'}
Dlow 0 dp DLOW
Dzener 0 vbus DZENER
.model DHIGH D(BV=50 CJO=2p IBV=1m M=0.3333 RS=0.52 VJ=0.6 TT=0.1u)
.model DLOW D(BV=50 CJO=0.9p IBV=1m M=0.3333 RS=0.2 VJ=0.6 TT=0.1u)
.model DZENER D(BV=7.3 CJO=40p IBV=1m M=0.3333 RS=0.84 VJ=0.6 TT=0.1u)
.temp 27
.op
.end'''
  (HERE/(stem+'.cir')).write_text(net,encoding='ascii')
  lines=[s.encode() for s in net.splitlines()]
  arr=(c.c_char_p*(len(lines)+1))(*lines,None)
  start=len(messages)
  assert ng.ngSpice_Circ(arr)==0
  assert command('run')==0
  command('set wr_singlescale');command('set wr_vecnames')
  command(f'wrdata {stem}.txt v(dp) v(vbus) i(Vlogic)')
  out=HERE/(stem+'.txt');assert out.exists(),messages[start:]
  fields=out.read_text().splitlines()[-1].split()
  values=list(map(float,fields))
  rows.append(dict(Case=stem,VBUS_load_ohm=load,DP_V=values[-3],VBUS_V=values[-2],Pullup_current_A=-values[-1]))
  command('destroy all')
(HERE/'usb_path_log.txt').write_text('\n'.join(messages),encoding='utf8')
with (HERE/'usb_path_results.csv').open('w',newline='',encoding='utf-8-sig') as f:
 w=csv.DictWriter(f,list(rows[0]));w.writeheader();w.writerows(rows)
print(json.dumps(rows,indent=2))
assert rows[0]['VBUS_V']>2 and rows[3]['VBUS_V']<0.001

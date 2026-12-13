import json,sys
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, Polygon
g=json.load(open(sys.argv[1])); out=sys.argv[2]
edge=[(116.1161,123.9901),(118.1161,126.0141),(179.1161,125.5141),(181.1161,123.5141),(181.1161,87.5141),(178.0411,84.4931),(118.5291,84.4931),(116.1161,86.9061)]
def view(side, fn, callouts, title):
    mir = side=='B'
    X=lambda x: -x if mir else x
    fig,ax=plt.subplots(figsize=(11,7.6),dpi=150)
    ax.add_patch(Polygon([(X(x),y) for x,y in edge],closed=True,fc='#f3f1ea',ec='#555',lw=1.2))
    for t in g['tracks']:
        if t['L']==side:
            ax.plot([X(t['a'][0]),X(t['b'][0])],[t['a'][1],t['b'][1]],color='#d9a08a' if side=='F' else '#93abd0',lw=t['w']*3.2,solid_capstyle='round',zorder=2)
    for p in g['pads']:
        if p[side]:
            l,tp,r,bt=p['bb']; xs=sorted([X(l),X(r)])
            ax.add_patch(Rectangle((xs[0],tp),xs[1]-xs[0],bt-tp,fc='#b9b2a2',ec='none',zorder=3))
    for v in g['vias']:
        ax.add_patch(Circle((X(v['x']),v['y']),v['r'],fc='#9a9384',ec='none',zorder=3))
    for ref,(x,y) in g['fps'].items():
        if ref in ('J1','R5','R6','C7','J3','R3','U1','U3','SW1','U2','J2','U4'):
            ax.text(X(x),y-(2.4 if ref in('U1','U3') else 1.3),ref,ha='center',va='center',fontsize=8,color='#444',zorder=4,fontweight='bold')
    for (x,y,r,tag,txt,lx,ly) in callouts:
        ax.add_patch(Circle((X(x),y),r,fc='none',ec='#c0007a',lw=2.2,zorder=6))
        ax.annotate('',xy=(X(x),y),xytext=(X(lx),ly),arrowprops=dict(arrowstyle='-',color='#c0007a',lw=1.3),zorder=6)
        ax.text(X(lx),ly,f' {tag} ',ha='center',va='center',fontsize=10,fontweight='bold',color='white',
                bbox=dict(boxstyle='round,pad=0.25',fc='#c0007a',ec='none'),zorder=7)
    leg='\n'.join(f'{c[3]}  {c[4]}' for c in callouts)
    ax.text(0.0,-0.02,leg,transform=ax.transAxes,va='top',ha='left',fontsize=9.5,family='monospace')
    ax.set_title(title,fontsize=11,loc='left')
    xs=[X(x) for x,_ in edge]; ax.set_xlim(min(xs)-6,max(xs)+6); ax.set_ylim(130,79)
    ax.set_aspect('equal'); ax.axis('off')
    fig.savefig(fn,bbox_inches='tight'); plt.close(fig)
top=[(137.452,96.939,2.6,'A','SOIC-8 clip on J1 (ADC): pin 4 GND, pin 5 = SDI (mprj_io[2]), pin 7 = SDO (mprj_io[1]), pin 8 = 3V3',137.4,81.5),
     (165.954,121.958,0.9,'B','R6, left pad = CSB (mprj_io[3])',157.0,128.5),
     (166.081,118.656,0.9,'C','R5, left pad = SCK (mprj_io[4])',174.0,128.5),
     (165.588,90.589,0.9,'D','C7: solder bridge across it = ESP32 held in reset (Tier 1 only)',163.0,81.5),
     (135.801,110.02,2.3,'E','J3: fit a 2.54 mm shunt (or wire link): the 3.3 V rail is open without it',128.0,104.0),
     (160.566,103.525,0.9,'F','R3, right pad = ESP32 GPIO9 (BOOT): to GND at power-up for ROM download',152.0,81.5)]
bot=[(166.0,104.913,0.9,'G','scrape mask here: Caravel TX (pad 6), 19200 8N1 -> USB-UART RX',168.0,94.0),
     (161.0,101.5,0.9,'H','scrape mask here: Caravel RX (pad 5) <- USB-UART TX (optional)',156.0,94.0),
     (160.53,123.176,1.2,'GND','SW1 GND pin (through-hole)',150.0,129.0)]
view('F',out+'/v1_0_top_bodge.png',top,'SenseEdge v1.0 board, TOP side: housekeeping-SPI and power bodge points')
view('B',out+'/v1_0_bottom_bodge.png',bot,'SenseEdge v1.0 board, BOTTOM side (board flipped, as seen on the bench): console taps')
print('ok')

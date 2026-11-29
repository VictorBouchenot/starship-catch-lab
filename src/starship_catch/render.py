"""Portrait engineering preview from integrated states, no prescribed body path."""
from pathlib import Path
import json,subprocess
import numpy as np
from PIL import Image,ImageDraw,ImageFont,ImageFilter
from .dynamics import matrix,Config

W,H=720,1280
FONT='/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
BOLD='/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
def font(n,b=False):return ImageFont.truetype(BOLD if b else FONT,n)

def illustrated_sky():
    # Deterministic drawn atmosphere, not source footage or a measured weather field.
    hh=795;v=np.linspace(0,1,hh)[:,None,None]
    top=np.array([53,133,198.]);bottom=np.array([224,238,241.]);base=np.tile(top[None,None,:]*(1-v)+bottom[None,None,:]*v,(1,W,1))
    noise=np.random.default_rng(8).integers(0,255,(52,16),dtype=np.uint8)
    tex=np.asarray(Image.fromarray(noise).resize((W,hh),Image.Resampling.BICUBIC),dtype=float)-127
    base=np.clip(base+tex[:,:,None]*.045,0,255).astype(np.uint8)
    # Soft cloud deck: drawn texture, not weather data.
    rng=np.random.default_rng(21);lo=np.asarray(Image.fromarray(rng.integers(0,255,(9,6),dtype=np.uint8)).resize((W,hh),Image.Resampling.BICUBIC),dtype=float)/255
    mid=np.asarray(Image.fromarray(rng.integers(0,255,(26,16),dtype=np.uint8)).resize((W,hh),Image.Resampling.BICUBIC),dtype=float)/255
    dens=np.clip((lo*.7+mid*.3-.42)*3.2,0,1)*np.clip(v[:,:,0]*1.6,0,1)**.7
    cloud=np.array([196,208,220.])
    base=np.clip(base*(1-dens[:,:,None]*.75)+cloud*dens[:,:,None]*.75,0,255).astype(np.uint8)
    return Image.fromarray(base)

_SKY=illustrated_sky()

import os
REEL=os.environ.get('STARSHIP_REEL')=='1'

def frame(row,allh,flow=None,red_level=None,view=None):
    t=row[0];s=row[1:15];R=matrix(s[6:10]);pos=s[:3];latched=bool(row[26])
    img=Image.new('RGB',(W,H),'#070f1e');d=ImageDraw.Draw(img)
    d.text((36,30),'STARSHIP / SIMULATION',font=font(18,True),fill='#63d9d2')
    d.text((36,62),'La chute. Le flip. Les bras.',font=font(30,True),fill='white')
    if not REEL:
        d.rounded_rectangle((36,113,684,157),radius=8,fill='#172136')
        d.text((51,123),'PROTOTYPE PHYSIQUE 6 DDL · HYPOTHÈSES',font=font(16,True),fill='#f0c67c')
    # Scene camera is a display choice; body state is never altered here.
    target=np.array([pos[0]*max(0.,min(1.,(pos[2]-120)/350)),0.,max(65.,pos[2]-(6+22*(1-max(0.,min(1.,(pos[2]-100)/220)))))])
    blend=np.clip((pos[2]-150)/450,0,1);blend=blend*blend*(3-2*blend)
    zz=float(np.clip((pos[2]-120)/300,0,1));scale=6.2+3.0*zz*zz*(3-2*zz)
    if view=='tail':
        target=pos+R@np.array([0.,0.,-20.]);scale=19.
    direction=np.array([.30,-1.,.12]);direction/=np.linalg.norm(direction)
    right=np.cross(direction,[0,0,1]);right/=np.linalg.norm(right);up=np.cross(right,direction)
    origin=np.array([360.,600.]);polys=[];lines=[]
    def proj(p):
        q=np.asarray(p)-target
        return origin+scale*np.array([np.dot(q,right),-np.dot(q,up)])
    def poly(points,color,edge=None):
        pts=np.asarray(points);depth=float(np.mean((pts-target)@direction));polys.append((depth,[tuple(proj(x)) for x in pts],color,edge))
    def bar(a,b,width,color):
        a=np.array(a,float);b=np.array(b,float);v=b-a
        norm=np.linalg.norm(v);v=v/max(norm,1e-9)
        n=np.cross(v,[0,1,0]);
        if np.linalg.norm(n)<.1:n=np.cross(v,[1,0,0])
        n=n/np.linalg.norm(n)*width/2;m=np.cross(v,n)
        for u,z in [(n,m),(-n,m),(m,n),(-m,n)]:poly([a+u+z,a+u-z,b+u-z,b+u+z],color)
    # A framed illustrated sky and actual z=0 ground plane. Only display changes.
    img.paste(_SKY,(0,180));d=ImageDraw.Draw(img)
    def floorpoly(points,fill):d.polygon([tuple(proj(p))for p in points],fill=fill)
    floorpoly([[-600,-500,0],[600,-500,0],[600,800,0],[-600,800,0]],'#b1bc9e')
    for yy in range(-500,801,70):
        for xx in range(-550,600,100):
            a=proj([xx,yy,0]);b=proj([xx+25,yy,0]);d.line((*a,*b),fill='#a3b28e',width=2)
    floorpoly([[100,-500,.1],[600,-500,.1],[600,800,.1],[150,800,.1],[180,200,.1]],'#6ca1b2')
    floorpoly([[95,-500,.2],[111,-500,.2],[191,200,.2],[160,800,.2],[142,800,.2],[170,200,.2]],'#d6c6a3')
    floorpoly([[-160,-500,.3],[-135,-500,.3],[-135,800,.3],[-160,800,.3]],'#5f6b6e')
    for yy in range(-430,750,150):d.line((*proj([-147,yy,.4]),*proj([-147,yy+45,.4])),fill='#ded9c1',width=2)
    for xx,yy in [(-85,-120),(-85,145),(-110,60)]:floorpoly([[xx,yy,.5],[xx+20,yy,.5],[xx+20,yy+30,.5],[xx,yy+30,.5]],'#d8dbd5')
    floorpoly([[-75,-90,.15],[60,-90,.15],[60,95,.15],[-75,95,.15]],'#cad0cb')
    for yy in [-35,-5,25]:d.line((*proj([-75,yy,.2]),*proj([60,yy,.2])),fill='#e7eae2',width=2)
    scene=img.crop((24,180,696,925));d.rectangle((0,180,W,H),fill='#070f1e');img.paste(scene,(24,180));d=ImageDraw.Draw(img)
    # Ambient-air tracers are separate from the engine plume and world-advected.
    if flow is not None:
        cloud=Image.new('RGBA',(W,H),(0,0,0,0));cd=ImageDraw.Draw(cloud)
        for xx,yy,zz,alpha in flow:
            cx,cy=proj([xx,yy,zz]);cd.ellipse((cx-13,cy-6,cx+13,cy+6),fill=(246,252,250,int(alpha*255)))
        cloud=cloud.filter(ImageFilter.GaussianBlur(2));mask=Image.new('L',(W,H),0);ImageDraw.Draw(mask).rectangle((24,242,696,925),fill=255);img.paste(cloud,(0,0),Image.composite(cloud.getchannel('A'),Image.new('L',(W,H),0),mask));d=ImageDraw.Draw(img)
    # Illustrative mixing plume, tied to actual thrust, not acceleration.
    thrust=row[19]
    if thrust>5000:
        wake=Image.new('RGBA',(W,H),(0,0,0,0));wd=ImageDraw.Draw(wake)
        for j in range(20):
            age=(t*.65+j/20)%1
            body=np.array([np.sin(j*2.4)*age*8,np.cos(j*1.8)*age*6,-30-age*(18+thrust/1e6*12)])
            cx,cy=proj(pos+R@body);rx=4+age*22;ry=3+age*11
            wd.ellipse((cx-rx,cy-ry,cx+rx,cy+ry),fill=(242,239,229,int((1-age)*55*min(1,thrust/1e6))))
        wake=wake.filter(ImageFilter.GaussianBlur(3));mask=Image.new('L',(W,H),0);ImageDraw.Draw(mask).rectangle((24,242,696,925),fill=255);alpha=Image.composite(wake.getchannel('A'),Image.new('L',(W,H),0),mask);img.paste(wake,(0,0),alpha);d=ImageDraw.Draw(img)
    # Tower and bracing, schematic dimensions.
    tx=-24.;ty=0.;th=146.
    for x in [tx-5,tx+5]:
        for y in [-5,5]:bar([x,y,0],[x,y,th],1.2,'#455b6e')
    for z in np.arange(0,143,12):
        for y in [-5,5]:
            bar([tx-5,y,z],[tx+5,y,min(z+12,143)],.5,'#31485a');bar([tx+5,y,z],[tx-5,y,min(z+12,143)],.5,'#31485a')
        for x in [tx-5,tx+5]:bar([x,-5,z],[x,5,min(z+12,143)],.4,'#2d4354')
    # Closed fraction comes from the catch model, not a decorative timer here.
    closed=row[25];pady=4.7+3*(1-closed);padz=114.5
    for side in [-1,1]:
        bar([tx,side*5,padz],[8,side*pady,padz],1.5,'#97b8b8' if latched else '#6c858c')
        bar([tx,side*5,padz-7],[8,side*pady,padz],.6,'#486873')
    # Vehicle mesh, generic 52 m x9 m envelope. Coatings and fins schematic.
    def world(p):return pos+R@np.array(p)
    shape=json.loads((Path(__file__).resolve().parents[2]/'web/src/ship-shape.json').read_text())
    n=40;prof0=shape['profile_z_radius_m'];zs=np.array([q[0] for q in prof0],float);rs=np.array([q[1] for q in prof0],float)
    zi=np.unique(np.r_[np.arange(zs.min(),zs.max(),3.0),zs.max(),zs]);profile=[(float(z),float(np.interp(z,zs,rs))) for z in zi]
    # Requested aesthetic tint only. It is deliberately independent of heat/flux.
    f=max(0,min(1,(row[15]-10)/65));red=.72*f*f*(3-2*f) if red_level is None else red_level
    for i in range(n):
        a,b=2*np.pi*i/n,2*np.pi*(i+1)/n
        normal=np.array([np.cos((a+b)/2),np.sin((a+b)/2),0.]);shade=.72+.28*max(0,np.dot(R@normal,np.array([-.3,-.4,.85])))
        base=np.array([191,200,201]) if np.sin((a+b)/2)>.05 else np.array([36,44,51])
        tint=red*max(0,np.cos((a+b)/2))**.65
        base=base*(1-tint)+np.array([245,50,25])*tint
        color=tuple((base*shade).astype(int))
        for (za,ra),(zb,rb) in zip(profile[:-1],profile[1:]):
            poly([world([ra*np.cos(a),ra*np.sin(a),za]),world([ra*np.cos(b),ra*np.sin(b),za]),world([rb*np.cos(b),rb*np.sin(b),zb]),world([rb*np.cos(a),rb*np.sin(a),zb])],color)
        # Sparse surface seams are illustrative, not measured thermal-tile geometry.
        if np.sin((a+b)/2)<=.05:
            for zz in np.arange(-24,14,1.6):
                poly([world([4.505*np.cos(a),4.505*np.sin(a),zz]),world([4.505*np.cos(b),4.505*np.sin(b),zz]),world([4.505*np.cos(b),4.505*np.sin(b),zz+.05]),world([4.505*np.cos(a),4.505*np.sin(a),zz+.05])],'#4b5961')
        if np.sin((a+b)/2)>.05:
            for zz in np.arange(-24,14,2.0):
                poly([world([4.51*np.cos(a),4.51*np.sin(a),zz]),world([4.51*np.cos(b),4.51*np.sin(b),zz]),world([4.51*np.cos(b),4.51*np.sin(b),zz+.07]),world([4.51*np.cos(a),4.51*np.sin(a),zz+.07])],'#8b989e')
    # Flap display angle: proportional to the integrated flap-moment state (row[33], body y),
    # normalised by its peak in this run. Max 40 deg is a display scale, not a measured deflection.
    # Fore flaps take +angle, aft flaps -angle: an assumed allocation, not hardware data.
    tmax=max(float(np.max(np.abs(allh[:,33]))),1.)
    theta_max=np.deg2rad(40.)*float(np.clip(row[33]/tmax,-1,1))
    for flap in shape['flaps']:
        v=np.array(flap['vertices'],float);sg=np.sign(v[0,0]);roots=v[np.abs(np.abs(v[:,0])-4.35)<1e-6]
        piv=np.array([sg*4.35,0.,float(roots[:,2].mean())]);th=theta_max*(1 if flap['kind']=='forward' else -1)
        c,sn=np.cos(th),np.sin(th);rel=v-piv
        v2=piv+np.stack([rel[:,0]*c+rel[:,2]*sn,rel[:,1],-rel[:,0]*sn+rel[:,2]*c],axis=1)
        hot=min(1.,abs(theta_max)/np.deg2rad(40.))
        col=tuple(int(a*(1-hot)+b*hot) for a,b in zip((201,210,122),(244,236,90)))
        poly([world(q) for q in v2],'#%02x%02x%02x'%col,'#eef2b8')
    # Illustrative air streaks along the belly, aligned with the relative velocity. Not CFD.
    vrel=s[3:6];sp=np.linalg.norm(vrel);qdyn=.5*1.225*np.exp(-max(pos[2],0)/8500.)*sp*sp
    if qdyn>1500 and row[19]<5000:
        u=-vrel/max(sp,1e-9);alpha=min(1.,qdyn/4000)
        for j in range(14):
            zz=-22+3.4*j;ph=(t*.9+j*.37)%1;a0=world([4.7,((j*7)%5-2)*.7,zz])+u*ph*10
            bar(a0,a0+u*9,.22,'#4aa3e8' if alpha>.5 else '#7fb8e6')
    for side in [-1,1]:bar(world([0,side*4.5,14]),world([0,side*4.9,14]),.6,'#e7d7b6')
    # Exhaust lengths depend on actual integrated thrust. Cosmetic flame is not CFD.
    thrust=row[19];engine=slice(27,30)
    actual_engine=row[engine]
    offsets=[[-1.4,-.9],[1.4,-.9],[0,1.4]]
    # Engine bells on the aft face: 3 centre bells (the ones modelled) and 3 outer bells, schematic.
    for k,(ox,oy) in enumerate([(-1.4,-.9),(1.4,-.9),(0,1.4)]+[(2.9*np.cos(q),2.9*np.sin(q)) for q in (np.pi/6+2.1,np.pi/6+4.2,np.pi/6)]):
        on=k<3 and actual_engine[k]>5000;ring=[world([ox+(1.05 if k<3 else .85)*np.cos(q),oy+(1.05 if k<3 else .85)*np.sin(q),-26.2]) for q in np.linspace(0,2*np.pi,13)[:-1]]
        poly(ring,'#ffb878' if on else '#1b2127','#7c8790')
    for power,off in zip(actual_engine,offsets):
        if power>5000:
            length=7+22*power/2_450_000
            flicker=1+.04*np.sin(t*49)
            tail=world([off[0],off[1],-26-length*flicker])
            poly([world([off[0]-1,off[1],-26]),world([off[0]+1,off[1],-26]),tail],'#ed9568')
            poly([world([off[0]-.45,off[1]-.03,-26]),world([off[0]+.45,off[1]-.03,-26]),world([off[0],off[1]-.03,-26-length*.7])],'#ffe4b5')
    # Far to near. Restrict the scene to a clean viewport.
    overlay=Image.new('RGBA',(W,H),(0,0,0,0));pd=ImageDraw.Draw(overlay)
    for _,pts,color,edge in sorted(polys,key=lambda p:p[0],reverse=True):
        if all(p[1]<180 for p in pts) or all(p[1]>925 for p in pts):continue
        pd.polygon(pts,fill=color,outline=edge)
    mask=Image.new('L',(W,H),0);ImageDraw.Draw(mask).rectangle((24,180,W-24,925),fill=255)
    img.paste(overlay,(0,0),mask=Image.composite(overlay.getchannel('A'),Image.new('L',(W,H),0),mask));d=ImageDraw.Draw(img)
    d.rectangle((0,180,23,975),fill='#070f1e');d.rectangle((697,180,720,975),fill='#070f1e');d.rectangle((24,925,696,975),fill='#070f1e');d.rectangle((24,174,696,925),outline='#79afc9',width=2)
    # Local scene scale only. There is no global altitude axis beside the moving camera.
    d.text((36,184),f'Temps du modèle : {t:04.1f} s',font=font(22,True),fill='#173d56')
    d.text((36,220),'Air : traceurs ideaux | rouge visuel, pas temperature' ,font=font(14),fill='#264f67')
    # Contact detail, top view: same numbers as the contact model, no geometry moved.
    if t>=20 and row[3]<260:
        ox,oy,k=36,252,6.0;px,py=ox+118,oy+86
        d.rounded_rectangle((ox,oy,ox+236,oy+190),radius=8,fill='#edf3f0',outline='#a7bcc2')
        d.text((ox+8,oy+6),'CONTACT, VUE DE DESSUS',font=font(14,True),fill='#294c61')
        pads=4.7+3*(1-row[25])
        for sd in [-1,1]:
            d.rectangle((px-8*k,py+sd*pads*k-3,px+8*k,py+sd*pads*k+3),fill='#7aa7a3' if latched else '#9eb6b8',outline='#486873')
        cx,cy=px+row[1]*k,py+row[2]*k
        d.ellipse((cx-4.5*k,cy-4.5*k,cx+4.5*k,cy+4.5*k),outline='#6a7b84',width=2)
        Rm=matrix(row[7:11])
        for sd in [-1,1]:
            f=pos+Rm@np.array([0.,sd*4.7,14.]);fx,fy=px+f[0]*k,py+f[1]*k
            d.ellipse((fx-3,fy-3,fx+3,fy+3),fill='#c1572f',outline='white')
        d.line((px,py-62,px,py+62),fill='#8aa0a8',width=1)
        d.line((px,py+57,cx,py+57),fill='#c1572f',width=3);d.line((px,py+52,px,py+62),fill='#c1572f',width=2);d.line((cx,py+52,cx,py+62),fill='#c1572f',width=2)
        d.text((ox+8,oy+152),f'Écart x : {row[1]:+.1f} m',font=font(15,True),fill='#294c61');d.text((ox+8,oy+171),'Appuis : x de -8 à +8 m',font=font(12),fill='#294c61')
    xx=36;yy=903;length=20*scale
    d.line((xx,yy,xx+length,yy),fill='#294c61',width=2)
    d.line((xx,yy-4,xx,yy+4),fill='#294c61',width=2)
    d.line((xx+length,yy-4,xx+length,yy+4),fill='#294c61',width=2)
    d.text((xx,yy-23),'20 m · échelle locale',font=font(12),fill='#294c61')
    # A full-height dimensional comparison remains visible when the close camera crops the tower.
    d.rounded_rectangle((530,265,684,490),radius=8,fill='#edf3f0',outline='#a7bcc2')
    d.text((541,274),'MÊME ÉCHELLE',font=font(11,True),fill='#294c61')
    base_y=458;ss=1.0
    d.rectangle((554,base_y-143,565,base_y),fill='#677e89')
    d.line((560,base_y-146,560,base_y-143),fill='#496372',width=2)
    d.line((548,base_y,674,base_y),fill='#718983',width=1)
    d.polygon([(611,base_y-14),(620,base_y-14),(620,base_y-58),(615.5,base_y-66),(611,base_y-58)],fill='#c18470',outline='#50606a')
    d.line((565,base_y-51,626,base_y-51),fill='#506d76',width=2)
    d.text((540,base_y+4),'146 m',font=font(13,True),fill='#294c61')
    d.text((607,base_y+4),'52 m',font=font(13,True),fill='#294c61')
    cap='Chute à plat : l\'air freine le Ship' if t<9 else ('Flip : moteurs et ailerons le redressent' if t<15 else ('Approche des bras' if not latched else 'Contact simulé'))
    d.text((360,872),cap,font=font(20,True),fill='white',anchor='mm',stroke_width=3,stroke_fill='#0c2236')
    d.rounded_rectangle((372,898,690,918),radius=6,fill='#edf3f0');d.text((683,908),'Ailerons : braquage indicatif ∝ couple calculé',font=font(12),fill='#173d56',anchor='rm')
    phase='DESCENTE À PLAT' if t<9 else ('REDRESSEMENT PROPULSÉ' if t<15 else ('APPROCHE DES BRAS' if not latched else 'CONTACT SIMULÉ'))
    d.text((36,937),phase,font=font(17,True),fill='#63d9d2')
    # Readable mobile instruments, explicitly model outputs.
    d.rounded_rectangle((24,982,696,1134),radius=18,fill='#122035')
    vals=[('CENTRE DE MASSE',f'{pos[2]:.0f} m'),('VITESSE VERTICALE',f'{s[5]:.1f} m/s'),('INCLINAISON',f'{row[15]:.1f}°')]
    for i,(label,value) in enumerate(vals):
        xx=43+i*220;d.text((xx,1000),label,font=font(11,True),fill='#9baec2');d.text((xx,1024),value,font=font(27,True),fill='white')
    d.text((43,1073),f'POUSSÉE {thrust/1e6:.2f} MN',font=font(17,True),fill='#f2bf80')
    d.text((328,1073),f'MOTEURS >3 % : {int(row[16])} / 3',font=font(17,True),fill='#e4edf6')
    d.text((43,1105),'Sorties calculées, pas télémétrie du vol',font=font(12),fill='#8195a8')
    if not REEL:
        d.text((31,1154),'Gravité · traînée · rotation · ergols · poussée orientée',font=font(15),fill='#b6c7d6')
    if not REEL:
        d.text((31,1183),'Actionneurs finis et deux appuis avec contact amorti.',font=font(15),fill='#b6c7d6')
    if not REEL:
        d.text((31,1219),'Poussée minimale 20 % : hypothèse non vérifiée.',font=font(13),fill='#edbc86')
    d.text((31,1241),'Calcul inspiré d\'une capture de Starship, pas une reproduction.',font=font(13),fill='#7c91a7')
    return img


def main():
    root=Path(__file__).resolve().parents[2];h=np.loadtxt(root/'examples/contact-nominal.csv',delimiter=',')
    out=root/'examples/terminal-physics-preview.mp4';out.parent.mkdir(exist_ok=True)
    fps=24
    pipe=subprocess.Popen(['ffmpeg','-hide_banner','-loglevel','error','-y','-f','rawvideo','-vcodec','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r',str(fps),'-i','-','-an','-c:v','libx264','-preset','fast','-crf','22','-pix_fmt','yuv420p','-movflags','+faststart',str(out)],stdin=subprocess.PIPE)
    for j,t in enumerate(np.arange(0,h[-1,0],1/fps)):
        row=np.array([np.interp(t,h[:,0],h[:,k]) for k in range(h.shape[1])]);im=frame(row,h)
        pipe.stdin.write(im.tobytes())
        if j in [0,12*fps,24*fps,31*fps]:im.save(root/f'examples/preview-{j//fps:02}.png')
    pipe.stdin.close();ret=pipe.wait();assert ret==0;print(out)

if __name__=='__main__':main()

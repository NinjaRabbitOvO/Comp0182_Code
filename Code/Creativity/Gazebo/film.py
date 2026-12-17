import numpy as np, subprocess as sp,sys,itertools
from pathlib import Path
from PIL import Image,ImageFont,ImageDraw
out=Path('rendered')
out.mkdir(exist_ok=True)
fonts={s:ImageFont.truetype('C:/Windows/Fonts/arial'+('bd' if s>=24 else '')+'.ttf',s) for s in (17,19,21,24,30,34)}
colors=['#41a9e6','#ff894c','#00cb96','#d372ef','#ffc413','#31e6ff','#e4429a','#8294ac']
for n in (4,8):
 a=np.loadtxt(f'{n}.csv',delimiter=',',skiprows=1,usecols=(0,1,3,4,5,6,7,8)).reshape(-1,n,8)
 v=np.memmap(f'cam{n}.bin',mode='r',dtype=[('t','d'),('im','u1',(800,800,3))])
 goals=np.loadtxt(f'{n}.txt',skiprows=1).reshape(n,-1,2)
 delta=np.linalg.norm(a[:,:,2:4]-goals[:, -1],axis=2)
 gap=np.min([np.linalg.norm(a[:,i,2:4]-a[:,j,2:4],axis=1) for i,j in itertools.combinations(range(n),2)],axis=0)
 assert gap.min()>.424265 and delta[-1].max()<.01 and np.max(np.diff(v['t']))<.051
 print(n,len(v),gap.min(),delta[-1].max(),flush=True)
 proc=sp.Popen([sys.argv[1],'-v','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s','1280x800','-r','20','-i','-','-an','-c:v','libx264','-preset','veryfast','-crf','15','-pix_fmt','yuv420p','-movflags','+faststart',str(out/f'Gazebo_CBS_{n}.mp4')],stdin=sp.PIPE)
 for j,fr in enumerate(v):
  t=fr['t'];k=np.abs(a[:,0,0]-t).argmin()
  pic=Image.new('RGB',(1280,800),'#112132');pic.paste(Image.fromarray(fr['im']),(0,0))
  d=ImageDraw.Draw(pic)
  def line(x,y,s,size=19,col='#eff6fa'):
   d.text((x+800,y),s,font=fonts[size],fill=col)
  teal='#64e4d6';muted='#b2c6d7'
  line(32,32,'GAZEBO SIM 8     /     DART',19,teal)
  line(32,68,f'CBS   /   {n} robots',34)
  line(32,122,'Differential drive    •    0.50 m grid',21,muted)
  line(32,180,f'{t:05.2f} s',30);line(250,180,f'{int(a[k,0,1]):02d} / {goals.shape[1]-1}',30)
  line(32,218,'Simulation time',17,muted);line(250,218,'CBS step',17,muted)
  for x,txt in [(32,'Robot'),(140,'Goal (m)'),(331,'Error (m)')]:line(x,278,txt,17,muted)
  for i in range(n):
   y=315+36*i
   d.ellipse((834,y+4,849,y+19),fill=colors[i]);line(65,y,chr(65+i),19)
   x1,y1=goals[i,-1];line(140,y,f'({x1:.1f}, {y1:.1f})')
   line(331,y,f'{delta[k,i]:.3f}',19,teal if delta[k,i]<.01 else 'white')
  d.line((832,614,1248,614),fill='#476074')
  line(32,640,'At goal within 1 cm',21,muted);line(335,637,f'{sum(delta[k]<.01)} / {n}',24,teal)
  line(32,685,'Minimum gap so far',21,muted);line(335,682,f'{gap[:k+1].min():.3f} m',24)
  line(32,752,'Overhead camera   /   20 fps   /   1×',17,muted)
  if j==len(v)//2:pic.resize((640,400)).save(f'check{n}.png')
  proc.stdin.write(pic.tobytes())
 proc.stdin.close();assert proc.wait()==0

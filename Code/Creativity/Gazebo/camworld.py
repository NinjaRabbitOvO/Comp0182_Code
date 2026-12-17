import json,math
from pathlib import Path
def shape(geom,colour,friction=1):
 return f'<collision name="contact"><geometry>{geom}</geometry><surface><friction><ode><mu>{friction}</mu><mu2>{friction}</mu2></ode></friction></surface></collision><visual name="surface"><geometry>{geom}</geometry><material><diffuse>{colour} 1</diffuse><ambient>{colour} 1</ambient></material></visual>'
def mass(m,j):
 return f'<inertial><mass>{m}</mass><inertia><ixx>{j}</ixx><iyy>{j}</iyy><izz>{j}</izz></inertia></inertial>'
for n in [4,8]:
 r=json.loads(Path(f'CBS_{n}_run.json').read_text())
 T=r['makespan']
 txt=f'{n} {T}\n'
 s="""<sdf version="1.9"><world name="open_grid"><physics name="physics" type="ignored"><max_step_size>0.005</max_step_size><real_time_factor>0</real_time_factor></physics>
 <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
 <light name="sun" type="directional"><direction>0.2 0.3 -1</direction><diffuse>1 1 1 1</diffuse></light>
 <model name="floor"><static>true</static><link name="base"><pose>0 0 -0.05 0 0 0</pose>"""+shape('<box><size>5 5 0.1</size></box>','0.65 0.68 0.73')+'</link></model>'
 colours=['0.05 0.4 0.85','0.95 0.28 0.12','0 0.6 0.35','0.55 0.2 0.8','0.85 0.52 0','0.1 0.7 0.8','0.86 0.12 0.49','0.22 0.28 0.37']
 for i,(name,path) in enumerate(sorted(r['paths'].items())):
  p=[((x-4)/2,(y-4)/2) for x,y in path]
  txt+=' '.join(f'{x} {y}' for x,y in p+[p[-1]]*(T+1-len(p)))+'\n'
  s+=f'<model name="{name}"><pose>{p[0][0]} {p[0][1]} 0.071 0 0 0</pose><link name="chassis">'+mass(1,.006)+shape('<box><size>0.20 0.15 0.068</size></box>',colours[i])+'<visual name="heading"><pose>0.07 0 0.036 0 0 0</pose><geometry><box><size>0.02 0.12 0.005</size></box></geometry></visual></link>'
  for side,k in [('left',1),('right',-1)]:
   s+=f'<link name="{side}_wheel"><pose>0 {k*.09} -0.03 1.57079632679 0 0</pose>'+mass(.08,.00008)+shape('<cylinder><radius>0.04</radius><length>0.022</length></cylinder>','0.04 0.04 0.04')+f'</link><joint name="{side}" type="revolute"><parent>chassis</parent><child>{side}_wheel</child><axis><xyz expressed_in="__model__">0 1 0</xyz></axis></joint>'
   s+=f'<link name="skid{k}"><pose>{.08*k} 0 -0.055 0 0 0</pose>'+mass(.01,.00001)+shape('<sphere><radius>0.015</radius></sphere>','0.5 0.5 0.5',0)+f'</link><joint name="fix{k}" type="fixed"><parent>chassis</parent><child>skid{k}</child></joint>'

  s+='</model>'
 s=s.replace('<visual name="heading">','<visual name="lidar"><pose>-0.025 0 0.05 0 0 0</pose><geometry><cylinder><radius>0.039</radius><length>0.03</length></cylinder></geometry><material><ambient>0.025 0.025 0.025 1</ambient><diffuse>0.025 0.025 0.025 1</diffuse></material></visual><visual name="heading">')
 s+='<model name="marks"><static>true</static><link name="grid">'
 def line(x,y,w,h,c,z):
  return f'<visual name="m{len(s)}"><pose>{x} {y} {z} 0 0 0</pose><geometry><box><size>{w} {h} 0.001</size></box></geometry><material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material></visual>'
 for j in range(10):
  for w,h in [(1,0),(0,1)]:
   v=j*.5-2.25
   s+=line(h*v,w*v,4.51*w+.009,4.51*h+.009,'0.33 0.38 0.42',.001)
 for i,(name,path) in enumerate(sorted(r['paths'].items())):
  x,y=[(k-4)*.5 for k in path[-1]]
  for w,h in [(1,0),(0,1)]:
   for k in [-.172,.172]:s+=line(x+h*k,y+w*k,.344*w+.019,.344*h+.019,colours[i],.002)
 s+='</link></model>'
 s=s.replace('<light name=',"""<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
 <scene><ambient>0.65 0.65 0.65 1</ambient><background>0.14 0.18 0.22 1</background></scene>
 <model name="viewer"><static>true</static><pose>0 -1.7 6.8 0 1.326 1.5707963</pose><link name="link"><sensor name="overhead" type="camera"><always_on>true</always_on><update_rate>20</update_rate><topic>/overhead</topic><camera><horizontal_fov>0.82</horizontal_fov><image><width>800</width><height>800</height><format>R8G8B8</format></image><clip><near>0.1</near><far>50</far></clip></camera></sensor></link></model>
 <light name=""")
 Path(f'cam{n}.sdf').write_text(s+'</world></sdf>')
 Path(f'{n}.txt').write_text(txt)

import sys, types, math, xml.etree.ElementTree as ET, csv, re
from pathlib import Path
import numpy as np

WORK=Path(__file__).resolve().parents[2]/'Ejercicios'/'13-Trabajo_Final'/'Gazebo'/'src'/'manipulator_mcd'
PACKAGE=WORK/'manipulator_mcd'
VENDOR=WORK/'urdf'/'vendor'
ROOTS={'simulacion':WORK,'ur_description':VENDOR/'ur_description','kortex_description':VENDOR/'kortex_description','robotiq_description':VENDOR/'robotiq_description'}
apt=types.ModuleType('ament_index_python'); apps=types.ModuleType('ament_index_python.packages')
apps.get_package_share_directory=lambda name:str(ROOTS[name]); apt.packages=apps
sys.modules['ament_index_python']=apt; sys.modules['ament_index_python.packages']=apps
sys.path.insert(0,str(PACKAGE.parent))
import manipulator_mcd.xacro as xacro

def RPY(rpy):
 r,p,y=rpy; cr,sr=np.cos(r),np.sin(r); cp,sp=np.cos(p),np.sin(p); cy,sy=np.cos(y),np.sin(y)
 return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])
def vecattr(text,n=3,default=(0.,0.,0.)):
 if text is None:return np.array(default,float)
 return np.array([float(x) for x in text.split()],float)
def origin(node):
 if node is None:return np.eye(4)
 xyz=vecattr(node.get('xyz')); rpy=vecattr(node.get('rpy'))
 T=np.eye(4); T[:3,:3]=RPY(rpy); T[:3,3]=xyz; return T
def rodrigues(a,q):
 a=a/np.linalg.norm(a); K=np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0]])
 return np.eye(3)+np.sin(q)*K+(1-np.cos(q))*K@K
def parse_robot(name):
 if name=='scara_rrp':
  root=ET.parse(WORK/'urdf'/'robots'/'scara_rrp.urdf').getroot()
 else:
  source=WORK/'urdf'/'robots'/f'{name}.urdf.xacro'
  xml=xacro.process_file(str(source),mappings={'end_effector':'pusher','camera_enabled':'false'}).toxml()
  root=ET.fromstring(xml)
 links={e.get('name'):e for e in root.findall('link')}
 joints=[]
 for e in root.findall('joint'):
  par=e.find('parent').get('link'); ch=e.find('child').get('link')
  axis=vecattr(e.find('axis').get('xyz') if e.find('axis') is not None else None,default=(1,0,0))
  joints.append({'name':e.get('name'),'kind':e.get('type'),'parent':par,'child':ch,'origin':origin(e.find('origin')),'axis':axis})
 childmap={j['child']:j for j in joints}
 tips=[n for n in links if n.endswith('tool_pusher_link')]
 tip=tips[0] if tips else ('tool_slider' if name=='scara_rrp' else None)
 chain=[]; cur=tip
 while cur!='base_link':
  j=childmap[cur]; chain.append(j); cur=j['parent']
 chain.reverse()
 movable=[j for j in chain if j['kind'] in ('revolute','continuous','prismatic')]
 bodies={}
 for j in chain:
  link=links[j['child']]; ie=link.find('inertial')
  if ie is None:continue
  m=float(ie.find('mass').get('value')); io=ie.find('origin'); Tci=origin(io)
  it=ie.find('inertia'); I=np.array([[float(it.get('ixx')),float(it.get('ixy')),float(it.get('ixz'))],[float(it.get('ixy')),float(it.get('iyy')),float(it.get('iyz'))],[float(it.get('ixz')),float(it.get('iyz')),float(it.get('izz'))]])
  bodies[j['child']]={'m':m,'com':Tci[:3,3],'Rci':Tci[:3,:3],'I':I}
 return chain,movable,bodies,tip

def fk_data(chain,movable,bodies,q):
 qmap={j['name']:q[i] for i,j in enumerate(movable)}; T=np.eye(4); joint_frames={}; link_T={'base_link':T.copy()}; axes=[]; origins=[]; move_index={j['name']:i for i,j in enumerate(movable)}
 for j in chain:
  Tj=T@j['origin']; kind=j['kind']; qi=qmap.get(j['name'],0.)
  if kind in ('revolute','continuous','prismatic'):
   a=Tj[:3,:3]@j['axis']; p=Tj[:3,3]
   joint_frames[j['name']]={'axis':a,'origin':p,'parent_origin':T[:3,3].copy(),'Tj':Tj.copy(),'q':qi,'kind':kind,'joint':j}
   axes.append(a); origins.append(p)
   if kind in ('revolute','continuous'):
    M=np.eye(4); M[:3,:3]=rodrigues(j['axis'],qi); T=Tj@M
   else:
    M=np.eye(4); M[:3,3]=j['axis']*qi; T=Tj@M
  else:T=Tj
  link_T[j['child']]=T.copy()
 link_data={}
 link_counts={}; count=0
 for j in chain:
  if j['kind'] in ('revolute','continuous','prismatic'): count+=1
  link_counts[j['child']]=count
 for name,b in bodies.items():
  Tl=link_T[name]; Rc=Tl[:3,:3]@b['Rci']; pc=Tl[:3,3]+Tl[:3,:3]@b['com']
  Jv=np.zeros((3,len(movable))); Jw=np.zeros((3,len(movable)))
  ji=0
  for j in chain:
   if j['kind'] not in ('revolute','continuous','prismatic'):continue
   if ji >= link_counts[name]: break
   if j['kind'] in ('revolute','continuous'):
    Jw[:,ji]=joint_frames[j['name']]['axis']; Jv[:,ji]=np.cross(Jw[:,ji],pc-joint_frames[j['name']]['origin'])
   else:Jv[:,ji]=joint_frames[j['name']]['axis']
   ji+=1
  Iw=Rc@b['I']@Rc.T
  link_data[name]={'p':pc,'R':Rc,'Jv':Jv,'Jw':Jw,'Iw':Iw,**b}
 return link_data,joint_frames,link_T

def lagrange(chain,movable,bodies,q,dq,gvec):
 data,_,_=fk_data(chain,movable,bodies,q); n=len(movable); M=np.zeros((n,n)); grav=np.zeros(n); U=0.
 for b in data.values():
  M+=b['m']*b['Jv'].T@b['Jv']+b['Jw'].T@b['Iw']@b['Jw']
  grav-=b['m']*b['Jv'].T@gvec
  U-=b['m']*float(np.dot(gvec,b['p']))
 dMs=[]
 for k,j in enumerate(movable):
  h=1e-5 if j['kind']!='prismatic' else 1e-6
  qp=np.array(q,float); qm=np.array(q,float); qp[k]+=h; qm[k]-=h
  Mp=lagrange_M(chain,movable,bodies,qp); Mm=lagrange_M(chain,movable,bodies,qm)
  dMs.append((Mp-Mm)/(2*h))
 c=np.zeros(n)
 for i in range(n):
  for j in range(n):
   for k in range(n):
    Gamma=.5*(dMs[k][i,j]+dMs[j][i,k]-dMs[i][j,k])
    c[i]+=Gamma*dq[j]*dq[k]
 return M,c,grav,U
def lagrange_M(chain,movable,bodies,q):
 data,_,_=fk_data(chain,movable,bodies,q); n=len(movable); M=np.zeros((n,n))
 for b in data.values():M+=b['m']*b['Jv'].T@b['Jv']+b['Jw'].T@b['Iw']@b['Jw']
 return M

def rnea(chain,movable,bodies,q,dq,ddq,gvec):
 qmap={j['name']:q[i] for i,j in enumerate(movable)}; dqmap={j['name']:dq[i] for i,j in enumerate(movable)}; ddqmap={j['name']:ddq[i] for i,j in enumerate(movable)}
 # Base acceleration is -gravity in the Newton-Euler recursion.
 states={'base_link':{'p':np.zeros(3),'R':np.eye(3),'v':np.zeros(3),'w':np.zeros(3),'a':-gvec.copy(),'alpha':np.zeros(3)}}
 joint_frames={}; inertial={}
 for j in chain:
  P=states[j['parent']]; Tj=np.eye(4); Tj[:3,:3]=P['R']; Tj[:3,3]=P['p']; Tj=Tj@j['origin']; pJ=Tj[:3,3]; Rj=Tj[:3,:3]; r=pJ-P['p']
  vJ=P['v']+np.cross(P['w'],r)
  aJ=P['a']+np.cross(P['alpha'],r)+np.cross(P['w'],np.cross(P['w'],r))
  kind=j['kind']
  if kind in ('revolute','continuous','prismatic'):
   axis=Rj@j['axis']; qi=qmap[j['name']]; qdi=dqmap[j['name']]; qddi=ddqmap[j['name']]
   joint_frames[j['name']]={'axis':axis,'pJ':pJ,'pP':P['p'],'kind':kind}
   if kind in ('revolute','continuous'):
    R=Rj@rodrigues(j['axis'],qi); p=pJ; w=P['w']+axis*qdi; alpha=P['alpha']+axis*qddi+np.cross(P['w'],axis*qdi); v=vJ; a=aJ
   else:
    R=Rj; rshift=axis*qi; p=pJ+rshift; w=P['w']; alpha=P['alpha']; v=vJ+np.cross(P['w'],rshift)+axis*qdi; a=aJ+np.cross(P['alpha'],rshift)+np.cross(P['w'],np.cross(P['w'],rshift))+2*np.cross(P['w'],axis*qdi)+axis*qddi
  else:
   R=Rj; p=pJ; w=P['w']; alpha=P['alpha']; v=vJ; a=aJ
  states[j['child']]={'p':p,'R':R,'v':v,'w':w,'a':a,'alpha':alpha}
  if j['child'] in bodies:
   b=bodies[j['child']]; rcom=R@b['com']; pc=p+rcom; vc=v+np.cross(w,rcom); ac=a+np.cross(alpha,rcom)+np.cross(w,np.cross(w,rcom)); Rc=R@b['Rci']; Iw=Rc@b['I']@Rc.T
   F=b['m']*ac; N=Iw@alpha+np.cross(w,Iw@w)+np.cross(rcom,F)
   inertial[j['child']]={'F':F,'N':N,'pc':pc,'p':p,'Iw':Iw,'rcom':rcom}
 # Wrench accumulator at each link origin
 accum={k:{'F':v['F'].copy(),'N':v['N'].copy()} for k,v in inertial.items()}
 for j in reversed(chain):
  child=j['child']; parent=j['parent']; w=accum.get(child,{'F':np.zeros(3),'N':np.zeros(3)})
  f=w['F']; n=w['N']; jf=joint_frames.get(j['name'])
  if jf:
   if jf['kind'] in ('revolute','continuous'): tau=float(np.dot(jf['axis'],n))
   else:
    n=n+np.cross(states[child]['p']-jf['pJ'],f)
    tau=float(np.dot(jf['axis'],f))
   accum.setdefault('__tau__',{})[j['name']]=tau
   pJ=jf['pJ']
  else:
   pJ=states[child]['p']
  pp=states[parent]['p']; Nm=n+np.cross(pJ-pp,f)
  accum.setdefault(parent,{'F':np.zeros(3),'N':np.zeros(3)})
  accum[parent]['F']+=f; accum[parent]['N']+=Nm
 return np.array([accum['__tau__'][j['name']] for j in movable])


FILES={'scara_rrp':'dinamica_scara_rrp.csv','ur5e':'dinamica_ur5e.csv','kinova_gen3':'dinamica_kinova_gen3.csv'}
BASE=Path(__file__).resolve().parent

def actualizar(name, filename):
 path=BASE/filename
 with path.open(encoding='utf-8-sig',newline='') as f: rows=list(csv.reader(f,delimiter=';'))
 rows=[(r[:-1] if r and r[-1]=='' else r) for r in rows if any(cell for cell in r)]
 qmap={}; dqmap={}; ddqmap={}; gravity=np.array([0.,0.,-9.81])
 for row in rows:
  if len(row)<2: continue
  label,value=row[0],row[1]
  if label.startswith('Gravedad g_'):
   idx={'x':0,'y':1,'z':2}[label.split('_')[1][0]]; gravity[idx]=float(value)
  m=re.match(r'^(q|dq|ddq)(\d+)(?:\s|$)',label)
  if m:
   dest={'q':qmap,'dq':dqmap,'ddq':ddqmap}[m.group(1)]; dest[int(m.group(2))-1]=float(value)
 chain,movable,bodies,tip=parse_robot(name); n=len(movable)
 q=np.array([qmap[i] for i in range(n)]); dq=np.array([dqmap[i] for i in range(n)]); ddq=np.array([ddqmap[i] for i in range(n)])
 M,c,g,_=lagrange(chain,movable,bodies,q,dq,gravity); tau_el=M@ddq+c+g; tau_ne=rnea(chain,movable,bodies,q,dq,ddq,gravity)
 unit='N' if name=='scara_rrp' else 'N·m'
 # Preserve editable input rows; replace all output rows with fresh calculations.
 out=rows[:]
 for ix,row in enumerate(out):
  if row and row[0].startswith(('Matriz de masa','c(q,dq)','g(q)','tau Euler','tau Newton','Comparación')):
   out=out[:ix]; break
 out += [[],['Matriz de masa M(q) — Euler–Lagrange (kg·m²; prismática según coordenada)','—']]
 out += [[f'M[{i+1},{j+1}]',f'{M[i,j]:.12g}'] for i in range(n) for j in range(n)]
 for label,vec in [('c(q,dq)',c),('g(q)',g),('tau Euler–Lagrange',tau_el),('tau Newton–Euler / RNEA',tau_ne)]:
  out += [[],[f'{label} [{unit}]','—']]
  out += [[f'{label}[{i+1}]',f'{v:.12g}'] for i,v in enumerate(vec)]
 out += [[],['Comparación','Valor'],['max_abs(tau_EL - tau_NE)',f'{np.max(np.abs(tau_el-tau_ne)):.12g}'],['simetría max_abs(M-Mᵀ)',f'{np.max(np.abs(M-M.T)):.12g}'],['menor autovalor de M',f'{np.linalg.eigvalsh(M)[0]:.12g}']]
 with path.open('w',encoding='utf-8-sig',newline='') as f: csv.writer(f,delimiter=';',lineterminator='\n').writerows(out)
 print(f'{filename}: actualizado; max |tau_EL-tau_NE|={np.max(np.abs(tau_el-tau_ne)):.3g}')

if __name__=='__main__':
 for name,filename in FILES.items(): actualizar(name,filename)

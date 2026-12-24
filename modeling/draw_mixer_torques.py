import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyArrowPatch
import numpy as np

fig,axs=plt.subplots(1,3,figsize=(15,7),facecolor='#f7f9fc')
cols=['#dc6546','#2977c8','#8b55bd']
fig.text(.05,.94,'How vane forces make each torque',fontsize=25,weight='bold',color='#15243b')
fig.text(.05,.887,'Top views • forces act on the vehicle • CG is above this exhaust plane',fontsize=13,color='#526176')
patterns=[[1,0,-1,0],[0,1,0,-1],[1,1,1,1]]
for j,ax in enumerate(axs):
 col=cols[j];ax.set_aspect('equal');ax.set_xlim(-1.9,1.9);ax.set_ylim(-2.25,2.15);ax.axis('off')
 ax.text(0,1.87,[r'Pure $+\tau_x$: TIP',r'Pure $+\tau_y$: TIP',r'Pure $+\tau_z$: SPIN'][j],ha='center',fontsize=17,color=col,weight='bold')
 ax.add_patch(Circle((0,0),1.22,facecolor='#e5edf5',edgecolor='#718297',lw=2))
 for i,a in enumerate([0,np.pi/2,np.pi,3*np.pi/2]):
  er=np.array([np.cos(a),np.sin(a)]);et=np.array([-np.sin(a),np.cos(a)])
  p=.18*er;q=1.12*er
  ax.plot([p[0],q[0]],[p[1],q[1]],lw=10,color='#dfa52d',solid_capstyle='round',zorder=2)
  lab=1.43*er
  ax.text(lab[0],lab[1],f'V{i+1}',ha='center',va='center',fontsize=11,color='#526176')
  v=patterns[j][i]
  if v:
   p=.72*er;q=p+.62*v*et
   ax.add_patch(FancyArrowPatch(p,q,arrowstyle='-|>',mutation_scale=20,color=col,lw=3,zorder=4))
   ax.add_patch(Circle(p,.035,color=col,zorder=5))
 ax.add_patch(Circle((0,0),.08,color='white',ec='#526176',zorder=5))
 ax.text(0,-1.7,[r'$F_1=+f,\quad F_3=-f$',r'$F_2=+f,\quad F_4=-f$',r'$F_1=F_2=F_3=F_4=f$'][j],ha='center',fontsize=14,color=col)
 ax.text(0,-2.04,[r'$\tau_x=2Lf$',r'$\tau_y=2Lf$',r'$\tau_z=4af$'][j],ha='center',fontsize=19,color=col)
 if j==0:
  ax.text(-1.8,1.22,'+y ↑',fontsize=10,color='#526176')
  ax.text(.98,-.32,'+x →',fontsize=10,color='#526176')
fig.text(.05,.12,'L = distance below CG.   a = radial distance to the effective force location.',fontsize=12,color='#15243b')
fig.text(.05,.065,'Signed forces use the previous convention: V1 up, V2 left, V3 down, V4 right are positive.',fontsize=11,color='#526176')
fig.subplots_adjust(top=.81,bottom=.18,left=.035,right=.98,wspace=.13)
fig.savefig('modeling/mixer_torque_patterns.png',dpi=180,facecolor=fig.get_facecolor())

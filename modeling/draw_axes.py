import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, FancyArrowPatch, Arc
import numpy as np
from pathlib import Path

out=Path(__file__).resolve().parent
fig=plt.figure(figsize=(15,8.6),facecolor='#f7f9fc')
gs=fig.add_gridspec(2,3,height_ratios=[3.7,1.5],hspace=.14,wspace=.16)
colors=['#dc6546','#2977c8','#8b55bd']
fig.text(.055,.945,'Three rotations. Three correcting torques.',fontsize=24,weight='bold',color='#15243b')
fig.text(.055,.899,'Body axes: z points toward the nose; x and y point across the body.',fontsize=13,color='#526176')

def arrow(ax,p,q,c,lw=2.4):
 ax.add_patch(FancyArrowPatch(p,q,arrowstyle='-|>',mutation_scale=15,color=c,lw=lw))

def rotation(ax,c,r,start,end,col):
 t=np.linspace(np.deg2rad(start),np.deg2rad(end),70)
 x=c[0]+r*np.cos(t);y=c[1]+r*np.sin(t)
 ax.plot(x,y,color=col,lw=3)
 arrow(ax,(x[-4],y[-4]),(x[-1],y[-1]),col,2.7)

for i in range(3):
 ax=fig.add_subplot(gs[0,i]);ax.set_aspect('equal');ax.set_xlim(-1.8,1.8);ax.set_ylim(-2.1,2.55);ax.axis('off')
 col=colors[i]
 ax.text(0,2.25,['ABOUT x','ABOUT y','ABOUT z'][i],ha='center',fontsize=15,color=col,weight='bold')
 if i<2:
  ax.add_patch(Rectangle((-.3,-1.35),.6,2.7,facecolor='#dce3ec',edgecolor='#54657b',lw=2))
  ax.add_patch(Rectangle((-.3,-1.35),.6,.48,facecolor='#9ba9ba',edgecolor='#54657b',lw=1.5))
  for vx in [-.15,.15]: ax.plot([vx,vx],[-1.27,-.93],color='#e4ac36',lw=3)
  arrow(ax,(0,0),(0,1.8),'#526176',1.7);ax.text(.12,1.63,'z / nose',fontsize=11,color='#526176')
  arrow(ax,(0,0),(1.38,0),col,1.7);ax.text(1.42,-.05,['y','x'][i],fontsize=13,color=col)
  ax.add_patch(Circle((0,0),.13,facecolor='white',edgecolor=col,lw=2,zorder=5))
  if i==0: ax.add_patch(Circle((0,0),.035,color=col,zorder=6))
  else:
   ax.plot([-.065,.065],[-.065,.065],color=col,lw=1.8,zorder=6)
   ax.plot([-.065,.065],[.065,-.065],color=col,lw=1.8,zorder=6)
  rotation(ax,(0,0),.85,-35,125,col) if i==0 else rotation(ax,(0,0),.85,215,55,col)
  ax.text(-1.55,.25,r'$\tau_x$' if i==0 else r'$\tau_y$',fontsize=21,color=col)
  ax.text(0,-1.7,['View along x (x points toward you)','View along y (y points away)'][i],ha='center',fontsize=10,color='#526176')
 else:
  ax.add_patch(Circle((0,0),1.05,facecolor='#dce3ec',edgecolor='#54657b',lw=2))
  for a in [0,np.pi/2,np.pi,3*np.pi/2]:
   ax.plot([.12*np.cos(a),.9*np.cos(a)],[.12*np.sin(a),.9*np.sin(a)],color='#e4ac36',lw=7,solid_capstyle='round')
  arrow(ax,(0,0),(1.5,0),'#526176',1.7);ax.text(1.55,-.05,'x',fontsize=13,color='#526176')
  arrow(ax,(0,0),(0,1.5),'#526176',1.7);ax.text(.1,1.47,'y',fontsize=13,color='#526176')
  ax.add_patch(Circle((0,0),.13,facecolor='white',edgecolor=col,lw=2,zorder=5))
  ax.add_patch(Circle((0,0),.035,color=col,zorder=6))
  rotation(ax,(0,0),1.32,30,155,col)
  ax.text(-1.6,.7,r'$\tau_z$',fontsize=21,color=col)
  ax.text(0,-1.7,'Top view: nose toward you; z out of page',ha='center',fontsize=10,color='#526176')
 ax.text(0,-2.02,['TIPS in the y–z plane','TIPS in the x–z plane','SPINS around the body'][i],ha='center',fontsize=12,weight='bold',color='#15243b')

ax=fig.add_subplot(gs[1,:]);ax.axis('off');ax.set_xlim(0,1);ax.set_ylim(0,1)
boxes=[(.01,.23,.26,.58,'3 attitude controllers','Tilt + heading errors, and rotation rates'),(.37,.23,.23,.58,'MIXER','Combines the three torque requests'),(.71,.23,.28,.58,'4 vane force requests','Then map forces → vane angles → servos')]
for x,y,w,h,t,s in boxes:
 ax.add_patch(Rectangle((x,y),w,h,facecolor='white',edgecolor='#cbd5e2',lw=1.5))
 ax.text(x+w/2,y+h*.68,t,ha='center',fontsize=13,weight='bold',color='#15243b')
 ax.text(x+w/2,y+h*.28,s,ha='center',fontsize=9,color='#526176')
arrow(ax,(.278,.52),(.36,.52),'#526176',1.8)
ax.text(.32,.75,r'$\tau_x,\tau_y,\tau_z$',ha='center',fontsize=14,color='#15243b')
arrow(ax,(.61,.52),(.70,.52),'#526176',1.8)
ax.text(.655,.75,r'$F_1,F_2,F_3,F_4$',ha='center',fontsize=12,color='#15243b')
fig.text(.055,.038,'Schematic only. Curved arrows show positive rotation; actual vane/linkage signs need calibration.',fontsize=10,color='#68778b')
fig.subplots_adjust(top=.85,bottom=.085,left=.045,right=.96)
fig.savefig(out/'booster_three_axes.png',dpi=180,facecolor=fig.get_facecolor())
fig.savefig(out/'booster_three_axes.svg',facecolor=fig.get_facecolor())

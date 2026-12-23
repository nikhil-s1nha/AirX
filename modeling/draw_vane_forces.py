import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle, FancyArrowPatch
import numpy as np

fig,ax=plt.subplots(figsize=(9,9),facecolor='#f7f9fc')
ax.set_facecolor('#f7f9fc');ax.set_aspect('equal');ax.set_xlim(-2.65,2.65);ax.set_ylim(-2.65,2.9);ax.axis('off')
fig.text(.5,.95,'These arrows are lateral forces',ha='center',fontsize=23,weight='bold',color='#16253b')
fig.text(.5,.907,'Looking down from the nose toward the exhaust',ha='center',fontsize=13,color='#536479')
ax.add_patch(Circle((0,0),1.48,facecolor='#e5edf5',edgecolor='#718297',lw=2.5))
ax.text(-1.44,-1.67,'Exhaust cross-section',fontsize=11,color='#536479')
for i,phi in enumerate([0,np.pi/2,np.pi,3*np.pi/2]):
 er=np.array([np.cos(phi),np.sin(phi)]);et=np.array([-np.sin(phi),np.cos(phi)])
 # A radial vane, supported and actuated at its outer end. No centre actuator.
 p=.28*er;q=1.32*er
 ax.plot([p[0],q[0]],[p[1],q[1]],color='#dca027',lw=15,solid_capstyle='round',zorder=3)
 p=1.28*er;q=1.76*er
 ax.plot([p[0],q[0]],[p[1],q[1]],color='#65778c',lw=3,zorder=2)
 centre=1.92*er
 ax.add_patch(Rectangle((centre[0]-.17,centre[1]-.17),.34,.34,facecolor='#65778c',edgecolor='#42556b',zorder=3))
 ax.text(centre[0],centre[1],'S',ha='center',va='center',color='white',weight='bold',fontsize=12,zorder=4)
 # Force acts on vane interior, not at the servo.
 p=.92*er;q=p+.78*et
 ax.add_patch(FancyArrowPatch(p,q,arrowstyle='-|>',mutation_scale=25,lw=4,color='#d84e43',zorder=5))
 ax.add_patch(Circle(p,.045,color='#d84e43',zorder=6))
 label=q+.15*er+.08*et
 ax.text(label[0],label[1],f'$F_{i+1}$',color='#d84e43',fontsize=22,ha='center',va='center')
 lab=.53*er-.19*et
 ax.text(lab[0],lab[1],f'V{i+1}',fontsize=12,ha='center',va='center',color='#5e4713',zorder=6)
ax.add_patch(Circle((0,0),.13,facecolor='white',edgecolor='#2874bd',lw=2,zorder=7))
ax.add_patch(Circle((0,0),.035,facecolor='#2874bd',zorder=8))
ax.text(.17,-.17,'+z / thrust toward you',fontsize=10,color='#2874bd',ha='left')
ax.text(-2.35,2.37,'RED: force on the vane / vehicle',fontsize=13,color='#d84e43',weight='bold')
ax.text(-2.35,2.13,'S: outside servo (linkage simplified)',fontsize=11,color='#536479')
ax.text(0,-2.26,'All four positive forces shown would produce spin.',ha='center',fontsize=13,color='#16253b',weight='bold')
ax.text(0,-2.49,'Each force can reverse when its vane deflects the other way.',ha='center',fontsize=11,color='#536479')
fig.subplots_adjust(left=.04,right=.96,top=.87,bottom=.04)
fig.savefig('modeling/vane_lateral_forces.png',dpi=170,facecolor=fig.get_facecolor())

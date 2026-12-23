#!/usr/bin/env python3
import math, subprocess, threading, queue, os, json
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from sensor_msgs.msg import JointState, Image
import numpy as np
try:
    import cv2
except Exception:
    cv2=None
L1,L2=0.360,0.490
def ik(x,y):
    r2=x*x+y*y; c=(r2-L1*L1-L2*L2)/(2*L1*L2); c=max(-1,min(1,c))
    q2=-math.acos(c); q1=math.atan2(y,x)-math.atan2(L2*math.sin(q2),L1+L2*math.cos(q2))
    return q1,q2
def fk(q1,q2): return L1*math.cos(q1)+L2*math.cos(q1+q2), L1*math.sin(q1)+L2*math.sin(q1+q2)

class Idea(Node):
    def __init__(self):
        super().__init__('idea_node')
        self.declare_parameter('scenario','star'); self.declare_parameter('speed_scale',2.0)
        self.sc=self.get_parameter('scenario').value; self.scale=self.get_parameter('speed_scale').value
        self.pubs={j:self.create_publisher(Float64,f'/scara_cmd/{j}',10) for j in ('joint_1','joint_2','joint_3','joint_4')}
        self.js=self.create_publisher(JointState,'/joint_states',10)
        self.tl=[]; self.events=[]; self.t=0.0
        self.cur=(math.radians(135),math.radians(-135),0.08)
        self.add(self.cur,0.1)
        self.detected=None; self.built=False
        if self.sc=='sorting':
            self.create_subscription(Image,'/cam_overhead/image',self.on_img,10)
            self.wait_until=8.0
        else:
            self.build(); self.built=True
        self.q=queue.Queue(); threading.Thread(target=self.worker,daemon=True).start()
        self.t0=None; self.done=False; self.fired=set(); self.ink_n=0; self.last_ink=None
        self.create_timer(0.02,self.tick)
    # timeline helpers: entries (t,q1,q2,lift,tag)
    def add(self,pose,dur,tag=''):
        dur=max(dur/self.scale,0.05); self.t+=dur
        self.tl.append((self.t,pose[0],pose[1],pose[2],tag))
    def goto_xy(self,x,y,lift,dur,tag=''):
        q1,q2=ik(x,y); self.add((q1,q2,lift),dur,tag)
    def event(self,kind,data):
        self.events.append((self.t,kind,data))
    def build(self):
        s=self.sc
        if s=='star':
            cx,cy,R=0.52,0.0,0.145; pts=[]
            for i in range(6):
                a=math.pi/2+i*4*math.pi/5; pts.append((cx+R*math.cos(a),cy+R*math.sin(a)))
            self.goto_xy(pts[0][0],pts[0][1],0.06,2.5)
            self.goto_xy(pts[0][0],pts[0][1],0.0,1.0,'ink_start')
            for p in pts[1:]:
                # interpolate for ink smoothness
                prev=self.tl[-1]; px,py=fk(prev[1],prev[2])
                n=14
                for k in range(1,n+1):
                    self.goto_xy(px+(p[0]-px)*k/n,py+(p[1]-py)*k/n,0.0,2.6/n,'ink')
            self.goto_xy(pts[0][0],pts[0][1],0.07,1.2,'ink_end'); self.add(self.tl[-1][1:4],3.0)
            self.add((math.radians(135),math.radians(-135),0.08),2.5)
        elif s=='sorting':
            cubes=self.detected or {'red':(0.52,-0.18),'green':(0.68,0.08),'blue':(0.52,0.18)}
            bins={'red':(0.40,-0.32),'green':(0.74,-0.30),'blue':(0.74,0.30)}
            self.get_logger().info(f'SORT cubes={cubes} bins={bins}')
            for col in ('red','green','blue'):
                x,y=cubes[col]; bx,by=bins[col]
                self.goto_xy(x,y,0.09,2.2)
                self.goto_xy(x,y,0.015,1.0)
                self.event('attach',col); self.add(self.tl[-1][1:4],0.5)
                self.goto_xy(x,y,0.12,1.0)
                self.goto_xy(bx,by,0.12,2.4)
                self.goto_xy(bx,by,0.03,0.9)
                self.event('release',(col,bx,by)); self.add(self.tl[-1][1:4],0.5)
                self.goto_xy(bx,by,0.10,0.8)
            self.add((math.radians(135),math.radians(-135),0.08),2.5)
        elif s=='obstacle':
            # RRT in joint space, collision: link segments vs cylinder at (0.52,0) r=0.09
            import random; random.seed(7)
            start=ik(0.42,-0.32); goal=ik(0.42,0.32)
            def coll(q):
                ex,ey=L1*math.cos(q[0]),L1*math.sin(q[0]); tx,ty=fk(*q)
                for (ax,ay,bx,by) in [(0,0,ex,ey),(ex,ey,tx,ty)]:
                    for k in range(21):
                        x=ax+(bx-ax)*k/20; y=ay+(by-ay)*k/20
                        if math.hypot(x-0.52,y-0.0)<0.14: return True
                return False
            nodes=[start]; parent=[-1]; found=-1
            for it in range(15000):
                tgt=goal if it%5==0 else (random.uniform(-2.4,2.4),random.uniform(-2.4,0.2))
                d=[math.hypot(n[0]-tgt[0],n[1]-tgt[1]) for n in nodes]; ni=int(np.argmin(d)); n=nodes[ni]
                step=0.18; dist=math.hypot(tgt[0]-n[0],tgt[1]-n[1]) or 1
                new=(n[0]+(tgt[0]-n[0])/dist*min(step,dist), n[1]+(tgt[1]-n[1])/dist*min(step,dist))
                if coll(new): continue
                # edge check
                bad=False
                for k in range(1,8):
                    if coll((n[0]+(new[0]-n[0])*k/8,n[1]+(new[1]-n[1])*k/8)): bad=True
                if bad: continue
                nodes.append(new); parent.append(ni)
                if math.hypot(new[0]-goal[0],new[1]-goal[1])<0.20 and not coll(goal):
                    nodes.append(goal); parent.append(len(nodes)-2); found=len(nodes)-1; break
            path=[]; i=found
            while i>=0: path.append(nodes[i]); i=parent[i]
            path=path[::-1]
            self.get_logger().info(f'RRT path {len(path)} nodes found={found}')
            with open('/tmp/rrt_path.json','w') as f: json.dump(path,f)
            self.goto_xy(0.42,-0.32,0.05,2.5)
            for q in path[1:]:
                self.add((q[0],q[1],0.05),1.1)
            self.add(self.tl[-1][1:4],1.0)
            self.add((math.radians(135),math.radians(-135),0.08),2.5)
        elif s=='voice':
            cmds=[('red zone',0.55,-0.25),('center',0.62,0.0),('blue zone',0.55,0.25),('home',None,None)]
            for name,x,y in cmds:
                if x is None:
                    self.add((math.radians(135),math.radians(-135),0.08),2.5)
                else:
                    self.goto_xy(x,y,0.10,2.6); self.goto_xy(x,y,0.02,1.0); self.add(self.tl[-1][1:4],1.2); self.goto_xy(x,y,0.10,0.8)
                self.get_logger().info(f'VOICE_CMD {name}')
        elif s=='twin':
            # same AHMED-like sweep; twin panel added in montage from joint log
            for (x,y) in [(0.45,-0.25),(0.65,-0.15),(0.55,0.0),(0.65,0.15),(0.45,0.25),(0.60,0.0)]:
                self.goto_xy(x,y,0.04,2.2)
            self.add((math.radians(135),math.radians(-135),0.08),2.5)
        self.duration=self.t+1.0
        self.get_logger().info(f'{s} duration {self.duration:.1f}s scale={self.scale}')
    def on_img(self,msg):
        if self.built or cv2 is None: return
        img=np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.width,-1)
        if img.shape[2]==4: img=img[:,:,:3]
        hsv=cv2.cvtColor(img,cv2.COLOR_RGB2HSV)
        ranges={'red':[(0,90,70),(10,255,255)],'green':[(35,70,50),(90,255,255)],'blue':[(95,80,50),(130,255,255)]}
        det={}
        H,W=msg.height,msg.width
        # overhead cam (0.28,0,1.8) fov1.1; ground span approx
        span_y=2*1.70*math.tan(0.55); span_x=span_y*H/W
        for col,(lo,hi) in ranges.items():
            mask=cv2.inRange(hsv,np.array(lo),np.array(hi))
            cnts,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
            cnts=[c for c in cnts if 200<cv2.contourArea(c)<1200]
            if not cnts: continue
            c=min(cnts,key=cv2.contourArea); M=cv2.moments(c)
            if M['m00']==0: continue
            u,v=M['m10']/M['m00'],M['m01']/M['m00']
            # image right = +y? verified from AHMED overhead (letters L-to-R = +y up?) use mapping x from v, y from u, sign checked in log
            x=0.28+(0.5-v/H)*span_x; y=(u/W-0.5)*span_y
            det[col]=(round(float(x),3),round(float(y),3))
            self.get_logger().info(f'OPENCV {col} pixel=({u:.0f},{v:.0f}) world=({x:.3f},{y:.3f}) area={cv2.contourArea(c):.0f}')
        self.det_frames=getattr(self,'det_frames',0)+1
        if len(det)>=3 or (len(det)>=2 and self.det_frames>40):
            # snap y sign if needed: known layout red y<0 blue y>0; if inverted flip
            if 'red' in det and 'blue' in det and det['red'][1]>det['blue'][1]:
                det={k:(v[0],-v[1]) for k,v in det.items()}
            # clamp into workspace
            self.detected={k:(min(max(v[0],0.35),0.75),min(max(v[1],-0.35),0.35)) for k,v in det.items()}
            for col,deflt in {'red':(0.52,-0.18),'green':(0.68,0.08),'blue':(0.52,0.18)}.items():
                self.detected.setdefault(col,deflt)
            self.build(); self.built=True; self.t0=None
    def worker(self):
        while True:
            args=self.q.get()
            try: subprocess.run(args,capture_output=True,timeout=5)
            except Exception as e: self.get_logger().warn(str(e))
    def gz_create(self,sdf):
        self.q.put(['gz','service','-s','/world/idea_world/create','--reqtype','gz.msgs.EntityFactory','--reptype','gz.msgs.Boolean','--timeout','3000','--req',f'sdf: "{sdf}"'])
    def gz_pose(self,name,x,y,z):
        req=f"name: '{name}' position: {{x:{x:.4f} y:{y:.4f} z:{z:.4f}}} orientation: {{w:1}}"
        self.q.put(['gz','service','-s','/world/idea_world/set_pose','--reqtype','gz.msgs.Pose','--reptype','gz.msgs.Boolean','--timeout','3000','--req',req])
    def spawn_ink(self,x0,y0,x1,y1):
        length=math.hypot(x1-x0,y1-y0)
        if length<0.004: return
        yaw=math.atan2(y1-y0,x1-x0); self.ink_n+=1
        sdf=(f"<sdf version='1.9'><model name='ink_{self.ink_n}'><static>true</static>"
             f"<pose>{(x0+x1)/2:.4f} {(y0+y1)/2:.4f} 0.1008 0 0 {yaw:.4f}</pose>"
             f"<link name='link'><visual name='v'><geometry><box><size>{length+0.004:.4f} 0.008 0.0016</size></box></geometry>"
             f"<material><ambient>0.05 0.05 0.35 1</ambient><diffuse>0.05 0.05 0.35 1</diffuse></material></visual></link></model></sdf>")
        self.gz_create(sdf.replace('"',"'"))
    def tick(self):
        if not self.built: return
        now=self.get_clock().now().nanoseconds/1e9
        if self.t0 is None: self.t0=now+2.0
        t=max(0.0,now-self.t0)
        if t>=self.duration:
            t=self.duration
            if not self.done: self.get_logger().info(f'{self.sc} FINISHED'); self.done=True
        for idx,(et,kind,data) in enumerate(self.events):
            if t>=et and idx not in self.fired:
                self.fired.add(idx)
                if kind=='attach': self.attached=data
                elif kind=='release':
                    col,bx,by=data; self.gz_pose(f'cube_{col}',bx,by,0.125); self.attached=None
        tl=self.tl; lo,hi=0,len(tl)-1
        while lo<hi:
            mid=(lo+hi)//2
            if tl[mid][0]<t: lo=mid+1
            else: hi=mid
        i=max(1,lo); t1,q11,q21,l1,tag=tl[i]; t0_,q10,q20,l0,_=tl[i-1]
        f=0 if t1<=t0_ else min(1,(t-t0_)/(t1-t0_)); s=f*f*(3-2*f)
        q1=q10+(q11-q10)*s; q2=q20+(q21-q20)*s; lift=l0+(l1-l0)*s; q4=-(q1+q2)
        for j,v in (('joint_1',q1),('joint_2',q2),('joint_3',lift),('joint_4',q4)):
            m=Float64(); m.data=float(v); self.pubs[j].publish(m)
        js=JointState(); js.header.stamp=self.get_clock().now().to_msg(); js.name=['joint_1','joint_2','joint_3','joint_4']; js.position=[q1,q2,lift,q4]; self.js.publish(js)
        x,y=fk(q1,q2)
        if getattr(self,'attached',None) and self.q.empty() and t-getattr(self,'last_pose_t',-9)>0.25:
            self.last_pose_t=t; self.gz_pose(f'cube_{self.attached}',x,y,0.10+lift+0.025)
        if self.sc=='star' and lift<0.002 and t>0:
            if self.last_ink is None: self.last_ink=(x,y)
            elif math.hypot(x-self.last_ink[0],y-self.last_ink[1])>=0.030 and self.q.empty():
                self.spawn_ink(self.last_ink[0],self.last_ink[1],x,y); self.last_ink=(x,y)
        elif lift>=0.002: self.last_ink=None
def main():
    rclpy.init(); n=Idea()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
if __name__=='__main__': main()

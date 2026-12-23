#!/usr/bin/env python3
"""Drive Ahmed's SCARA along trajectory.csv (AHMED), pen lift between strokes.
Publishes gz JointPositionController commands (bridged) + /joint_states.
Ink: spawns thin static box segments in Gazebo via gz service while pen is down.
"""
import csv, math, os, subprocess, threading, queue
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from sensor_msgs.msg import JointState
from ament_index_python.packages import get_package_share_directory

class Writer(Node):
    def __init__(self):
        super().__init__('ahmed_writer')
        self.declare_parameter('speed_scale', 1.0)
        self.declare_parameter('start_delay', 3.0)
        self.declare_parameter('ink', True)
        self.declare_parameter('loop', False)
        # Park pose after the D: fold the arm away from the paper so the
        # final frame reveals the complete AHMED (v1 ended covering E/D).
        # q1=+135, q2=-135 -> elbow (-255,+255) mm, tool (+235,+255) mm;
        # maroon link spans x -355..+310 mm, paper starts at x=+370 mm,
        # so neither link overlaps the paper. Both within +/-145 limits.
        self.declare_parameter('park_q1_deg', 135.0)
        self.declare_parameter('park_q2_deg', -135.0)
        self.declare_parameter('park_move_time', 4.0)   # sim s (scaled)
        self.declare_parameter('park_hold_time', 2.5)   # sim s (unscaled)
        scale = self.get_parameter('speed_scale').value
        self.ink_on = self.get_parameter('ink').value
        self.loop = self.get_parameter('loop').value
        share = get_package_share_directory('scara_writes_ahmed')
        rows = list(csv.DictReader(open(os.path.join(share, 'data', 'trajectory.csv'))))
        pts = [(float(r['x_mm'])/1000, float(r['y_mm'])/1000, int(r['pen_down']),
                math.radians(float(r['q1_deg'])), math.radians(float(r['q2_deg']))) for r in rows]
        # timeline: (t, x, y, lift_m, q1, q2)
        self.tl = []; t = 0.0
        for i, (x, y, pen, q1, q2) in enumerate(pts):
            lift = 0.0 if pen else 0.05
            if i:
                px, py, ppen = pts[i-1][0], pts[i-1][1], pts[i-1][2]
                dist = math.hypot(x-px, y-py)
                if pen != ppen and dist < 1e-6:
                    t += 0.7/scale          # lift / lower
                elif pen and ppen:
                    t += max(dist/0.030, 0.02)/scale   # writing 30 mm/s
                else:
                    t += max(dist/0.120, 0.02)/scale   # travel 120 mm/s
            self.tl.append((t, x, y, lift, q1, q2))
        # --- park / reveal segment -------------------------------------
        # Pen is already up (last trajectory point). Smoothstep in joint
        # space to the park pose, raising the pen a little more, then hold
        # so the overhead camera sees the full AHMED unobstructed.
        pq1 = math.radians(self.get_parameter('park_q1_deg').value)
        pq2 = math.radians(self.get_parameter('park_q2_deg').value)
        if abs(math.degrees(pq1)) > 145.0 or abs(math.degrees(pq2)) > 145.0:
            raise ValueError('park pose outside +/-145 deg joint limits')
        move_t = self.get_parameter('park_move_time').value / scale
        hold_t = self.get_parameter('park_hold_time').value
        _, _, _, lift0, q10, q20 = self.tl[-1]
        steps = max(10, int(move_t / 0.1))
        for k in range(1, steps + 1):
            f = k / steps
            s = f * f * (3 - 2 * f)          # smoothstep ease in/out
            q1 = q10 + (pq1 - q10) * s
            q2 = q20 + (pq2 - q20) * s
            lift = lift0 + (0.08 - lift0) * s
            x = 0.360 * math.cos(q1) + 0.490 * math.cos(q1 + q2)
            y = 0.360 * math.sin(q1) + 0.490 * math.sin(q1 + q2)
            self.tl.append((t + move_t * f, x, y, lift, q1, q2))
        t = t + move_t
        px = 0.360 * math.cos(pq1) + 0.490 * math.cos(pq1 + pq2)
        py = 0.360 * math.sin(pq1) + 0.490 * math.sin(pq1 + pq2)
        self.tl.append((t + hold_t, px, py, 0.08, pq1, pq2))  # hold / reveal
        t = t + hold_t
        self.get_logger().info(
            f'park pose q1={math.degrees(pq1):.0f} q2={math.degrees(pq2):.0f} deg, '
            f'tool=({px*1000:.0f},{py*1000:.0f}) mm, move {move_t:.1f}s + hold {hold_t:.1f}s')
        self.duration = t
        self.get_logger().info(f'trajectory {len(pts)} pts, duration {t:.1f}s scale={scale}')
        self.pubs = {j: self.create_publisher(Float64, f'/scara_cmd/{j}', 10)
                     for j in ('joint_1','joint_2','joint_3','joint_4')}
        self.js = self.create_publisher(JointState, '/joint_states', 10)
        self.ink_q = queue.Queue(); self.ink_n = 0; self.last_ink = None
        if self.ink_on:
            threading.Thread(target=self._ink_worker, daemon=True).start()
        self.t0 = None; self.delay = self.get_parameter('start_delay').value
        self.done_logged = False
        self.create_timer(0.02, self.tick)

    def _ink_worker(self):
        while True:
            name, sdf = self.ink_q.get()
            try:
                subprocess.run(['gz','service','-s','/world/ahmed_world/create',
                    '--reqtype','gz.msgs.EntityFactory','--reptype','gz.msgs.Boolean',
                    '--timeout','3000','--req', f'sdf: "{sdf}"'],
                    capture_output=True, timeout=5)
            except Exception as e:
                self.get_logger().warn(f'ink spawn failed: {e}')

    def spawn_ink(self, x0, y0, x1, y1):
        length = math.hypot(x1-x0, y1-y0)
        if length < 0.003: return
        yaw = math.atan2(y1-y0, x1-x0)
        self.ink_n += 1
        sdf = (f"<sdf version='1.9'><model name='ink_{self.ink_n}'><static>true</static>"
               f"<pose>{(x0+x1)/2:.4f} {(y0+y1)/2:.4f} 0.1008 0 0 {yaw:.4f}</pose>"
               f"<link name='link'><visual name='v'><geometry><box><size>{length+0.004:.4f} 0.007 0.0016</size></box></geometry>"
               f"<material><ambient>0.05 0.05 0.35 1</ambient><diffuse>0.05 0.05 0.35 1</diffuse></material></visual></link></model></sdf>")
        self.ink_q.put((f'ink_{self.ink_n}', sdf.replace('"', "'")))

    def tick(self):
        now = self.get_clock().now().nanoseconds/1e9
        if self.t0 is None:
            self.t0 = now + self.delay
        t = now - self.t0
        if t < 0:
            t = 0.0
        if t >= self.duration:
            if self.loop:
                self.t0 = now; t = 0.0; self.last_ink = None
            else:
                t = self.duration
                if not self.done_logged:
                    self.get_logger().info('AHMED writing finished, arm parked - full name revealed'); self.done_logged = True
        # find segment
        tl = self.tl
        lo, hi = 0, len(tl)-1
        while lo < hi:
            mid = (lo+hi)//2
            if tl[mid][0] < t: lo = mid+1
            else: hi = mid
        i = max(1, lo)
        t1, x1, y1, l1, q11, q21 = tl[i]; t0_, x0, y0, l0, q10, q20 = tl[i-1]
        f = 0.0 if t1 <= t0_ else min(1.0, (t-t0_)/(t1-t0_))
        # smoothstep for lift, linear for writing
        x = x0+(x1-x0)*f; y = y0+(y1-y0)*f
        lift = l0+(l1-l0)*(f*f*(3-2*f))
        q1 = q10+(q11-q10)*f; q2 = q20+(q21-q20)*f
        q4 = -(q1+q2)
        for j, v in (('joint_1',q1),('joint_2',q2),('joint_3',lift),('joint_4',q4)):
            m = Float64(); m.data = float(v); self.pubs[j].publish(m)
        js = JointState(); js.header.stamp = self.get_clock().now().to_msg()
        js.name = ['joint_1','joint_2','joint_3','joint_4']
        js.position = [q1, q2, lift, q4]; self.js.publish(js)
        if self.ink_on and lift < 0.002 and t > 0:
            if self.last_ink is None:
                self.last_ink = (x, y)
            elif math.hypot(x-self.last_ink[0], y-self.last_ink[1]) >= 0.010:
                self.spawn_ink(self.last_ink[0], self.last_ink[1], x, y)
                self.last_ink = (x, y)
        elif lift >= 0.002:
            self.last_ink = None

def main():
    rclpy.init(); node = Writer()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass

if __name__ == '__main__':
    main()

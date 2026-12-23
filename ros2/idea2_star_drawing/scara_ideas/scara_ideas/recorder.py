#!/usr/bin/env python3
import os, rclpy, numpy as np, cv2
from rclpy.node import Node
from sensor_msgs.msg import Image
class Rec(Node):
    def __init__(self):
        super().__init__('recorder')
        self.declare_parameter('out','/tmp/frames'); self.out=self.get_parameter('out').value
        os.makedirs(self.out,exist_ok=True); self.n={}
        for name in ('overhead','front','close'):
            self.n[name]=0
            self.create_subscription(Image,f'/cam_{name}/image',lambda m,n=name:self.cb(m,n),10)
    def cb(self,msg,name):
        img=np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.width,-1)
        if img.shape[2]==4: img=img[:,:,:3]
        t=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        cv2.imwrite(os.path.join(self.out,f'{name}_{t:09.3f}.jpg'),cv2.cvtColor(img,cv2.COLOR_RGB2BGR),[cv2.IMWRITE_JPEG_QUALITY,85])
        self.n[name]+=1
        if self.n[name]%50==0: self.get_logger().info(f'{name} {self.n[name]}')
def main():
    rclpy.init(); rclpy.spin(Rec())
if __name__=='__main__': main()

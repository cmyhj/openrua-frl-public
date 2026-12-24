"""Supervised ROS capture helpers for the nero_practice interactive console."""
import numpy as np
import time
from pathlib import Path
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
import cv2
import rclpy
import nero_stereo as stereo


def transform(buf, parent, child):
    t=buf.lookup_transform(parent,child,rclpy.time.Time()).transform
    m=np.eye(4)
    m[:3,:3]=Rotation.from_quat([getattr(t.rotation,k) for k in 'xyzw']).as_matrix()
    m[:3,3]=[getattr(t.translation,k) for k in 'xyz']
    return m


def grip(fk,q):
    t,r=fk(q)
    m=np.eye(4)
    m[:3,:3]=r
    m[:3,3]=(t-125*r[:,2])/1000
    return m


class Capture:
    def __init__(self,buf,info,fk,read,views):
        self.read,self.fk,self.views=read,fk,views
        self.hand=transform(buf,'gripper_base','wrist_camera_optical_frame')
        self.old=transform(buf,'base_link','base_color_optical_frame')
        self.params=[(np.array(info[k].k).reshape(3,3),np.array(info[k].d)) for k in ('base/color','wrist')]
        if np.max(abs(grip(fk,read()[0])-transform(buf,'base_link','gripper_base')))>0.002:
            raise RuntimeError('check TF and FK')
        self.base=stereo.pose(views.capture(True)[0],*self.params[0])
        self.board=self.old@self.base['T']
        self.root=Path('observations')/time.strftime('%Y%m%dT%H%M%SZ-stereo',time.gmtime())
        self.root.mkdir()

    def aim(self,seed,angle,x,y,d=.44):
        def err(q):
            m=np.linalg.inv(grip(self.fk,q)@self.hand)@self.board
            u,v,z=m[:3,3]
            return np.r_[300*u/z,300*v/z+65,300*(z-d),150*(m[1,0]-angle),
                         160*(m[2,0]-x),160*(m[2,1]-y),7*(q-seed)]
        q=least_squares(err,seed,bounds=np.deg2rad([[10,-48,-70,50,-55,-30,10],[100,43,55,114,60,44,84]])).x
        m=np.linalg.inv(grip(self.fk,q)@self.hand)@self.board
        uv=cv2.projectPoints(stereo.cal.make_object_points(11,8,.03),cv2.Rodrigues(m[:3,:3])[0],m[:3,3],*self.params[1])[0].reshape(-1,2)
        print(np.round(np.rad2deg(q)),self.fk(q)[0].round(),uv.min(0).round(),uv.max(0).round(),m[2,:2].round(2))
        return q

    def collect(self,key,count=3):
        q0,w=self.read()
        for i in range(count):
            im=self.views.capture(True)
            ts=time.time()
            q,width=self.read()
            if max(abs(q-q0))>.0015 or abs(w-width)>.001:
                raise RuntimeError("moved during capture")
            a,b=[stereo.pose(img,*p) for img,p in zip(im,self.params)]
            if np.max(abs(a['corners']-self.base['corners']))>2:
                raise RuntimeError('fixed view changed')
            dest=self.root/f'{key:02}-{i}.npz'
            if dest.exists():
                raise FileExistsError(dest)
            np.savez_compressed(dest,base=im[0],wrist=im[1],depth=im[2],stamp=ts,q=q,
                grip=grip(self.fk,q),hand=self.hand,old=self.old,kb=self.params[0][0],
                db=self.params[0][1],kw=self.params[1][0],dw=self.params[1][1])
        print(key,round(a['rms'],3),round(b['rms'],3))
        return im

#!/usr/bin/env python3
"""Local nurse station for a running ROS 2 simulation."""
import math
import tkinter as tk
from tkinter import ttk

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from PIL import Image as PillowImage, ImageTk
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


class Console(Node):
    def __init__(self, root):
        super().__init__('hospital_nurse_console')
        self.root = root
        self.msg_map = self.pose = self.path = self.frame = None
        self.map_image = self.camera_image = None
        self.ticket = ''
        self.telemetry = {key: tk.StringVar(value='等待 ROS 数据')
                          for key in ('task','suspended','speed','traffic','cargo','cargo_visual','door','decision','memory')}
        self.memory_labels = {}
        self.decision_labels = {}
        self.map_labels = {'物资区': (-3.6, 2.45), '护士站': (3.6,2.45),
                           '病房 A': (-3.6,-2.45), '病房 B': (3.6,-2.45), '北侧门': (0.,2.75)}
        self.build()
        sticky = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.outputs = {name: self.create_publisher(String, name, 10) for name in (
            '/mission/task','/mission/control','/mission/confirm','/scenario/control','/scenario/door_mode','/scenario/obstacle')}
        self.create_subscription(OccupancyGrid, '/map', self.set_map, sticky)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.set_pose, 10)
        self.create_subscription(Path, '/plan', self.set_path, 10)
        self.create_subscription(Image, '/vision/image', self.set_frame, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.set_speed, qos_profile_sensor_data)
        self.create_subscription(String, '/mission/status', self.status, 10)
        for topic, key in (
            ('/vision/traffic','traffic'),('/mission/cargo','cargo'),
            ('/facility/cargo/status','cargo_visual'),('/facility/door/status','door'),
            ('/traffic/memory','memory')):
            self.create_subscription(String, topic, lambda m, k=key: self.update_field(k, m.data), sticky)
        self.create_subscription(String, '/traffic/decision',
                                 lambda msg: self.update_field('decision', msg.data),
                                 QoSProfile(depth=6, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/patrol/anomaly', self.incident, sticky)
        self.root.after(40, self.tick)

    def build(self):
        self.root.title('医院机器人 V3 · 护士站')
        self.root.geometry('1160x785')
        self.root.configure(bg='#eef2f5')
        style = ttk.Style()
        style.theme_use('clam')
        style.configure('TFrame', background='#eef2f5')
        style.configure('TLabelframe', background='#eef2f5', bordercolor='#cbd6df')
        style.configure('TLabelframe.Label', background='#eef2f5', foreground='#143651')
        style.configure('TLabel', background='#eef2f5', foreground='#193649')
        style.configure('TButton', padding=(7,6))
        header = tk.Label(self.root, text='医院机器人  /  护士站', anchor='w', bg='#12334b', fg='white',
                          padx=20, pady=13, font=('Sans',21,'bold'))
        header.pack(fill='x')
        body = ttk.Frame(self.root, padding=12)
        body.pack(fill='both', expand=True)
        body.columnconfigure(0, weight=3)
        body.columnconfigure(1, weight=2)
        body.rowconfigure(1, weight=1)
        map_box = ttk.LabelFrame(body, text='占据地图与导航路径', padding=7)
        map_box.grid(row=0,column=0,sticky='nsew',padx=(0,12),pady=(0,8))
        self.map_canvas = tk.Canvas(map_box,width=570,height=270,bg='#dde5eb',highlightthickness=0)
        self.map_canvas.pack(fill='both',expand=True)
        feed = ttk.LabelFrame(body, text='实时检测相机', padding=7)
        feed.grid(row=0,column=1,sticky='nsew',pady=(0,8))
        self.camera = ttk.Label(feed,text='等待 /vision/image',anchor='center')
        self.camera.pack(fill='both',expand=True)
        tasks = ttk.LabelFrame(body,text='任务操作',padding=8)
        tasks.grid(row=1,column=0,sticky='nsew',padx=(0,12))
        self.ward = tk.StringVar(value='ward_a')
        ttk.Combobox(tasks,textvariable=self.ward,values=('ward_a','ward_b'),
                     state='readonly',width=11).grid(row=0,column=0,padx=3)
        for i,(label,topic,message) in enumerate((
            ('普通配送','/mission/task',lambda: 'deliver '+self.ward.get()),
            ('紧急配送','/mission/task',lambda: 'urgent '+self.ward.get()),
            ('巡检','/mission/task',lambda: 'patrol'),
            ('取消','/mission/control',lambda: 'cancel'),
            ('确认交付','/mission/confirm',lambda: self.ticket)),1):
            button = ttk.Button(tasks,text=label,command=lambda t=topic,m=message:self.send(t,m()))
            button.grid(row=0,column=i,padx=3)
            if topic == '/mission/confirm':
                self.confirm_button = button
                button.state(['disabled'])
        telemetry = ttk.Frame(tasks)
        telemetry.grid(row=1,column=0,columnspan=6,sticky='nw',pady=8)
        for i,(title,key) in enumerate((
                ('任务','task'),('挂起','suspended'),('速度','speed'),('通行','traffic'),
                ('物资','cargo'),('药箱外观','cargo_visual'),('自动门','door'),('路线','decision'),('拥堵记忆','memory'))):
            ttk.Label(telemetry,text=title,width=11).grid(row=i,column=0,sticky='w')
            ttk.Label(telemetry,textvariable=self.telemetry[key],wraplength=480).grid(row=i,column=1,sticky='w')
        right = ttk.Frame(body)
        right.grid(row=1,column=1,sticky='nsew')
        right.rowconfigure(1,weight=1)
        right.columnconfigure(0,weight=1)
        scene = ttk.LabelFrame(right,text='仿真场景控制 · 外部输入',padding=6)
        scene.grid(row=0,column=0,sticky='ew')
        for i,(label,topic,value) in enumerate((
            ('横穿','/scenario/control','start crossing'),('占道','/scenario/control','start blocking'),
            ('迎面','/scenario/control','start head_on'),('放行','/scenario/control','release'),('重置','/scenario/control','reset'),
            ('门正常','/scenario/door_mode','normal'),('门延迟','/scenario/door_mode','delayed'),
            ('门故障','/scenario/door_mode','failed'),
            ('轮椅占道','/scenario/obstacle','block'),('轮椅移开','/scenario/obstacle','park'))):
            ttk.Button(scene,text=label,command=lambda t=topic,v=value:self.send(t,v)).grid(
                row=i//4,column=i%4,padx=2,pady=1,sticky='ew')
        events = ttk.LabelFrame(right,text='异常与复检记录',padding=6)
        events.grid(row=1,column=0,sticky='nsew',pady=(7,0))
        self.events = tk.Listbox(events,height=5,bg='#fbfdff',fg='#183849',highlightthickness=0,
                                 font=('Sans',10))
        self.events.pack(fill='both',expand=True)

    def send(self, topic, text):
        if text:
            self.outputs[topic].publish(String(data=text))

    def status(self, msg):
        state = msg.data.split()[0]
        self.telemetry['task'].set(msg.data)
        if state in ('SUCCEEDED','ABORTED','BLOCKED','CANCELED','FAILED_HANDOFF_TIMEOUT'):
            self.path = None
        if state == 'TASK_SUSPENDED':
            self.telemetry['suspended'].set(msg.data.split(' ',1)[1])
        elif state in ('TASK_RESTORED','CANCELED_SUSPENDED'):
            self.telemetry['suspended'].set('—')
        if state == 'AWAITING_CONFIRMATION':
            self.ticket = msg.data.split('ticket=',1)[1]
        elif state in ('DELIVERED','HANDOFF_TIMEOUT','CANCELED','ABORTED','TASK_SUSPENDED'):
            self.ticket = ''
        self.confirm_button.state(['!disabled' if self.ticket else 'disabled'])

    def incident(self, msg):
        self.events.insert(0,msg.data)
        if self.events.size() > 80:
            self.events.delete(80,tk.END)

    def update_field(self, key, value):
        if key == 'decision':
            label, _, rest = value.partition(' ')
            self.decision_labels[label] = rest
            if label == 'SELECTED':
                options = ' | '.join(k + ' ' + self.decision_labels[k]
                                     for k in ('main', 'north') if k in self.decision_labels)
                value = value + ('\n' + options if options else '')
        self.telemetry[key].set(value)
        if key == 'memory':
            lane = value.split()[0]
            self.memory_labels[lane] = ' BLOCKED ' in ' '+value+' '

    def set_speed(self, msg):
        self.telemetry['speed'].set(f'{msg.twist.twist.linear.x:.3f} m/s')

    def set_pose(self,msg):
        self.pose = msg.pose.pose

    def set_path(self,msg):
        self.path = msg.poses

    def set_frame(self,msg):
        self.frame = msg

    def set_map(self,msg):
        self.msg_map = msg
        pixels = np.asarray(msg.data,dtype=np.int16).reshape(msg.info.height,msg.info.width)
        gray = np.where(pixels<0,170,250-np.clip(pixels,0,100)*2).astype(np.uint8)
        self.raw_map = PillowImage.fromarray(np.flipud(gray).copy())
        self.map_image = None

    def render_map(self):
        if self.msg_map is None:
            return
        c = self.map_canvas
        info = self.msg_map.info
        width,height = c.winfo_width(),c.winfo_height()
        scale = min(width/info.width,height/info.height)
        dims = max(1,int(info.width*scale)),max(1,int(info.height*scale))
        if self.map_image is None or dims != self.map_dims:
            self.map_dims = dims
            self.map_image = ImageTk.PhotoImage(self.raw_map.resize(dims,PillowImage.NEAREST))
        left,top = (width-dims[0])/2,(height-dims[1])/2
        origin = info.origin.position
        def xy(x,y):
            return left+(x-origin.x)*scale/info.resolution,top+dims[1]-(y-origin.y)*scale/info.resolution
        c.delete('all')
        c.create_image(left,top,image=self.map_image,anchor='nw')
        if self.path and len(self.path)>1:
            c.create_line([coordinate for pos in self.path for coordinate in
                           xy(pos.pose.position.x,pos.pose.position.y)],fill='#176ca8',width=2)
        for name,(x,y) in self.map_labels.items():
            u,v = xy(x,y)
            c.create_text(u,v-12,text=name,fill='#113144',font=('Sans',10,'bold'))
        if self.path:
            target = self.path[-1].pose.position
            u,v=xy(target.x,target.y)
            c.create_rectangle(u-5,v-5,u+5,v+5,outline='#347b3e',width=3)
        for lane,y in (('main',.0),('north',2.75)):
            if self.memory_labels.get(lane):
                a,b = xy(-2.1,y+.18)
                d,e = xy(2.1,y-.18)
                c.create_rectangle(a,b,d,e,outline='#be5321',dash=(5,3),width=2)
        if self.pose:
            q = self.pose.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            u,v = xy(self.pose.position.x,self.pose.position.y)
            c.create_oval(u-5,v-5,u+5,v+5,fill='#194f78',outline='')
            c.create_line(u,v,u+18*math.cos(yaw),v-18*math.sin(yaw),fill='#194f78',width=3)

    def tick(self):
        if not rclpy.ok():
            self.root.quit()
            return
        for _ in range(18):
            rclpy.spin_once(self,timeout_sec=0.)
        self.render_map()
        if self.frame:
            m,self.frame = self.frame,None
            raw = np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:3*m.width]
            frame = PillowImage.fromarray(raw.reshape(m.height,m.width,3)[:,:,::-1].copy())
            frame.thumbnail((420,270))
            self.camera_image = ImageTk.PhotoImage(frame)
            self.camera.configure(image=self.camera_image,text='')
        self.root.after(80,self.tick)


def main():
    rclpy.init()
    root=tk.Tk()
    node=Console(root)
    try:
        root.mainloop()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

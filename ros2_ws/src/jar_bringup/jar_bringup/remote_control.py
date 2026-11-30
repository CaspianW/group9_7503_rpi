"""Hold-to-move desktop controls through the normal motion supervisor."""
import tkinter as tk
from datetime import datetime
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger


class RemoteControl(Node):
    def __init__(self):
        super().__init__('remote_control')
        self.linear=self.declare_parameter('linear_speed',.5).value
        self.angular=self.declare_parameter('angular_speed',.8).value
        self.up=self.declare_parameter('up_angle',90).value
        self.down=self.declare_parameter('down_angle',0).value
        self.swap_lift_keys=self.declare_parameter('swap_lift_keys',False).value
        self.mission_entry=self.declare_parameter('mission_entry','').value
        self.mission_process=None
        self.mission_log=None
        self.start_client=self.create_client(Trigger,'/mission/start')
        self.start_future=None
        self.start_deadline=0.
        if not (0<self.linear<=.5 and 0<self.angular<=.9
                and 0<=self.down<=250 and 0<=self.up<=250 and self.down!=self.up):
            raise ValueError('Invalid speed or lift endpoints')
        self.velocity=self.create_publisher(Twist,'/cmd_vel_teleop',1)
        self.owner=self.create_publisher(Bool,'/teleop_active',1)
        self.lift=self.create_publisher(Int32,'/lifter_command',1)
        self.keys=set()
        self.active=False
        self.window=tk.Tk()
        self.window.title('JackandRos Remote')
        self.window.geometry('520x500')
        self.status=tk.StringVar(value='Hold a button or W/S 路 A/D 路 Q/E')
        tk.Label(self.window,textvariable=self.status,wraplength=450).pack(pady=12)
        self.qr_status=tk.StringVar(value='QR: waiting for scanner')
        tk.Label(self.window,textvariable=self.qr_status,fg='blue').pack()
        self.start_status=tk.StringVar(value='')
        tk.Label(self.window,textvariable=self.start_status,fg='green').pack()
        self.mission_status=tk.StringVar(value='自动搬运：未启动')
        tk.Label(self.window,textvariable=self.mission_status,wraplength=490).pack()
        self.mission_button=tk.Button(self.window,text='开始自动搬运  O',command=self.start_mission,
            state='normal' if self.mission_entry else 'disabled')
        self.mission_button.pack(pady=4)
        self.create_subscription(String,'/mission_state',lambda msg:self.mission_status.set(msg.data),10)
        self.create_subscription(String,'/qr_code',self.qr_callback,10)
        panel=tk.Frame(self.window)
        panel.pack()
        for text,key,row,col in (
                ('Forward W','w',0,1),('Left A','a',1,0),('Stop Space',' ',1,1),
                ('Right D','d',1,2),('Reverse S','s',2,1),
                ('Turn left Q','q',3,0),('Turn right E','e',3,2)):
            button=tk.Button(panel,text=text,width=14,height=2)
            button.grid(row=row,column=col,padx=3,pady=3)
            button.bind('<ButtonPress-1>',lambda event,k=key:self.press(k))
            button.bind('<ButtonRelease-1>',lambda event:self.keys.clear())
        controls=tk.Frame(self.window)
        controls.pack(pady=10)
        self.raise_key,self.lower_key=('f','r') if self.swap_lift_keys else ('r','f')
        tk.Button(controls,text=f'Raise {self.raise_key.upper()}',command=lambda:self.move_lift(self.up)).pack(side='left',padx=6)
        tk.Button(controls,text=f'Lower {self.lower_key.upper()}',command=lambda:self.move_lift(self.down)).pack(side='left',padx=6)
        tk.Button(controls,text='Release manual',command=self.release).pack(side='left',padx=6)
        self.window.bind('<KeyPress>',lambda event:self.press(event.keysym.lower()))
        self.window.bind('<KeyRelease>',lambda event:self.keys.discard(event.keysym.lower()))
        self.window.bind('<FocusOut>',lambda event:self.keys.clear())
        self.window.protocol('WM_DELETE_WINDOW',self.close)
        self.create_subscription(String,'/motion_status',lambda msg:self.status.set(msg.data),10)
        self.window.after(50,self.tick)

    def qr_callback(self,msg):
        if msg.data=='START':
            self.start_status.set('START SCANED')
        self.qr_status.set('Last QR SUCCESS: '+msg.data)

    def press(self,key):
        if key in ('space',' '):
            self.keys.clear()
            self.active=True
            self.owner.publish(Bool(data=True))
            self.velocity.publish(Twist())
            self.cancel_mission()
        elif key=='o':
            if key not in self.keys:
                self.start_mission()
            self.keys.add(key)
        elif key in ('r','f'):
            if key not in self.keys:
                self.move_lift(self.up if key==self.raise_key else self.down)
            self.keys.add(key)
        elif key in 'wasdqe':
            self.active=True
            self.keys.add(key)

    def start_mission(self):
        if self.start_future is not None:
            return
        if self.mission_process is not None and self.mission_process.poll() is None:
            return
        if self.start_client.service_is_ready():
            self.release()
            self.start_future=self.start_client.call_async(Trigger.Request())
            self.start_deadline=time.monotonic()+10.
            self.mission_button.configure(state='disabled')
            self.mission_status.set('正在开始已预热的搬运会话')
            return
        entry=Path(self.mission_entry).expanduser()
        if not self.mission_entry or not entry.is_file():
            self.mission_status.set('未部署搬运入口：先运行 scripts/deploy_pi.sh')
            return
        self.release()
        folder=entry.parent/'run'
        folder.mkdir(parents=True,exist_ok=True)
        log_path=folder/('mission_remote_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.log')
        self.mission_log=log_path.open('w',encoding='utf-8')
        try:
            self.mission_process=subprocess.Popen(['bash',str(entry)],stdout=self.mission_log,
                stderr=subprocess.STDOUT,start_new_session=True)
        except OSError as exc:
            self.mission_log.close();self.mission_log=None
            self.mission_status.set('启动失败：'+str(exc))
            return
        self.mission_button.configure(state='disabled')
        self.mission_status.set('正在检查并启动；日志：'+str(log_path))

    def cancel_mission(self):
        if self.start_future is not None:
            self.start_future.cancel();self.start_future=None
            self.mission_button.configure(state='normal')
        if self.mission_process is not None and self.mission_process.poll() is None:
            self.mission_process.send_signal(signal.SIGINT)

    def move_lift(self,angle):
        self.keys.clear()
        self.active=True
        self.owner.publish(Bool(data=True))
        self.velocity.publish(Twist())
        self.lift.publish(Int32(data=angle))

    def release(self):
        self.keys.clear()
        self.active=False
        self.velocity.publish(Twist())
        self.owner.publish(Bool(data=False))

    def tick(self):
        if not rclpy.ok():
            self.window.destroy()
            return
        rclpy.spin_once(self,timeout_sec=0)
        if self.start_future is not None and (self.start_future.done() or time.monotonic()>=self.start_deadline):
            try:
                if not self.start_future.done():
                    self.start_future.cancel()
                    raise RuntimeError('开始指令超时；请检查预热终端')
                response=self.start_future.result()
                self.mission_status.set(('已开始：' if response.success else '未开始：')+response.message)
            except Exception as exc:
                self.mission_status.set('未开始：'+str(exc))
            self.start_future=None
            self.mission_button.configure(state='normal')
        if self.mission_process is not None and self.mission_process.poll() is not None:
            code=self.mission_process.returncode
            self.mission_status.set('搬运完成' if code==0 else '搬运未完成/已取消；检查 run/mission_remote 日志')
            self.mission_process=None
            self.mission_log.close();self.mission_log=None
            self.mission_button.configure(state='normal')
        self.owner.publish(Bool(data=self.active))
        command=Twist()
        command.linear.x=self.linear*(int('w' in self.keys)-int('s' in self.keys))
        command.linear.y=self.linear*(int('a' in self.keys)-int('d' in self.keys))
        command.angular.z=self.angular*(int('q' in self.keys)-int('e' in self.keys))
        self.velocity.publish(command)
        self.window.after(50,self.tick)

    def close(self):
        self.keys.clear()
        self.active=True
        self.owner.publish(Bool(data=True))
        self.velocity.publish(Twist())
        self.cancel_mission()
        # Keep manual ownership latched. Its heartbeat timeout stops movement.
        self.window.destroy()


def main():
    rclpy.init()
    node=RemoteControl()
    try:
        node.window.mainloop()
    finally:
        node.cancel_mission()
        if rclpy.ok():
            node.owner.publish(Bool(data=True))
            node.velocity.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()

"""ROS publishes through the original driver. The CAN socket only receives."""
import math
import socket
import struct
import time

class Transport:
    def __init__(self,rig,publish_commands=True):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
        from rcl_interfaces.srv import GetParameters
        from ankle_interfaces.msg import AnkleSensorState, MotorCommand, MotorState
        self.ros=rclpy
        rclpy.init(args=[])
        self.node=rclpy.create_node('sol_bench_control')
        self.rig=rig
        self.msg_type=MotorCommand
        self.topic=f'/ankle/motor_{rig.channel}/cmd'
        self.pub=self.node.create_publisher(MotorCommand,self.topic,1) if publish_commands else None
        self.expected_publishers=int(publish_commands)
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node.create_subscription(AnkleSensorState,'/ankle/sensor_state',self.sensor_cb,qos)
        self.node.create_subscription(MotorState,f'/ankle/motor_{rig.channel}/state',self.state_cb,qos)
        self.raw=self.force=self.angle=self.velocity=self.torque=self.temp=math.nan
        self.sequence=self.stamp=self.force_count=None
        self.error=self.pattern=0
        self.enabled=False
        self.ft=self.ct=self.st=-1e10
        self.config_ok=False
        self.config_error='等候驱动节点参数'
        self.link_ok=False
        self.query=None
        self.param_time=-1e10
        self.request_type=GetParameters.Request
        self.last_check=-1e10
        self.names=['can_interface','master_id',f'motor_{rig.channel}_id',
                    f'motor_{rig.channel}_actuator_type','max_velocity','command_timeout_ms']
        self.service=self.node.create_client(GetParameters,'/robstride_driver_node/get_parameters')
        self.can=socket.socket(socket.PF_CAN,socket.SOCK_RAW,socket.CAN_RAW)
        self.can.setsockopt(socket.SOL_CAN_RAW,socket.CAN_RAW_FILTER,
            struct.pack('=II',0x82000000|(rig.motor_id<<8)|rig.master_id,0xDF00FFFF))
        self.can.bind((rig.can_interface,))
        self.can.setblocking(False)
        self.executor = SingleThreadedExecutor(context=self.node.context)
        self.executor.add_node(self.node)

    def sensor_cb(self,m):
        count=getattr(m,'force'+self.rig.sensor[-1]+'_parse_count')
        self.raw=float(getattr(m,self.rig.sensor))
        self.force=self.convert_force(self.raw)
        if self.force_count is not None and count!=self.force_count:
            self.ft=time.monotonic()
        self.force_count=count
        self.sequence,self.stamp=m.sequence,m.timestamp_us

    def state_cb(self,m):
        self.enabled=m.enabled
        self.st=time.monotonic()

    def convert_force(self, raw):
        return (raw-self.rig.zero_raw)*self.rig.newton_per_raw

    def poll(self):
        for _ in range(5):
            self.executor.spin_once(timeout_sec=0.)
        now=time.monotonic()
        if now-self.last_check>.25:
            self.last_check=now
            self.link_ok=(self.node.count_publishers(self.topic)==self.expected_publishers and
                          self.node.count_subscribers(self.topic)==1)
            service_ready = self.service.service_is_ready()
            if self.query is None and service_ready:
                request=self.request_type()
                request.names=self.names
                self.query=self.service.call_async(request)
            elif not service_ready:
                self.config_ok=False
        if self.query is not None and self.query.done():
            val=self.query.result().values
            self.query=None
            self.param_time=now
            r=self.rig
            self.config_ok=(len(val)==len(self.names) and val[0].string_value==r.can_interface and
                 val[1].integer_value==r.master_id and val[2].integer_value==r.motor_id and
                 val[3].integer_value==2 and val[4].double_value>=r.max_velocity_rad_s and
                 20<=val[5].double_value<=100)
            self.config_error='驱动参数与配置不符（通道、型号、限速或超时）'
            if len(self.names) >= 7 and (len(val) < 7 or not val[6].bool_value):
                self.config_ok = False
                self.config_error = '电机驱动未确认配置成功，请查看驱动终端并核对版本'
            if len(self.names) >= 9 and (len(val) < 9 or val[7].double_value != 200.
                                         or val[8].integer_value != r.channel):
                self.config_ok = False
                self.config_error = '请通过新版脚本启动选定通道的 200 Hz 驱动'
            if 'max_current' in self.names and (len(val)!=len(self.names) or
                    val[self.names.index('max_current')].double_value != self.expected_current_limit):
                self.config_ok=False
                self.config_error='驱动电流限值与配置不匹配'
        for _ in range(128):
            try: data=self.can.recv(16)
            except BlockingIOError: break
            if len(data)!=16: continue
            ident,length,payload=struct.unpack('=IB3x8s',data)
            if length!=8: continue
            pos,vel,tq,temp=struct.unpack('>4H',payload)
            self.angle=(pos/32767.-1)*4*math.pi
            self.velocity=(vel/32767.-1)*44
            self.torque=(tq/32767.-1)*17
            self.temp=temp*.1
            self.error=(ident>>16)&63
            self.pattern=(ident>>22)&3
            self.ct=now
        else:
            # Backlog prevents proof of fresh physical feedback.
            self.ct=-1e10

    def health(self,now):
        r=self.rig
        if not self.config_ok: return self.config_error
        if now-self.param_time>2.: return '驱动参数服务超时'
        if not self.link_ok: return '命令话题需要一个驱动订阅者且只有本上位机发布'
        age=r.feedback_timeout_ms*.001
        if now-self.ct>age: return '等待新鲜 CAN 类型 2 回帧'
        if now-self.ft>age: return '拉力解析计数未更新'
        if now-self.st>age: return 'ROS 电机状态过期'
        if self.error: return f'驱动故障 0x{self.error:02X}'
        if not all(map(math.isfinite,(self.angle,self.force,self.velocity))): return '无效传感器读数'
        force_problem = self.force_limit_problem()
        if force_problem: return force_problem
        if not r.angle_min_deg<math.degrees(self.angle)<r.angle_max_deg: return '达到卷筒行程边界'
        return ''

    def force_limit_problem(self):
        return '达到拉力保护值' if abs(self.force) >= self.rig.max_force_n else ''

    def send(self,value,enable):
        m=self.msg_type()
        m.header.stamp=self.node.get_clock().now().to_msg()
        if self.rig.channel == 3:
            m.mode=m.MODE_CURRENT
            m.current=float(value)
        else:
            m.mode=m.MODE_VELOCITY
            m.velocity=float(value)
        m.enable=enable
        self.pub.publish(m)

    def close(self):
        self.can.close()
        self.executor.remove_node(self.node)
        self.executor.shutdown()
        self.node.destroy_node()
        if self.ros.ok(): self.ros.shutdown()


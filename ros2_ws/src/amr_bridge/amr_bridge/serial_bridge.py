#!/usr/bin/env python3
"""
amr_bridge / serial_bridge
STM32 <-> ROS 2 koprusu (USB CDC, /dev/ttyACM0)

  ROS 2 -> robot :  /cmd_vel (Twist)      ->  $V,<v mm/s>,<w mrad/s>*CS
  robot -> ROS 2 :  $O,ms,x,y,th,vl,vr*CS ->  /odom, TF odom->base_footprint,
                                              /joint_states (tekerlek acilari)

CS: '$' ile '*' arasindaki karakterlerin XOR'u (NMEA tarzi, 2 hane hex).
"""
import math

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
import serial

from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
import glob

from sensor_msgs.msg import BatteryState, JointState
from tf2_ros import TransformBroadcaster


def nmea_xor(body: str) -> int:
    x = 0
    for ch in body:
        x ^= ord(ch)
    return x


def make_line(body: str) -> bytes:
    return ('$%s*%02X\r\n' % (body, nmea_xor(body))).encode('ascii')


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class SerialBridge(Node):

    def __init__(self):
        super().__init__('serial_bridge')

        # ---------- parametreler ----------
        self.port = self.declare_parameter('port', '/dev/ttyACM0').value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.publish_tf = self.declare_parameter('publish_tf', True).value
        self.track = self.declare_parameter('track', 0.325).value          # m
        self.wheel_r = self.declare_parameter('wheel_radius', 0.0638).value  # m
        self.cmd_rate = self.declare_parameter('cmd_rate', 20.0).value      # Hz
        self.cmd_timeout = self.declare_parameter('cmd_timeout', 1.0).value  # s
        self.max_v = self.declare_parameter('max_v', 0.8).value             # m/s
        self.max_w = self.declare_parameter('max_w', 3.0).value             # rad/s
        self.reset_on_start = self.declare_parameter('reset_on_start', True).value
        # Yerinde donus alt siniri: robot (agir govde + sarhos teker) ~0.9 rad/s'nin
        # altinda yerinde donemiyor, motorlar sadece vinliyor. Ileri hiz yokken gelen
        # kucuk donus komutlari bu degere yukseltilir. 0.0 = kapali.
        self.min_turn_w = self.declare_parameter('min_turn_w', 0.0).value      # rad/s
        self.turn_in_place_v = self.declare_parameter('turn_in_place_v', 0.03).value  # m/s
        self.turn_deadband = self.declare_parameter('turn_deadband', 0.05).value      # rad/s
        # Motor koruma (sikisma / stall): tekerlege hiz komutu gidiyor ama encoder
        # stall_time saniye boyunca neredeyse hic donus gormuyorsa motor kilitli demektir.
        # Kilitli motor cok akim ceker, isinir ve sargisi yanar (Aralik 2026'da iki motor
        # boyle kaybedildi). Bu durumda komutlar kesilir ve stall_cooldown boyunca dur.
        self.stall_guard = self.declare_parameter('stall_guard', True).value
        self.stall_time = self.declare_parameter('stall_time', 1.5).value          # s
        self.stall_cmd_min = self.declare_parameter('stall_cmd_min', 0.05).value   # m/s (teker)
        self.stall_vel_max = self.declare_parameter('stall_vel_max', 0.02).value   # m/s (teker)
        self.stall_cooldown = self.declare_parameter('stall_cooldown', 3.0).value  # s

        # ---------- ROS arayuzleri ----------
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.tf_bc = TransformBroadcaster(self)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)

        # ---------- durum ----------
        self.ser = None
        self.rx_buf = b''
        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.cmd_time = None        # son /cmd_vel zamani
        self.stop_sent = True       # komut bayatlayinca tek bir "dur" gonderildi mi
        self.last_ms = None         # robotun son zaman damgasi
        self.wheel_l = 0.0          # tekerlek acilari (rad)
        self.wheel_r_ang = 0.0
        self.n_ok = 0
        self.n_bad = 0
        self.meas_vl = 0.0          # encoder'dan olculen teker hizlari (m/s)
        self.meas_vr = 0.0
        self.stall_since = None     # sikisma suphesinin basladigi an
        self.stall_until = None     # bu ana kadar komut kesik (soguma)

        # ---------- pil izleme (Jetson'in INA3221 olcum cipi, VDD_IN = pil) ----------
        # Jetson pile dogrudan bagli; VDD_IN giris voltaji = 4S LiPo voltaji.
        # Aralik 2026'da pil 12.4 V'a (hucre 3.1 V) kadar fark edilmeden bosaldi.
        self.batt_warn = self.declare_parameter('battery_warn_v', 14.4).value   # 3.60 V/hucre
        self.batt_stop = self.declare_parameter('battery_stop_v', 14.0).value   # 3.50 V/hucre
        self.batt_file = self.find_vdd_in()
        self.batt_v = None
        self.batt_low = False       # True: motor komutlari kesik
        self.batt_pub = self.create_publisher(BatteryState, 'battery', 10)
        if self.batt_file:
            self.get_logger().info('Pil izleme acik: %s' % self.batt_file)
            self.create_timer(1.0, self.read_battery)
        else:
            self.get_logger().info('Pil izleme yok (INA3221 bulunamadi; Jetson disinda normal)')

        self.open_port()
        self.create_timer(0.01, self.read_serial)                 # 100 Hz okuma
        self.create_timer(1.0 / self.cmd_rate, self.send_cmd)     # 20 Hz komut
        self.create_timer(5.0, self.report)                       # 5 s'de bir durum

    # ================= seri port =================
    def open_port(self):
        try:
            self.ser = serial.Serial(self.port, 115200, timeout=0)
            self.ser.reset_input_buffer()
            self.rx_buf = b''
            self.get_logger().info('Baglandi: %s' % self.port)
            if self.reset_on_start:
                self.write(make_line('Z'))
                self.get_logger().info('Odometri sifirlandi ($Z)')
        except serial.SerialException as e:
            self.ser = None
            self.get_logger().warn('Port acilamadi (%s), tekrar denenecek...' % e,
                                   throttle_duration_sec=5.0)

    def write(self, data: bytes):
        if self.ser is None:
            return
        try:
            self.ser.write(data)
        except (serial.SerialException, OSError) as e:
            self.get_logger().error('Yazma hatasi: %s' % e)
            self.close_port()

    def close_port(self):
        try:
            if self.ser is not None:
                self.ser.close()
        except Exception:
            pass
        self.ser = None

    # ================= ROS 2 -> robot =================
    def on_cmd_vel(self, msg: Twist):
        self.cmd_v = max(-self.max_v, min(self.max_v, msg.linear.x))
        w = max(-self.max_w, min(self.max_w, msg.angular.z))
        if (self.min_turn_w > 0.0 and abs(self.cmd_v) < self.turn_in_place_v
                and self.turn_deadband < abs(w) < self.min_turn_w):
            w = math.copysign(self.min_turn_w, w)
        self.cmd_w = w
        self.cmd_time = self.get_clock().now()
        self.stop_sent = False

    # ================= pil =================
    @staticmethod
    def find_vdd_in():
        for lab in glob.glob('/sys/bus/i2c/drivers/ina3221/*/hwmon/hwmon*/in*_label'):
            try:
                if open(lab).read().strip() == 'VDD_IN':
                    return lab[:-len('_label')] + '_input'
            except OSError:
                pass
        return None

    def read_battery(self):
        try:
            v = int(open(self.batt_file).read().strip()) * 1e-3
        except (OSError, ValueError):
            return
        # motor kalkislarindaki anlik dususlere takilmamak icin yavas ortalama
        self.batt_v = v if self.batt_v is None else 0.9 * self.batt_v + 0.1 * v
        m = BatteryState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.voltage = float(self.batt_v)
        m.cell_voltage = [float(self.batt_v / 4.0)] * 4
        m.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
        m.present = True
        self.batt_pub.publish(m)
        if self.batt_v < self.batt_stop:
            if not self.batt_low:
                self.get_logger().error(
                    'PIL BITTI: %.2f V (hucre %.2f V). Motorlar durduruldu. '
                    'Jetson\'i kapatip pili sarj et!' % (self.batt_v, self.batt_v / 4))
            self.batt_low = True
        elif self.batt_v < self.batt_warn:
            self.get_logger().warn('Pil azaliyor: %.2f V (hucre %.2f V). Sarja hazirlan.'
                                   % (self.batt_v, self.batt_v / 4), throttle_duration_sec=30.0)

    def stall_check(self, now) -> bool:
        """True: motor korumasi devrede, komut gonderme."""
        if not self.stall_guard:
            return False
        if self.stall_until is not None:
            if now < self.stall_until:
                return True
            self.stall_until = None
            self.stall_since = None
            self.get_logger().info('Motor korumasi: soguma bitti, komutlar tekrar acik')
        half = 0.5 * self.track
        cmd_l = self.cmd_v - self.cmd_w * half
        cmd_r = self.cmd_v + self.cmd_w * half
        stuck = ((abs(cmd_l) >= self.stall_cmd_min and abs(self.meas_vl) < self.stall_vel_max) or
                 (abs(cmd_r) >= self.stall_cmd_min and abs(self.meas_vr) < self.stall_vel_max))
        if not stuck:
            self.stall_since = None
            return False
        if self.stall_since is None:
            self.stall_since = now
            return False
        if (now - self.stall_since).nanoseconds * 1e-9 >= self.stall_time:
            self.stall_until = now + Duration(seconds=self.stall_cooldown)
            self.get_logger().error(
                'MOTOR KORUMASI: komut var ama teker donmuyor (sol %.2f, sag %.2f m/s istendi; '
                'olculen %.2f / %.2f). Motorlar %.0f s durduruldu. Robot sikismis olabilir!'
                % (cmd_l, cmd_r, self.meas_vl, self.meas_vr, self.stall_cooldown))
            return True
        return False

    def send_cmd(self):
        if self.ser is None or self.cmd_time is None:
            return
        now = self.get_clock().now()
        age = (now - self.cmd_time).nanoseconds * 1e-9
        if age <= self.cmd_timeout and (self.batt_low or self.stall_check(now)):
            self.write(make_line('V,0,0'))
            return
        if age <= self.cmd_timeout:
            body = 'V,%d,%d' % (int(round(self.cmd_v * 1000.0)),
                                int(round(self.cmd_w * 1000.0)))
            self.write(make_line(body))
        elif not self.stop_sent:
            # komut kesildi: bir kez "dur" gonder, sonra sus
            # (sustugumuzda robot 0.5 s sonra Bluetooth kumandaya doner)
            self.write(make_line('V,0,0'))
            self.stop_sent = True

    # ================= robot -> ROS 2 =================
    def read_serial(self):
        if self.ser is None:
            self.open_port()
            return
        try:
            n = self.ser.in_waiting
            if n:
                self.rx_buf += self.ser.read(n)
        except (serial.SerialException, OSError) as e:
            self.get_logger().error('Okuma hatasi: %s (kablo cikti mi?)' % e)
            self.close_port()
            return

        while b'\n' in self.rx_buf:
            line, self.rx_buf = self.rx_buf.split(b'\n', 1)
            self.handle_line(line.strip())
        if len(self.rx_buf) > 512:          # satir sonu hic gelmezse tasma olmasin
            self.rx_buf = b''

    def handle_line(self, raw: bytes):
        try:
            line = raw.decode('ascii')
        except UnicodeDecodeError:
            self.n_bad += 1
            return
        if not line.startswith('$') or '*' not in line:
            self.n_bad += 1
            return
        body, cs = line[1:].split('*', 1)
        try:
            if nmea_xor(body) != int(cs, 16):
                self.n_bad += 1
                return
        except ValueError:
            self.n_bad += 1
            return

        f = body.split(',')
        if f[0] != 'O' or len(f) != 7:
            return
        try:
            ms, x, y, th, vl, vr = (int(v) for v in f[1:])
        except ValueError:
            self.n_bad += 1
            return
        self.n_ok += 1
        self.publish_odom(ms, x * 1e-3, y * 1e-3, th * 1e-3, vl * 1e-3, vr * 1e-3)

    def publish_odom(self, ms, x, y, th, vl, vr):
        self.meas_vl = vl
        self.meas_vr = vr
        now = self.get_clock().now().to_msg()
        q = yaw_to_quat(th)
        v = 0.5 * (vl + vr)
        w = (vr - vl) / self.track

        # --- TF: odom -> base_footprint ---
        if self.publish_tf:
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = x
            t.transform.translation.y = y
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = q
            self.tf_bc.sendTransform(t)

        # --- /odom ---
        o = Odometry()
        o.header.stamp = now
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x = x
        o.pose.pose.position.y = y
        (o.pose.pose.orientation.x, o.pose.pose.orientation.y,
         o.pose.pose.orientation.z, o.pose.pose.orientation.w) = q
        o.twist.twist.linear.x = v
        o.twist.twist.angular.z = w
        # kovaryans: x, y, yaw icin makul belirsizlik; z/roll/pitch kullanilmiyor
        pc = [0.0] * 36
        pc[0] = pc[7] = 0.01
        pc[14] = pc[21] = pc[28] = 1e6
        pc[35] = 0.05
        o.pose.covariance = pc
        tc = [0.0] * 36
        tc[0] = 0.01
        tc[7] = tc[14] = tc[21] = tc[28] = 1e6
        tc[35] = 0.05
        o.twist.covariance = tc
        self.odom_pub.publish(o)

        # --- /joint_states: tekerlek acilari (RViz'de donsunler diye) ---
        if self.last_ms is not None:
            dt = ((ms - self.last_ms) & 0xFFFFFFFF) * 1e-3
            if 0.0 < dt < 0.5:
                self.wheel_l += vl / self.wheel_r * dt
                self.wheel_r_ang += vr / self.wheel_r * dt
        self.last_ms = ms
        js = JointState()
        js.header.stamp = now
        js.name = ['left_wheel_joint', 'right_wheel_joint']
        js.position = [self.wheel_l, self.wheel_r_ang]
        js.velocity = [vl / self.wheel_r, vr / self.wheel_r]
        self.joint_pub.publish(js)

    # ================= durum raporu =================
    def report(self):
        if self.ser is None:
            return
        pil = '' if self.batt_v is None else ', pil %.2f V' % self.batt_v
        self.get_logger().info('5 s: %d odom satiri (~%.0f Hz), %d bozuk satir%s'
                               % (self.n_ok, self.n_ok / 5.0, self.n_bad, pil))
        self.n_ok = 0
        self.n_bad = 0

    def shutdown(self):
        self.write(make_line('V,0,0'))
        self.close_port()


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

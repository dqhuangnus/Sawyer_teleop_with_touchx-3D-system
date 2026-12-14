#!/usr/bin/env python3
"""FT300 统一入口: 认串口 + 读数(优先 ROS 话题, 没有再直接开串口). 所有脚本都从这里拿 FT300, 不要再各自写死 ttyUSB.

认口规则(按序列号认, 不按 ttyUSB 编号, 编号插拔后会变):
  1. /dev/serial/by-id/ 下序列号 DA43ICVO 的那根 FTDI RS-485 线 = FT300 (夹爪是 DAK2EGB4, 永远不碰).
  2. 找不到这根线(换了线) → 在其它 FTDI RS-485 线里找, 排除夹爪那根; 先被动听 0.3s 有没有 FT300 流帧(0x20 0x4E+CRC),
     没有再发一次只读的 Modbus 读寄存器 180(19200, 从站 9), 回包格式+CRC 对上才认.
  3. 端口已被别的进程占着(rq_sensor / ft300_logger / 其它脚本) → 报出是谁, 不抢.

读数:
  open_ft300() → 有 /robotiq_ft_wrench 在发(rq_sensor 节点常驻) 就订阅它(需先 rospy.init_node); 否则直接开串口流模式.
  两种来源接口一样: .buf = [(时间戳 s, Fx, Fy, Fz, Mx, My, Mz), ...], .bad, .source, .stop().
  原始读数带大偏置(Fy~190N), 各脚本自己静止去零(读数 - F0). 压力 = -(Fz - F0z).

命令行:
  python3 ft300.py            # 打印认到的口、谁占着、读 1s 看帧率
  python3 ft300.py --port     # 只打印口名(给 rq_sensor 的 _serial_id 用, 例: ttyUSB1)
"""
import os, sys, glob, time, struct, threading

FT300_SERIAL = 'DA43ICVO'
GRIPPER_SERIAL = 'DAK2EGB4'
TOPIC = '/robotiq_ft_wrench'


def crc16(d):
    c = 0xFFFF
    for b in d:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return struct.pack('<H', c)


def holders(dev):
    """哪些进程开着这个设备(读 /proc/*/fd), 返回 [(pid, 命令行)]."""
    real = os.path.realpath(dev); out = []
    for fd in glob.glob('/proc/[0-9]*/fd/*'):
        try:
            if os.path.realpath(fd) == real:
                pid = int(fd.split('/')[2])
                if pid == os.getpid(): continue
                cmd = open('/proc/%d/cmdline' % pid, 'rb').read().replace(b'\0', b' ').decode(errors='replace').strip()
                if (pid, cmd) not in out: out.append((pid, cmd))
        except Exception:
            pass
    return out


def _looks_like_ft300(dev):
    import serial
    with serial.Serial(dev, 19200, timeout=0.3) as s:
        raw = s.read(256)                                     # 1) 被动听: 已在流模式就有 0x20 0x4E 帧
        for i in range(max(0, len(raw) - 15)):
            if raw[i:i + 2] == b'\x20\x4e' and crc16(raw[i:i + 14]) == raw[i + 14:i + 16]: return True
        q = bytes([9, 4, 0, 180, 0, 6]); s.reset_input_buffer(); s.write(q + crc16(q))   # 2) 只读请求: 读力寄存器
        r = s.read(17)
        return len(r) == 17 and r[:3] == b'\x09\x04\x0c' and crc16(r[:15]) == r[15:]


def find_port(verify_fallback=True):
    """返回 FT300 的设备路径(by-id 或 /dev/ttyUSBx). 找不到抛 RuntimeError."""
    ids = glob.glob('/dev/serial/by-id/*')
    mine = [p for p in ids if FT300_SERIAL in p]
    if mine: return mine[0]
    cands = [p for p in ids if 'FTDI' in p and GRIPPER_SERIAL not in p]
    for p in cands:
        if holders(p): continue                               # 别人占着的不去探
        try:
            if verify_fallback and _looks_like_ft300(p): return p
        except Exception:
            pass
    raise RuntimeError('没找到 FT300: by-id 里没有序列号 %s 的线, 其它 FTDI 线(%s)也没应答. 看线插没插、有没有供电.'
                       % (FT300_SERIAL, ', '.join(os.path.basename(c) for c in cands) or '无'))


def tty_name(dev=None):
    return os.path.basename(os.path.realpath(dev or find_port()))


def topic_alive():
    """有没有活着的节点在发 /robotiq_ft_wrench(问 master + 逐个 ping 发布者; 不需要 init_node).
    被 kill 的节点 master 里会留着旧登记, 只看 master 会误判 → 要 ping 到进程才算."""
    try:
        import rosgraph, socket
        from xmlrpc.client import ServerProxy
        m = rosgraph.Master('/ft300_probe'); pubs = [ns for t, ns in m.getSystemState()[0] if t == TOPIC]
        for node in (pubs[0] if pubs else []):
            try:
                old = socket.getdefaulttimeout(); socket.setdefaulttimeout(0.5)
                try: code, _, _ = ServerProxy(m.lookupNode(node)).getPid('/ft300_probe')
                finally: socket.setdefaulttimeout(old)
                if code == 1: return True
            except Exception:
                pass
        return False
    except Exception:
        return False


class FT300Serial:
    """直接开串口. stream=True: 写寄存器 410=0x0200 开流模式(~100Hz); False: Modbus 轮询(~60Hz)."""
    def __init__(self, port=None, stream=True):
        import serial, numpy as np
        self.np = np; port = port or find_port()
        h = holders(port)
        if h: raise RuntimeError('FT300 口 %s 被占着: %s (一个口只能一个程序开; 若是 rq_sensor 在跑, 用 open_ft300() 走话题)'
                                 % (tty_name(port), '; '.join('pid %d %s' % x for x in h)))
        self.port = port; self.source = 'serial:' + tty_name(port)
        self.s = serial.Serial(port, 19200, timeout=0.1); self.stream = stream
        self.s.write(b'\xff' * 50); time.sleep(0.2); self.s.reset_input_buffer()
        self.q = bytes([9, 4, 0, 180, 0, 6]); self.q += crc16(self.q)
        if stream:
            w = bytes([9, 0x10, 0x01, 0x9A, 0x00, 0x01, 0x02, 0x02, 0x00]); self.s.write(w + crc16(w)); self.s.read(8)
        self.buf = []; self.run = True; self.bad = 0
        self.th = threading.Thread(target=self._loop, daemon=True); self.th.start()

    def read_once(self):
        self.s.reset_input_buffer(); self.s.write(self.q)
        r = self.s.read(17)
        if len(r) != 17 or r[:3] != b'\x09\x04\x0c' or crc16(r[:15]) != r[15:]:
            self.bad += 1; return None
        v = struct.unpack('>6h', r[3:15])
        return self.np.array(v[:3]) / 100.0, self.np.array(v[3:]) / 1000.0

    def _loop(self):
        np = self.np
        if not self.stream:
            while self.run:
                x = self.read_once()
                if x is not None: self.buf.append((time.time(),) + tuple(x[0]) + tuple(x[1]))
            return
        raw = b''
        while self.run:
            raw += self.s.read(64); now = time.time(); i = 0; fr = []
            while i + 16 <= len(raw):
                if raw[i:i + 2] == b'\x20\x4e' and crc16(raw[i:i + 14]) == raw[i + 14:i + 16]:
                    v = struct.unpack('<6h', raw[i + 2:i + 14])
                    fr.append(tuple(np.array(v[:3]) / 100.0) + tuple(np.array(v[3:]) / 1000.0)); i += 16
                else:
                    i += 1; self.bad += 1
            raw = raw[i:]
            n = len(fr)   # 一次读到几帧: 按 100Hz 往回排时间戳(最后一帧=现在), 不再几帧共用一个
            for k, f in enumerate(fr): self.buf.append((now - (n - 1 - k) * 0.01,) + f)

    def stop(self):
        self.run = False; self.th.join(1)
        try:
            if self.stream: self.s.write(b'\xff' * 50)
            self.s.close()
        except Exception:
            pass


class FT300Ros:
    """订阅 rq_sensor 发的 /robotiq_ft_wrench. 调用前必须已 rospy.init_node. 时间戳用消息里的(ft300_bridge 按帧排好的; 本机时钟, 和串口版一致)."""
    def __init__(self):
        import rospy
        from geometry_msgs.msg import WrenchStamped
        self.buf = []; self.bad = 0; self.source = 'ros:' + TOPIC
        def cb(m):
            f, t = m.wrench.force, m.wrench.torque
            ts = m.header.stamp.to_sec() or time.time()
            self.buf.append((ts, f.x, f.y, f.z, t.x, t.y, t.z))
        self.sub = rospy.Subscriber(TOPIC, WrenchStamped, cb, queue_size=200, tcp_nodelay=True)

    def stop(self):
        try: self.sub.unregister()
        except Exception: pass


def open_ft300(prefer_ros=True, port=None, wait=1.5):
    """有 rq_sensor 在发就订阅(要求已 init_node), 否则直接开串口. 等 wait 秒确认有数, 没数抛 RuntimeError."""
    if prefer_ros and topic_alive():
        import rospy
        if not rospy.core.is_initialized():
            raise RuntimeError('rq_sensor 在发 %s, 但本进程还没 rospy.init_node: 先 init_node 再 open_ft300()' % TOPIC)
        ft = FT300Ros()
    else:
        ft = FT300Serial(port)
    t0 = time.time()
    while time.time() - t0 < wait and len(ft.buf) < 20: time.sleep(0.05)
    if len(ft.buf) < 20:
        ft.stop(); raise RuntimeError('FT300(%s) %.1fs 内没读数' % (ft.source, wait))
    return ft


if __name__ == '__main__':
    if '--port' in sys.argv:
        print(tty_name()); sys.exit(0)
    p = find_port(); print('FT300 口: %s → %s' % (p, os.path.realpath(p)))
    h = holders(p); print('占用: %s' % ('; '.join('pid %d %s' % x for x in h) if h else '无'))
    print('话题 %s: %s' % (TOPIC, '在发' if topic_alive() else '没有'))
    g = [x for x in glob.glob('/dev/serial/by-id/*') if GRIPPER_SERIAL in x]
    print('夹爪口(不碰): %s' % (('%s → %s' % (g[0], os.path.realpath(g[0]))) if g else '没找到'))
    if not h and not topic_alive():
        ft = FT300Serial(p); time.sleep(1.0); n = len(ft.buf); ft.stop(); print('串口读 1s: %d 帧, 坏字节 %d' % (n, ft.bad))

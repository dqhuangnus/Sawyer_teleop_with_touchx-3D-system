#!/usr/bin/env python3
"""FT300 常驻流模式桥: 串口流模式 100Hz 每一帧都发 /robotiq_ft_wrench (geometry_msgs/WrenchStamped), 代替 rq_sensor(它只发 62.5Hz, 丢 ~37% 帧).
常驻 = FT300 一直在读, 一直是热的, 脚本不用预热; 多个程序同时订阅. 读数是原始值(带偏置), 各脚本自己去零.
认口按序列号(ft300.find_port), 不碰夹爪口; 口被占(比如 rq_sensor 在跑)就报出是谁并退出.
用法(后台常驻):  nohup python3 -u /root/ft300_bridge.py > /tmp/ft300_bridge.log 2>&1 &
停:             pkill -f ft300_bridge.py
"""
import time, sys
sys.path.insert(0, '/root')
import rospy
from geometry_msgs.msg import WrenchStamped
from ft300 import FT300Serial, find_port, tty_name, topic_alive, TOPIC


def main():
    rospy.init_node('ft300_bridge', disable_signals=True)
    if topic_alive(): sys.exit('✗ 已经有节点在发 %s (rq_sensor 或另一个 bridge), 先停掉它' % TOPIC)
    port = find_port(); ft = FT300Serial(port, stream=True)
    pub = rospy.Publisher(TOPIC, WrenchStamped, queue_size=200, tcp_nodelay=True)
    print('ft300_bridge: %s (%s) → %s, 流模式' % (port, tty_name(port), TOPIC), flush=True)
    i = 0; n_pub = 0; t_rep = time.time(); n_rep = 0; t_last = time.time()
    msg = WrenchStamped(); msg.header.frame_id = 'ft300'
    try:
        while not rospy.is_shutdown():
            b = ft.buf; j = len(b)
            for r in b[i:j]:
                msg.header.stamp = rospy.Time.from_sec(r[0])
                msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = r[1], r[2], r[3]
                msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = r[4], r[5], r[6]
                pub.publish(msg); n_pub += 1
            if j > i: t_last = time.time()
            i = j
            if i > 20000: del ft.buf[:i]; i = 0          # 常驻: 别让缓冲无限长
            now = time.time()
            if now - t_last > 2.0:
                print('!! FT300 2s 没新帧 → 重开串口', flush=True)
                ft.stop(); time.sleep(1.0); port = find_port(); ft = FT300Serial(port, stream=True); i = 0; t_last = time.time()
            if now - t_rep > 60.0:
                print('%s  %.1f 帧/s  坏字节累计 %d' % (time.strftime('%H:%M:%S'), (n_pub - n_rep) / (now - t_rep), ft.bad), flush=True)
                t_rep = now; n_rep = n_pub
            time.sleep(0.005)
    finally:
        ft.stop()


if __name__ == '__main__':
    main()

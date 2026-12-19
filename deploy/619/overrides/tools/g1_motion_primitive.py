#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G1 闭环单动作原语：转指定角度 / 直走指定距离。

用途：测“单纯转身对位置的影响”和“直走 x 米误差”。
位姿源：PosNav 的 /g1/live_bev/robot（map 系 PoseStamped）。
控制：50 Hz 发 API 7105 velocity=[vx,0,wz]，duration=0.1s。

★ 默认 dry-run；必须显式 --execute 才会发运动指令。
★ 本工具不查询/切换 FSM；运行前必须由现场遥控进入 FSM 501。
★ 一次只执行一个动作；不自动重试。

用法（在 G1 的 ROS2 环境/容器内）：
  python3 g1_motion_primitive.py --turn-deg 90 --omega 0.5 --execute
  python3 g1_motion_primitive.py --turn-deg -180 --omega 0.5 --execute
  python3 g1_motion_primitive.py --straight-m 1.0 --speed 0.3 --execute
  python3 g1_motion_primitive.py --turn-deg 90 --omega 0.5          # dry-run
"""
import argparse
import json
import math
import os
import signal
import sys
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from unitree_api.msg import Request


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def planar(msg):
    """PoseStamped -> (x,y,yaw)；拒绝非 map / 非法四元数。"""
    p, q = msg.pose.position, msg.pose.orientation
    vals = (p.x, p.y, q.x, q.y, q.z, q.w)
    if msg.header.frame_id != 'map' or not all(math.isfinite(v) for v in vals):
        raise ValueError('expected finite map pose')
    n = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if n < 1e-9:
        raise ValueError('invalid quaternion')
    x, y, z, w = (v / n for v in (q.x, q.y, q.z, q.w))
    return (p.x, p.y, math.atan2(2 * (w * z + x * y),
                                 1 - 2 * (y * y + z * z)))


class Primitive(Node):
    control_hz = 50.0
    command_duration = 0.1
    pose_timeout = 0.5

    def __init__(self, args):
        super().__init__('g1_motion_primitive')
        self.args = args
        self.pub = self.create_publisher(Request, '/api/sport/request', 1)
        self.create_subscription(PoseStamped, '/g1/live_bev/robot',
                                 self.on_pose, 1)
        self.create_timer(1.0 / self.control_hz, self.tick)
        self.pose = None
        self.pose_rx = -math.inf
        self.phase = 'wait_pose'
        self.created = time.monotonic()
        self.start_pose = None
        self.stop_pose = None
        self.prev_yaw = None
        self.yaw_accum = 0.0
        self.progress = 0.0
        self.prestill_ref = None
        self.prestill_at = None
        self.command_at = None
        self.settle_until = None
        self.finished = False
        self.interrupted = False
        self.result = {'mode': 'turn' if args.turn_deg is not None else 'straight',
                       'ok': False, 'reason': '', 'execute': bool(args.execute),
                       'target': (args.turn_deg if args.turn_deg is not None
                                  else args.straight_m)}
        if args.turn_deg is not None:
            self.target = math.radians(abs(args.turn_deg))
            self.turn_sign = 1 if args.turn_deg > 0 else -1
            self.stop_margin = math.radians(args.stop_margin_deg)
        else:
            self.target = float(args.straight_m)
            self.stop_margin = float(args.stop_margin_m)
        self.speed = float(args.speed)
        self.omega = float(args.omega)
        self.timeout = float(args.timeout)
        self.settle = float(args.settle)
        signal.signal(signal.SIGINT, self._interrupt)
        signal.signal(signal.SIGTERM, self._interrupt)
        self.get_logger().info(
            'target=%s %.3f; dry_run=%s; waiting for /g1/live_bev/robot' % (
                'turn_rad' if args.turn_deg is not None else 'straight_m',
                self.target, not args.execute))

    def _interrupt(self, *_):
        # 不要在信号处理函数里直接调用 rclpy.shutdown/发布；交给定时器。
        self.interrupted = True

    def on_pose(self, msg):
        try:
            self.pose = planar(msg)
            self.pose_rx = time.monotonic()
        except ValueError:
            self.pose_rx = -math.inf

    def fresh(self):
        return self.pose is not None and time.monotonic() - self.pose_rx <= self.pose_timeout

    def send(self, vx=0.0, wz=0.0):
        request = Request()
        request.header.identity.id = time.monotonic_ns()
        request.header.identity.api_id = 7105
        request.header.policy.noreply = True
        request.parameter = json.dumps({
            'velocity': [float(vx), 0.0, float(wz)],
            'duration': self.command_duration,
        })
        self.pub.publish(request)

    def _update_yaw(self):
        if self.start_pose is None:
            return
        yaw = self.pose[2]
        if self.prev_yaw is not None:
            self.yaw_accum += wrap(yaw - self.prev_yaw)
        self.prev_yaw = yaw

    def _metrics(self):
        if self.start_pose is None:
            return {}
        sx, sy, syaw = self.start_pose
        fx, fy, fyaw = (self.pose if self.pose is not None else self.start_pose)
        dx, dy = fx - sx, fy - sy
        ux, uy = math.cos(syaw), math.sin(syaw)
        return {
            'start_pose': [sx, sy, syaw],
            'stop_pose': list(self.stop_pose) if self.stop_pose is not None else None,
            'final_pose': [fx, fy, fyaw],
            'displacement_m': math.hypot(dx, dy),
            'forward_m': dx * ux + dy * uy,
            'lateral_m': -dx * uy + dy * ux,
            'yaw_accum_deg': math.degrees(self.yaw_accum),
            'target_deg': (math.degrees(self.turn_sign * self.target)
                           if self.args.turn_deg is not None else None),
            'target_m': (self.target if self.args.straight_m is not None else None),
            'progress_m': self.progress,
        }

    def finish(self, reason):
        if self.finished:
            return
        self.finished = True
        # 先发零速度，再等 0.2 s 让最后一条 0.1 s 指令覆盖掉旧指令。
        try:
            self.send(0.0, 0.0)
        except Exception:
            pass
        time.sleep(0.2)
        self.result.update({'ok': reason == 'target' or reason == 'settled',
                            'reason': reason})
        self.result.update(self._metrics())
        text = json.dumps(self.result, ensure_ascii=False, indent=2,
                          sort_keys=True)
        print(text, flush=True)
        if self.args.out:
            try:
                with open(os.path.expanduser(self.args.out), 'w',
                          encoding='utf-8') as f:
                    f.write(text + '\n')
            except OSError as exc:
                print('WARN: cannot write --out: %s' % exc, file=sys.stderr)
        self.get_logger().info('finished: %s' % reason)
        try:
            rclpy.shutdown()
        except Exception:
            pass

    def abort(self, reason):
        if self.finished:
            return
        try:
            self.send(0.0, 0.0)
        except Exception:
            pass
        self.finish(reason)

    def tick(self):
        if self.finished:
            return
        if self.interrupted:
            self.abort('interrupted')
            return
        now = time.monotonic()
        try:
            if self.phase == 'wait_pose':
                if not self.fresh():
                    if now - self.created > self.args.pose_wait:
                        self.abort('pose_timeout')
                    return
                self.start_pose = self.pose
                self.prev_yaw = self.pose[2]
                self.prestill_ref = self.pose
                self.prestill_at = now
                self.phase = 'prestill'
                self.get_logger().info('pose received, checking stillness')
                return

            if self.phase == 'prestill':
                if not self.fresh():
                    self.abort('pose_stale')
                    return
                if now - self.prestill_at < self.args.still_s:
                    return
                dx = self.pose[0] - self.prestill_ref[0]
                dy = self.pose[1] - self.prestill_ref[1]
                dyaw = abs(wrap(self.pose[2] - self.prestill_ref[2]))
                if (math.hypot(dx, dy) > self.args.still_tol_m or
                        dyaw > math.radians(self.args.still_tol_deg)):
                    self.abort('not_still')
                    return
                self.start_pose = self.pose
                self.prev_yaw = self.pose[2]
                self.yaw_accum = 0.0
                self.progress = 0.0
                self.command_at = now
                self.phase = 'moving'
                self.get_logger().info('start; execute=%s' % self.args.execute)
                if not self.args.execute:
                    self.abort('dry_run')
                    return
                return

            if self.phase == 'moving':
                if not self.fresh():
                    self.abort('pose_stale')
                    return
                if now - self.command_at > self.timeout:
                    self.abort('timeout')
                    return
                self._update_yaw()
                if self.args.turn_deg is not None:
                    self.progress = abs(self.yaw_accum)
                    if self.progress >= max(0.0, self.target - self.stop_margin):
                        self.stop_pose = self.pose
                        self.send(0.0, 0.0)
                        self.phase = 'settle'
                        self.settle_until = now + self.settle
                        self.get_logger().info(
                            'turn target reached: %.2f deg' %
                            math.degrees(self.yaw_accum))
                        return
                    self.send(0.0, self.turn_sign * self.omega)
                else:
                    ux = math.cos(self.start_pose[2])
                    uy = math.sin(self.start_pose[2])
                    dx = self.pose[0] - self.start_pose[0]
                    dy = self.pose[1] - self.start_pose[1]
                    self.progress = dx * ux + dy * uy
                    if self.progress >= max(0.0, self.target - self.stop_margin):
                        self.stop_pose = self.pose
                        self.send(0.0, 0.0)
                        self.phase = 'settle'
                        self.settle_until = now + self.settle
                        self.get_logger().info(
                            'straight target reached: %.3f m' % self.progress)
                        return
                    self.send(self.speed, 0.0)
                return

            if self.phase == 'settle':
                self.send(0.0, 0.0)
                if self.fresh():
                    self._update_yaw()
                if now >= self.settle_until:
                    self.finish('settled')
                return
        except Exception as exc:  # noqa: BLE001
            self.abort('exception: %s' % exc)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--turn-deg', type=float, help='带符号目标角度；+左转/-右转')
    g.add_argument('--straight-m', type=float, help='沿初始机头方向直走距离 [m]')
    ap.add_argument('--omega', type=float, default=1.0,
                    help='转向角速度幅值 [rad/s]，默认 1.0（与导航参数一致）')
    ap.add_argument('--speed', type=float, default=0.5,
                    help='直走速度 [m/s]，默认 0.5（与导航参数一致）')
    ap.add_argument('--stop-margin-deg', type=float, default=1.0,
                    help='转向提前停止角 [deg]，默认 1.0')
    ap.add_argument('--stop-margin-m', type=float, default=0.02,
                    help='直走提前停止距离 [m]，默认 0.02')
    ap.add_argument('--settle', type=float, default=2.0,
                    help='停止后等待 [s]，默认 2.0')
    ap.add_argument('--timeout', type=float, default=120.0,
                    help='动作超时 [s]，默认 120')
    ap.add_argument('--pose-wait', type=float, default=15.0,
                    help='等待首个 PosNav 位姿 [s]')
    ap.add_argument('--still-s', type=float, default=0.5,
                    help='起步静止确认窗口 [s]')
    ap.add_argument('--still-tol-m', type=float, default=0.05,
                    help='起步静止位置容差 [m]')
    ap.add_argument('--still-tol-deg', type=float, default=5.0,
                    help='起步静止角度容差 [deg]')
    ap.add_argument('--out', default=None, help='可选：结果 JSON 写入路径')
    ap.add_argument('--execute', action='store_true',
                    help='真正发运动指令；不加则只做 dry-run')
    args = ap.parse_args()

    if args.turn_deg is not None:
        if args.turn_deg == 0:
            ap.error('--turn-deg 不能为 0')
    elif args.straight_m <= 0:
        ap.error('--straight-m 必须 > 0')
    if args.omega <= 0 or args.speed <= 0:
        ap.error('--omega/--speed 必须 > 0')

    if not args.execute:
        print(json.dumps({
            'dry_run': True,
            'mode': 'turn' if args.turn_deg is not None else 'straight',
            'target': args.turn_deg if args.turn_deg is not None else args.straight_m,
            'omega': args.omega, 'speed': args.speed,
            'note': 'add --execute to send motion; FSM 501 + clearance + remote required',
        }, ensure_ascii=False, indent=2))
        return 0

    rclpy.init()
    node = Primitive(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.abort('interrupted')
    finally:
        try:
            node.send(0.0, 0.0)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if node.result.get('ok') else 1


if __name__ == '__main__':
    sys.exit(main())

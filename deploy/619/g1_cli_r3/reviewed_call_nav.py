"""One-goal G1 integration example. Default: discovery/status only.

No SSH, deployment, controller tuning, reconnect or automatic navigation retry.
TCP transport reuses the existing task-planning client without modifications.
"""
import argparse
from datetime import datetime, timezone
import getpass
import json
import math
import os
from pathlib import Path
import threading
import time
import uuid

FRAME = 'd3_619_slam_world_x_forward_y_left_z_up_m'
ACTION = '/nav/navigate_to'
LIMITS = dict(pos_tol=.05, yaw_tol=.17, timeout=120., max_speed=.5)


class Trace:
    def __init__(self, path, request_id):
        self.stream = Path(path).open('x', encoding='utf-8')
        self.request_id, self.lock = request_id, threading.Lock()

    def write(self, event, **data):
        row = dict(utc=datetime.now(timezone.utc).isoformat(),
                   monotonic_s=time.monotonic(), request_id=self.request_id, event=event)
        row.update(data)
        with self.lock:
            if self.stream.closed:
                return
            self.stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False)+'\n')
            self.stream.flush()

    def close(self):
        with self.lock:
            self.stream.close()


def classify(status, result):
    if status == 4 and result.get('success') is True and result.get('reason') == 'arrived':
        return 'completed'
    if status == 5 and result.get('success') is False:
        return 'cancelled'
    if status == 6 and result.get('success') is False:
        return 'failed'
    return 'unknown'


def goal_fields(args):
    values = (args.gx, args.gy, args.gyaw)
    if any(v is None or not math.isfinite(v) for v in values):
        raise ValueError('Explicit finite --gx, --gy and --gyaw are required')
    if abs(args.gyaw) > math.pi:
        raise ValueError('--gyaw is radians in [-pi, pi]')
    goal = {p+k: 0. for p in ('s_', 'g_') for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')}
    goal.update(LIMITS)
    goal.update(g_x=args.gx, g_y=args.gy, g_yaw=args.gyaw)
    return goal


def run_tcp(args, goal, trace, token=None):
    from client_support.tcp_client import NavigationClient
    done, answer = threading.Event(), {}

    def receive(row):
        trace.write('tcp_received', packet=row)
        kind, data = row.get('type'), row.get('data', {})
        if kind == 'result':
            answer.update(outcome=classify(data.get('ros_goal_status'), data.get('result', {})),
                          ros_status=data.get('ros_goal_status'), result=data.get('result'))
        elif kind in ('goal_rejected', 'dispatch_rejected'):
            answer.update(outcome='rejected', rejection_stage=kind, detail=data)
        elif kind in ('connection_lost', 'execution_state_unknown'):
            answer.update(outcome='unknown', detail=data)
        else:
            return
        done.set()

    client = NavigationClient(receive)
    dispatched = False
    try:
        token = token or os.environ.get('FIELD_BRIDGE_TOKEN') or getpass.getpass('Bridge token (hidden): ')
        client.connect(args.host, args.port, token)
        if goal is None:
            return dict(outcome='checked', transport='tcp', status=client.status)
        request = dict(goal=goal, coordinate_frame=args.frame, source_action_id=args.source_action_id)
        trace.write('dispatch_intent', transport='tcp', request=request)
        dispatched = True  # A send exception can mean delivery is uncertain.
        client.navigate(request, request_id=trace.request_id)
        if not done.wait(goal['timeout']+15):
            client.cancel()
            trace.write('local_wait_expired', cancellation_requested=True, stop_confirmed=False)
            return dict(outcome='unknown', reason='terminal_result_missing')
        return dict(answer)
    except (Exception, KeyboardInterrupt) as exc:
        return dict(outcome='unknown' if dispatched else 'unavailable', error=type(exc).__name__)
    finally:
        client.close()


def run_ros(args, goal, trace):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.action import ActionClient
    from nav_interfaces.action import NavigateTo
    from rosidl_runtime_py.convert import message_to_ordereddict
    from client_support.tcp_protocol import GOAL_TYPES
    if NavigateTo.Goal.get_fields_and_field_types() != GOAL_TYPES:
        return dict(outcome='unavailable', reason='NavigateTo_schema_mismatch')
    context = Context()
    rclpy.init(args=[], context=context)
    node = rclpy.create_node('g1_integration_'+uuid.uuid4().hex[:10], context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    client, handle, dispatched = ActionClient(node, NavigateTo, ACTION), None, False

    def wait(future, seconds):
        executor.spin_until_future_complete(future, timeout_sec=seconds)
        if not future.done():
            raise TimeoutError('No terminal response within bounded wait')
        return future.result()

    try:
        available = client.wait_for_server(timeout_sec=5.)
        trace.write('ros_discovery', action_available=available,
                    configured_frame=args.frame, frame_verification='operator_required')
        if not available:
            return dict(outcome='unavailable', reason='action_server_not_found')
        if goal is None:
            return dict(outcome='checked', transport='ros2', action_available=True,
                        frame_verification='operator_required_not_reported_by_action')
        message = NavigateTo.Goal()
        for key, value in goal.items():
            setattr(message, key, float(value))
        trace.write('dispatch_intent', transport='ros2', goal=goal,
                    source_action_id=args.source_action_id, coordinate_frame=args.frame)
        dispatched = True
        handle = wait(client.send_goal_async(message, feedback_callback=lambda fb:
                      trace.write('ros_feedback', feedback=message_to_ordereddict(fb.feedback))), 10.)
        trace.write('ros_goal_response', accepted=handle.accepted,
                    action_goal_uuid=bytes(handle.goal_id.uuid).hex())
        if not handle.accepted:
            return dict(outcome='rejected', reason='goal_rejected',
                        detail='Specific rejection cause is only in navigation logs')
        wrapped = wait(handle.get_result_async(), goal['timeout']+15)
        result = message_to_ordereddict(wrapped.result)
        trace.write('ros_result', ros_status=wrapped.status, result=result)
        return dict(outcome=classify(wrapped.status, result), ros_status=wrapped.status, result=result)
    except (Exception, KeyboardInterrupt) as exc:
        if handle is not None and handle.accepted:
            try:
                ack = wait(handle.cancel_goal_async(), 2.)
                trace.write('cancel_ack', accepted=bool(ack.goals_canceling), stop_confirmed=False)
            except (Exception, KeyboardInterrupt):
                trace.write('cancel_ack_missing', stop_confirmed=False)
        return dict(outcome='unknown' if dispatched else 'unavailable', error=type(exc).__name__)
    finally:
        executor.shutdown(timeout_sec=1.)
        client.destroy()
        node.destroy_node()
        context.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--transport', choices=['ros2', 'tcp'], required=True)
    parser.add_argument('--host', help='TCP bridge address; no default robot address')
    parser.add_argument('--port', type=int, default=8888)
    parser.add_argument('--frame', default=FRAME)
    parser.add_argument('--send-one', action='store_true', help='Send exactly one physical navigation goal')
    parser.add_argument('--operator-confirmed', action='store_true', help='Remote in hand, clear area, this ONE goal authorized')
    parser.add_argument('--frame-confirmed', action='store_true', help='Navigation operator confirmed current map/frame/reference')
    parser.add_argument('--gx', type=float)
    parser.add_argument('--gy', type=float)
    parser.add_argument('--gyaw', type=float)
    parser.add_argument('--source-action-id', default='desk-front-integration')
    parser.add_argument('--request-id', default=None)
    parser.add_argument('--log', type=Path, required=True, help='New JSONL path; refuses overwrite')
    args = parser.parse_args()
    if args.transport == 'tcp' and not args.host:
        parser.error('--host is required for TCP')
    if not args.frame or not args.source_action_id:
        parser.error('Frame and source action identity must be nonempty')
    if args.send_one and not (args.operator_confirmed and args.frame_confirmed):
        parser.error('--send-one requires --operator-confirmed and --frame-confirmed')
    request_id = str(uuid.UUID(args.request_id)) if args.request_id else str(uuid.uuid4())
    goal = goal_fields(args) if args.send_one else None
    trace = Trace(args.log, request_id)
    try:
        trace.write('client_start', transport=args.transport, send_one=args.send_one,
                    source_action_id=args.source_action_id)
        try:
            answer = (run_tcp if args.transport == 'tcp' else run_ros)(args, goal, trace)
        except Exception as exc:
            answer = dict(outcome='unavailable', error=type(exc).__name__)
        answer.update(request_id=request_id, physical_arrival_verified=False)
        trace.write('client_summary', **answer)
        print(json.dumps(answer, ensure_ascii=False, allow_nan=False))
        return 0 if answer['outcome'] in ('completed', 'checked') else 2
    finally:
        trace.close()


if __name__ == '__main__':
    raise SystemExit(main())

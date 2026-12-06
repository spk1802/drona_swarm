import os
import signal

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor


def default_threads(minimum=2, maximum=8):
    env = os.environ.get('PLUTO_EXECUTOR_THREADS', '').strip()
    if env.isdigit() and int(env) > 0:
        return int(env)
    try:
        cores = len(os.sched_getaffinity(0))
    except (AttributeError, OSError):
        cores = os.cpu_count() or 2
    return max(minimum, min(maximum, cores))


def check_clock_source(node, delay_s=3.0):
    from rclpy.clock import Clock, ClockType

    def _check():
        timer.cancel()
        sim = node.get_parameter('use_sim_time').value
        clock_pubs = node.count_publishers('/clock')
        if sim and clock_pubs == 0:
            node.get_logger().error(
                'use_sim_time is true but nothing publishes /clock: timers will NOT run. '
                'On the real drone set use_sim_time:=false (config/hardware.yaml does).')
        elif not sim and clock_pubs > 0:
            node.get_logger().warn(
                '/clock is being published (simulation?) but use_sim_time is false: '
                'pass -p use_sim_time:=true when running against Gazebo.')

    timer = node.create_timer(delay_s, _check, clock=Clock(clock_type=ClockType.STEADY_TIME))
    return timer


def spin_parallel(node, num_threads=None, on_exit=None):
    executor = MultiThreadedExecutor(num_threads=num_threads or default_threads())
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            signal.signal(signal.SIGINT, signal.SIG_IGN)
        except ValueError:
            pass
        if on_exit is not None:
            try:
                on_exit(node)
            except Exception as e:  # noqa: BLE001 -- never skip the shutdown below
                node.get_logger().error(f'on_exit failed: {e}')
        executor.shutdown(timeout_sec=1.0)
        node.destroy_node()
        rclpy.try_shutdown()

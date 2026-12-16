"""Fork worker initialization and shared pose access."""

from types import SimpleNamespace
import os
import queue
import signal


IPC = None  # Set in each worker by the executor initializer.


class MissionFault(RuntimeError):
    pass


def pose_of(shared):
    with shared.get_lock():
        return tuple(shared[:])


def worker_init(shared_pose, stack_target, stop_flag, lidar_obs_q, cam_cmd_q, cam_res_q, ctrl_cmd_q, ctrl_ack_q, map_requested, map_open):
    global IPC
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    IPC = SimpleNamespace(
        map_requested=map_requested, map_open=map_open, pose=shared_pose,
        stack_target=stack_target, stop=stop_flag, scans=lidar_obs_q,
        vision=cam_cmd_q, results=cam_res_q, motion=ctrl_cmd_q, acks=ctrl_ack_q,
    )
    for q in (lidar_obs_q, cam_res_q, ctrl_ack_q):
        q.cancel_join_thread()

def pin(cpu):
    if cpu is not None:
        os.sched_setaffinity(0, {cpu})


def fresh_put(q, packet):
    """Single scan producer, bounded mailbox. Never wait for the control loop."""
    try:
        q.put_nowait(packet)
    except queue.Full:
        try:
            q.get_nowait()
        except queue.Empty:
            return  # Reader won the race, or previous item is still in the feeder.
        try:
            q.put_nowait(packet)
        except queue.Full:
            pass

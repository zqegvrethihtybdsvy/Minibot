"""Hardware ownership, worker supervision and mission entry point."""

from contextlib import ExitStack
from concurrent.futures import ProcessPoolExecutor
import logging
import math
import multiprocessing as mp
import os
import shutil
import signal
import subprocess
import sys
from concurrent.futures import wait

from .config import parse_args
from .control import control_worker
from .ipc import MissionFault, pin, worker_init
from .lidar import lidar_worker
from .mission import Mission
from .project import load_project_module
from .vision import camera_worker


def gpio_stop():
    """Fallback from PID.py, after relinquishing or revoking motor ownership."""
    errors = []
    for name in ("pinctrl", "raspi-gpio"):
        if shutil.which(name):
            try:
                subprocess.run([name, "set", "12,13,5,6", "op", "dl"], check=True,
                               stdout=subprocess.DEVNULL, timeout=1.0)
                return
            except (OSError, subprocess.SubprocessError) as exc:
                errors.append(str(exc))
    raise MissionFault("Could not drive motor GPIOs low: " + (", ".join(errors) or "missing pinctrl/raspi-gpio"))


def revoke(processes):
    """Escalation only for workers that failed to leave blocking driver calls."""
    for proc in processes:
        if proc.is_alive():
            proc.terminate()
    for proc in processes:
        proc.join(0.20)
        if proc.is_alive():
            proc.kill()
            proc.join(0.50)


def run_robot(cfg):
    ctx = mp.get_context("fork")
    shared_pose = ctx.Array("d", [math.nan]*3, lock=True)
    stack_target = ctx.Array("d", [math.nan]*5, lock=True)
    stop_flag = ctx.Value("b", 0)
    # Order is identical in the initializer, mission and startup code.
    channels = [ctx.Queue(maxsize=n) for n in (1, 2, 2, 2, 2)]
    map_requested, map_open = ctx.Event(), ctx.Event()
    pool = None
    futures = {}
    leds = ExitStack()
    prior_children = set(mp.active_children())
    interrupted = False

    def request_stop(signum, frame):
        nonlocal interrupted
        interrupted = True

    old_handler = signal.signal(signal.SIGINT, request_stop)
    original_cpus = os.sched_getaffinity(0)
    cpus = sorted(original_cpus)[:4] if len(original_cpus) >= 4 else [None]*4
    try:
        # Worker-side imports initialize BLAS/OpenCV only after fork.
        for var in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
            os.environ[var] = "1"
        pool = ProcessPoolExecutor(
        max_workers=3, mp_context=ctx, initializer=worker_init,
        initargs=(shared_pose, stack_target, stop_flag, *channels, map_requested, map_open),
        )
        futures["control"] = pool.submit(control_worker, cpus[1], cfg)
        futures["lidar"] = pool.submit(lidar_worker, cpus[2], cfg)
        futures["camera"] = pool.submit(camera_worker, cpus[3], cfg)
        pin(cpus[0])
        mission = Mission(cfg, shared_pose, stack_target, channels, futures, lambda: interrupted, map_requested, map_open)
        mission.check()
        uart = load_project_module("minibot_uart_led", "protocols/UART/LED.py")
        leds.callback(uart.ser.close)
        uart.ser.timeout = 0.08
        uart.ser.write_timeout = 0.2

        def uart_led(on):
            uart.send_uart_command("Turn Led On" if on else "Turn Led Off")

        leds.callback(uart_led, False)
        i2c = load_project_module("minibot_i2c_led", "protocols/I2C/LED.py")
        leds.callback(i2c.bus.close)
        leds.callback(i2c.set_led, False)
        mission.run(uart_led, i2c.set_led)
        mission.check()
    finally:
        stop_flag.value = 1
        # The script creates only this one pool. Capture its child handles
        # before shutdown so a wedged native driver cannot hold wait=True forever.
        children = set(mp.active_children()) - prior_children
        failure = None
        try:
            if "control" in futures:
                wait([futures["control"]], timeout=0.45)
                if not futures["control"].done():
                    revoke(children)
                    failure = "Control worker exceeded the motor-stop grace period"
            try:
                gpio_stop()
            except Exception as exc:
                failure = str(exc)
            if futures:
                _, pending = wait(futures.values(), timeout=4.0)
                if pending:
                    revoke(children)
                    failure = failure or "A hardware worker required forced shutdown"
        finally:
            try:
                if pool is not None:
                    pool.shutdown(wait=True)
            finally:
                try:
                    leds.close()
                finally:
                    for q in channels:
                        q.cancel_join_thread()
                        q.close()
                    os.sched_setaffinity(0, original_cpus)
                    signal.signal(signal.SIGINT, old_handler)
        if failure:
            logging.error("%s", failure)
            if sys.exc_info()[0] is None:
                raise MissionFault(failure)
        if sys.exc_info()[0] is None:
            for future in futures.values():
                future.result()
            if interrupted:
                raise KeyboardInterrupt


def main():
    cfg = parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(processName)s %(levelname)s %(message)s")
    try:
        cfg.run_dir = None
        if cfg.record:
            from pathlib import Path
            from tempfile import mkdtemp
            from datetime import datetime
            parent = Path(cfg.output_dir).resolve()
            parent.mkdir(exist_ok=True, parents=True)
            cfg.run_dir = Path(mkdtemp(prefix=datetime.now().strftime("%Y%m%d-%H%M%S-"), dir=parent))
            logging.info("Recording in %s", cfg.run_dir)
        run_robot(cfg)
        if cfg.record:
            from .mapping import export_gif
            export_gif(cfg.run_dir / "run.json", cfg.run_dir / "run.gif", coordinates=cfg.show_coordinates)
            logging.info("Saved %s and run.gif", cfg.run_dir / "run.json")
    except KeyboardInterrupt:
        logging.info("Interrupted")
        return 130
    except Exception:
        logging.exception("Mission aborted")
        return 1
    return 0

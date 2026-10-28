"""One pre-admission auxiliary thread for serial data reconstruction.

No runtime or plant is stored here. Submission never waits for construction.
The existing owner census places this thread before motion can begin.
"""
from queue import Queue, Empty, Full
import threading


class DataTask:
    def __init__(self):
        self.done = threading.Event()
        self.error = None

    def is_alive(self):
        return not self.done.is_set()

    def join(self, timeout=None):
        self.done.wait(timeout)


class DataExecutor:
    def __init__(self):
        self.owner = threading.get_ident()
        self.queue = Queue(1)
        self.stop = threading.Event()
        self.ready = threading.Event()
        self.task = None
        self.closed = False
        self.thread = threading.Thread(target=self._run, name='teleop-data-executor', daemon=True)
        self.thread.start()
        if not self.ready.wait(1):
            self.stop.set()
            raise RuntimeError('data_executor_startup')

    def _run(self):
        self.ready.set()
        while not self.stop.is_set():
            try:
                task, callback = self.queue.get(timeout=.02)
            except Empty:
                continue
            try:
                callback()
            except BaseException as error:
                task.error = type(error).__name__
            finally:
                task.done.set()

    def submit(self, callback):
        if threading.get_ident() != self.owner or self.closed or not self.thread.is_alive():
            raise RuntimeError('live_data_executor_owner_required')
        if self.task is not None and (self.task.is_alive() or self.task.error is not None):
            raise RuntimeError('single_healthy_data_task_required')
        task = DataTask()
        try:
            self.queue.put_nowait((task, callback))
        except Full:
            raise RuntimeError('single_data_task_capacity') from None
        self.task = task
        return task

    def close(self):
        if threading.get_ident() != self.owner:
            raise RuntimeError('data_executor_owner_required')
        self.closed = True
        if self.task is not None and self.task.is_alive():
            return dict(complete=False, reason='data_task_not_quiescent')
        self.stop.set()
        self.thread.join(.1)
        return dict(complete=not self.thread.is_alive(), task_error=None if self.task is None else self.task.error)
